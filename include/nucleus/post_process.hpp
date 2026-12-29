/*! \file nucleus/post_process.hpp
\brief Post-processing: tone mapping, bloom, fog, FXAA and MLAA.
*/

#ifndef NUCLEUS_POST_PROCESS_HPP
#define NUCLEUS_POST_PROCESS_HPP

#include <ppu-types.h>

#include <nucleus/mesh.hpp>
#include <nucleus/result.hpp>
#include <nucleus/shader.hpp>
#include <nucleus/spu_jobs.hpp>
#include <nucleus/texture.hpp>

namespace nucleus {

class Camera;
class Renderer;

/*! \brief Distance fog (PostProcess::setFog), applied in the tone-mapping pass.

Each pixel fades towards the fog's colour by 1 - e^(-density * (distance - start)) of its distance
from the camera (none before start); the pixels nothing was drawn into (Scene's sky) stay as they
are. The colour is color times cubeMap (usually the sky's environment copy, 8 bits:
Textures::SkyDesc::halfFloat) along each pixel's view ray at mip level cubeLod, blurred so the fog
takes the sky's colours near the horizon; without a cube map color alone. Linear light, before the
tone curve.
*/
struct Fog {
	f32 start = 10.0f;				/*!< \brief Distance from the camera at which the fog begins. */
	f32 density = 0.02f;			/*!< \brief How quickly it thickens with the distance. */
	Color color = Colors::White;	/*!< \brief The fog's colour, times the cube map. */
	/*! \brief Optional cube map with the sky's colours; not owned: keep it while the fog is set. */
	const Texture *cubeMap = nullptr;
	f32 cubeLod = 3.0f;	/*!< \brief The cube map's mip level to read: higher is blurrier. */
};

/*! \brief Post-processing: the frame is drawn into a target of half floats and resolved into the
back buffer.

With the scene target (Renderer::setSceneTarget) light adds up beyond 1 without clipping; apply()
resolves it:

 - Tone mapping: the scene times the exposure through a tone curve. Values up to the knee stay as
   they are, brighter ones bend smoothly towards 1, which they reach at knee + 8 * (1 - knee) (2.4
   times full light at the default knee; each channel on its own, so bright colours run to white),
   dithered to 8 bits.
 - Bloom (on by default, setBloom()): the light above a threshold, blurred at half the width and a
   quarter of the height, added to the scene before the tone curve: bright lights and highlights
   glow.
 - Fog (off by default, setFog()): distance fog, in the tone-mapping pass (0.7 ms more at 960 x
   1080). It reads the depth buffer, so apply() needs the camera.
 - FXAA (off by default, setFxaa()): smooths edges in the tone-mapped image. One more full-screen
   pass, through an 8-bit target of its own; about 1.9 ms at 960 x 1080.
 - MLAA (off by default, initMlaa()): smooths them on the SPUs instead, and keeps textures sharp.

Scene fills the scene target's background (the pixels it drew nothing into) with its sky or the
renderer's clear colour, after its opaque objects (Renderer::setSceneTargetCovered). In a frame
without that, the scene target is cleared after the resolve instead (a float target cannot be
cleared with the clear command: a full-screen quad, about 0.5 ms at 960 x 1080), so it is clear when
the next frame draws into it, split frames (Renderer::splitFrame) included.

Memory: the scene target takes 8 bytes a pixel and FXAA's target 4 (at 960 x 1080 about 9 MB and 4
MB of RSX memory), each in a tile region when one is free; bloom's two targets 0.5 MB each.

Two-phase lifetime: construct, then init(); release() (or the destructor) gives everything back and
returns the renderer to drawing into the back buffer.
*/
class PostProcess {
public:
	/*! \brief Creates an empty object. */
	PostProcess() = default;
	/*! \brief Gives everything back, as release(). */
	~PostProcess();

	PostProcess(const PostProcess &) = delete;				/*!< \brief Not copyable. */
	PostProcess &operator=(const PostProcess &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates the targets, loads the shaders and enables post-processing. Call it outside a
	frame.

	\param renderer The renderer; it must be initialized and must outlive this object's use.
	\return Result::Ok, ErrNotInitialized (the renderer), or an error of the targets or shaders.
	*/
	Result init(Renderer &renderer);

	/*! \brief Gives everything back and returns the renderer to the back buffer. */
	void release();
	/*! \brief Returns whether init() succeeded. */
	bool ready() const { return ready_; }

	/*! \brief Turns post-processing on or off. Call it outside a frame: it sets the renderer's
	scene target.

	\param on False: the frame goes straight into the back buffer, and apply() does nothing.
	*/
	void setEnabled(bool on);

	/*! \brief Returns whether post-processing is on. */
	bool enabled() const { return enabled_; }

	/*! \brief Turns bloom on or off.

	\param on True (the default): bright light glows.
	*/
	void setBloom(bool on) { bloom_ = on; }

	/*! \brief Returns whether bloom is on. */
	bool bloom() const { return bloom_; }

	/*! \brief Sets how bright light must be to glow.

	\param threshold The luma above which it glows, by the excess (default 1: full light).
	*/
	void setBloomThreshold(f32 threshold) { bloomThreshold_ = threshold > 0.0f ? threshold : 0.0f; }

	/*! \brief Returns the luma above which light glows. */
	f32 bloomThreshold() const { return bloomThreshold_; }

	/*! \brief Sets how strong the glow is.

	\param intensity Scales the glow added back (default 0.5).
	*/
	void setBloomIntensity(f32 intensity) { bloomIntensity_ = intensity > 0.0f ? intensity : 0.0f; }

	/*! \brief Returns the glow's strength. */
	f32 bloomIntensity() const { return bloomIntensity_; }

	/*! \brief Turns the anti-aliasing pass on or off.

	\param on True: edges are smoothed (default: off).
	*/
	void setFxaa(bool on) { fxaa_ = on; }

	/*! \brief Returns whether the anti-aliasing pass is on. */
	bool fxaa() const { return fxaa_; }

	/*! \brief Prepares anti-aliasing on the SPUs (MLAA), and turns it on.

	It smooths the slanted edges of the tone-mapped image and leaves the rest as it is, sharper than
	FXAA; the GPU copies the image to main memory, waits for the SPUs and copies the result into the
	back buffer. \ref guide_post_mlaa has its times. It takes 8 bytes a pixel of the renderer's host
	memory (8 MB at 960 x 1080).

	\param jobs The queue its jobs go to: with LightingMode::DeferredSpu the Scene's, so that they
	run among its light jobs. It must outlive this object, or its release().
	\return Result::Ok, ErrNotInitialized (init() first), ErrInvalidArgument, or an allocation's error;
	without it, everything else works as before.
	*/
	Result initMlaa(SpuJobs &jobs);

	/*! \brief Turns MLAA on or off (initMlaa() does the first time). While on, FXAA is not run.

	\param on True: edges are smoothed on the SPUs.
	*/
	void setMlaa(bool on) { mlaa_ = on && mlaaMemory_; }

	/*! \brief Returns whether initMlaa() succeeded, so that setMlaa() can turn it on. */
	bool mlaaReady() const { return mlaaMemory_ != nullptr; }

	/*! \brief Returns whether MLAA is on. */
	bool mlaa() const { return mlaa_; }

	/*! \brief Returns the SPU time of a recent frame's MLAA jobs, summed over the SPUs, in ms (0
	before the first).
	*/
	f32 mlaaSpuMs() const { return mlaaSpuMs_; }

	/*! \brief Sets or removes the distance fog. It needs the frame's camera, passed to apply().

	\param fog The fog, copied; nullptr: none (the default).
	*/
	void setFog(const Fog *fog);

	/*! \brief Returns the fog, or nullptr without one. */
	const Fog *fog() const { return fogOn_ ? &fog_ : nullptr; }

	/*! \brief Sets the exposure.

	\param exposure Multiplies the scene's light before the tone curve (default 1).
	*/
	void setExposure(f32 exposure) { exposure_ = exposure > 0.0f ? exposure : 0.0f; }

	/*! \brief Returns the exposure. */
	f32 exposure() const { return exposure_; }

	/*! \brief Sets where the tone curve starts to bend.

	\param knee 0 to 1 (default 0.8): values below it are kept. 1 clips at 1, as drawing into the
	back buffer does.
	*/
	void setKnee(f32 knee) { knee_ = knee < 0.0f ? 0.0f : knee > 1.0f ? 1.0f : knee; }

	/*! \brief Returns where the tone curve starts to bend. */
	f32 knee() const { return knee_; }

	/*! \brief Resolves the scene target into the back buffer.

	Call it inside a frame, once everything that belongs to the scene is drawn. It leaves the back
	buffer bound, for overlays such as DebugText, with depth test and writes back on (LESS) and
	blending off.

	\param renderer The renderer given to init().
	\param camera The camera the frame was drawn with, for the fog (none without it).
	*/
	void apply(Renderer &renderer, const Camera *camera = nullptr);

	/*! \brief GPU time of apply() in the newest frame the GPU has finished, without its wait for the
	back buffer (Renderer::gpuWorkMs).

	\param renderer The renderer given to init().
	\return Milliseconds; negative without a finished frame and in builds without NUCLEUS_PROFILE.
	*/
	f32 gpuMs(const Renderer &renderer) const;
	static constexpr u32 kGpuMarkStart = 12;	/*!< \brief Renderer GPU mark at the start of apply(). */
	static constexpr u32 kGpuMarkEnd = 13;		/*!< \brief Renderer GPU mark at the end of apply(). */

private:
	struct Pass {
		ShaderProgram program;
		rsxProgramConst *texelSize = nullptr;
		rsxProgramConst *params = nullptr;
		rsxProgramConst *params2 = nullptr;
		s32 unit = -1;	// its input texture's unit (-1: none)
		s32 unit2 = -1;	// a second input's
		// The fog's (nucleus_post_fog.vcg, nucleus_tonemap.fcg NUCLEUS_FOG).
		rsxProgramConst *fogRay = nullptr;
		rsxProgramConst *fogParams = nullptr;
		rsxProgramConst *fogColor = nullptr;
		s32 depthUnit = -1;
		s32 envUnit = -1;
	};
	Result loadPass(Pass &pass, u32 id, const char *sampler, const char *sampler2 = nullptr);
	void drawPass(Renderer &renderer, Pass &pass, const Texture *input, const f32 *params,
				  const f32 *params2 = nullptr, const Texture *input2 = nullptr, const Camera *fogCamera = nullptr);
	static constexpr u32 kBloomRounds = 2;	// blur rounds (horizontal and vertical)
	static constexpr f32 kBloomScale = 0.25f;	// the bloom buffers hold the light times this (8-bit)

	Renderer *renderer_ = nullptr;
	Texture scene_;		// Half4: the frame's drawing
	Texture ldr_;		// Argb8: tone mapped, luma in alpha (FXAA's and MLAA's input)
	// MLAA: the GPU copies ldr_ to mlaaHost_[0], the jobs smooth it into [1], the GPU copies that into
	// the back buffer. One pair will do: the GPU is done with a frame's before it writes the next.
	static constexpr u32 kMlaaSets = 3;	// Renderer::kFramesInFlight
	void releaseMlaa();
	void runMlaa(Renderer &renderer);
	static void submitMlaa(void *self);
	Texture mlaaHost_[2];
	SpuJobs *mlaaJobs_ = nullptr;
	SpuProgram mlaaProgram_;
	SpuFence mlaaFences_[kMlaaSets];
	void *mlaaMemory_ = nullptr;	// SpuJob[kMlaaSets][mlaaPerFrame_], then a NucleusMlaaCounters a set
	u32 mlaaPerFrame_ = 0;			// jobs a frame
	u32 mlaaSet_ = 0;				// whose jobs submitMlaa() queues
	u32 mlaaValue_ = 0;				// ... and the labels' value
	f32 mlaaSpuMs_ = 0.0f;
	f32 mlaaAfter_ = 0.75f;			// Renderer::setSideWork
	bool mlaa_ = false;
	Pass toneMap_;
	Pass fxaaPass_;
	Pass fill_;
	Pass toneMapBloom_;
	Pass bloomDown_;
	Pass bloomBlur_;
	Pass toneMapFog_;
	Pass toneMapBloomFog_;
	Texture whiteCube_;	// the fog's cube map without one
	Fog fog_;
	bool fogOn_ = false;
	void setFogConstants(Renderer &renderer, Pass &pass, const Camera &camera);
	Texture bloomTex_[2];	// Argb8 (the light times kBloomScale), half the width, a quarter of the height
	Mesh quad_;			// full screen, in clip space
	f32 exposure_ = 1.0f;
	f32 knee_ = 0.8f;
	f32 bloomThreshold_ = 1.0f;
	f32 bloomIntensity_ = 0.5f;
	bool bloom_ = true;
	bool fxaa_ = false;
	bool enabled_ = false;
	bool ready_ = false;
};

} // namespace nucleus

#endif
