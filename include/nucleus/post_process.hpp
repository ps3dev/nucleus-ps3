#ifndef NUCLEUS_POST_PROCESS_HPP
#define NUCLEUS_POST_PROCESS_HPP

#include <ppu-types.h>

#include <nucleus/mesh.hpp>
#include <nucleus/result.hpp>
#include <nucleus/shader.hpp>
#include <nucleus/texture.hpp>

namespace nucleus {

class Camera;
class Renderer;

// Distance fog (PostProcess::setFog), in the tone-mapping pass: each pixel fades towards the fog's
// colour by 1 - e^(-density * (distance - start)) of its distance from the camera (none before
// start); the pixels nothing was drawn into (Scene's sky) stay as they are. The colour is color
// times cubeMap (usually the sky's environment copy, 8 bits: Textures::SkyDesc::halfFloat) along
// each pixel's view ray at mip level cubeLod, blurred so the fog takes the sky's colours near
// the horizon; without a cube map color alone. Linear light, before the tone curve.
struct Fog {
	f32 start = 10.0f;
	f32 density = 0.02f;
	Color color = Colors::White;
	const Texture *cubeMap = nullptr;	// not owned: keep it while the fog is set
	f32 cubeLod = 3.0f;
};

// Post-processing: the frame is drawn into a scene target of half floats (Renderer::
// setSceneTarget), so light adds up beyond 1 without clipping, and apply() resolves it into the
// back buffer:
//   tone mapping  the scene times the exposure through a tone curve: values up to the knee stay
//                 as they are, brighter ones bend smoothly towards 1, which they reach at
//                 knee + 8 * (1 - knee) (2.4 times full light at the default knee; each channel
//                 on its own, so bright colours run to white), dithered to 8 bits
//   bloom         (on by default: setBloom) the light above a threshold, blurred at half the
//                 width and a quarter of the height, added to the scene before the tone curve:
//                 bright lights and highlights glow
//   fog           (optional, off by default: setFog) distance fog, in the tone-mapping pass
//                 (0.7 ms more at 960 x 1080): it reads the depth buffer, so apply() needs the
//                 camera
//   FXAA          (optional, off by default: setFxaa) smooths edges in the tone-mapped image:
//                 one more full-screen pass, through an 8-bit target of its own; about 2.4 ms
//                 at 960 x 1080
// Scene fills the scene target's background (the pixels it drew nothing into) with its sky or the
// renderer's clear colour, after its opaque objects (Renderer::setSceneTargetCovered). In a frame without
// that, the scene target is cleared after the resolve instead (a float target cannot be cleared
// with the clear command: a full-screen quad, about 0.5 ms at 960 x 1080), so it is clear when the
// next frame draws into it, split frames (Renderer::splitFrame) included.
//
// Memory: the scene target 8 bytes a pixel and FXAA's target 4 (at 960 x 1080 about 9 MB and
// 4 MB of RSX memory), each in a tile region when one is free; bloom's two targets 0.5 MB each.
//
// Two-phase lifetime: construct, then init(); release() (or the destructor) gives everything
// back and returns the renderer to drawing into the back buffer.
class PostProcess {
public:
	PostProcess() = default;
	~PostProcess();

	PostProcess(const PostProcess &) = delete;
	PostProcess &operator=(const PostProcess &) = delete;

	// Creates the targets and loads the shaders, then enables post-processing (setEnabled).
	// The renderer must be initialized and must outlive this object's use. Outside a frame.
	Result init(Renderer &renderer);
	void release();
	bool ready() const { return ready_; }

	// Off: the frame goes straight into the back buffer, as without post-processing, and
	// apply() does nothing. Outside a frame (it sets the renderer's scene target).
	void setEnabled(bool on);
	bool enabled() const { return enabled_; }
	void setBloom(bool on) { bloom_ = on; }
	bool bloom() const { return bloom_; }
	// The scene's light glows where its luma exceeds the threshold (default 1: full light), by
	// the excess; intensity scales the glow added back (default 0.5).
	void setBloomThreshold(f32 threshold) { bloomThreshold_ = threshold > 0.0f ? threshold : 0.0f; }
	f32 bloomThreshold() const { return bloomThreshold_; }
	void setBloomIntensity(f32 intensity) { bloomIntensity_ = intensity > 0.0f ? intensity : 0.0f; }
	f32 bloomIntensity() const { return bloomIntensity_; }
	void setFxaa(bool on) { fxaa_ = on; }
	bool fxaa() const { return fxaa_; }
	// Distance fog (see Fog), copied; nullptr: none (the default). It needs the frame's camera,
	// passed to apply().
	void setFog(const Fog *fog);
	const Fog *fog() const { return fogOn_ ? &fog_ : nullptr; }
	// The scene's light is multiplied by exposure (default 1) before the tone curve.
	void setExposure(f32 exposure) { exposure_ = exposure > 0.0f ? exposure : 0.0f; }
	f32 exposure() const { return exposure_; }
	// Where the tone curve starts to bend, 0 to 1 (default 0.8): values below it are kept, 1
	// clips at 1 as drawing into the back buffer does.
	void setKnee(f32 knee) { knee_ = knee < 0.0f ? 0.0f : knee > 1.0f ? 1.0f : knee; }
	f32 knee() const { return knee_; }

	// Inside a frame, once everything that belongs to the scene is drawn: resolves the scene
	// target into the back buffer and leaves the back buffer bound, for overlays such as
	// DebugText, with depth test and writes back on (LESS) and blending off. camera: the one the
	// frame was drawn with, for the fog (none without it).
	void apply(Renderer &renderer, const Camera *camera = nullptr);

	// GPU time of apply() in the newest frame the GPU has finished (Renderer::gpuMs), ms;
	// negative without one. Debug builds only (NUCLEUS_DEBUG).
	f32 gpuMs(const Renderer &renderer) const;
	static constexpr u32 kGpuMarkStart = 12;	// Renderer GPU marks
	static constexpr u32 kGpuMarkEnd = 13;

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
	Texture ldr_;		// Argb8: tone mapped, luma in alpha (FXAA's input)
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
