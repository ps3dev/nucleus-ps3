#ifndef NUCLEUS_POST_PROCESS_HPP
#define NUCLEUS_POST_PROCESS_HPP

#include <ppu-types.h>

#include <nucleus/mesh.hpp>
#include <nucleus/result.hpp>
#include <nucleus/shader.hpp>
#include <nucleus/texture.hpp>

namespace nucleus {

class Renderer;

// Post-processing: the frame is drawn into a scene target of half floats (Renderer::
// setSceneTarget), so light adds up beyond 1 without clipping, and apply() resolves it into the
// back buffer:
//   tone mapping  the scene times the exposure through a tone curve: values up to the knee stay
//                 as they are, brighter ones bend smoothly towards 1, which they reach at
//                 knee + 8 * (1 - knee) (2.4 times full light at the default knee; each channel
//                 on its own, so bright colours run to white), dithered to 8 bits
//   FXAA          (optional, off by default: setFxaa) smooths edges in the tone-mapped image:
//                 one more full-screen pass, through an 8-bit target of its own; about 2.4 ms
//                 at 960 x 1080
// The scene target is cleared to the renderer's clear colour after each resolve (a float target
// cannot be cleared with the clear command), so it is clear when the next frame draws into it,
// split frames (Renderer::splitFrame) included.
//
// Memory: the scene target 8 bytes a pixel and FXAA's target 4 (at 960 x 1080 about 9 MB and
// 4 MB of RSX memory), each in a tile region when one is free.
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
	void setFxaa(bool on) { fxaa_ = on; }
	bool fxaa() const { return fxaa_; }
	// The scene's light is multiplied by exposure (default 1) before the tone curve.
	void setExposure(f32 exposure) { exposure_ = exposure > 0.0f ? exposure : 0.0f; }
	f32 exposure() const { return exposure_; }
	// Where the tone curve starts to bend, 0 to 1 (default 0.8): values below it are kept, 1
	// clips at 1 as drawing into the back buffer does.
	void setKnee(f32 knee) { knee_ = knee < 0.0f ? 0.0f : knee > 1.0f ? 1.0f : knee; }
	f32 knee() const { return knee_; }

	// Inside a frame, once everything that belongs to the scene is drawn: resolves the scene
	// target into the back buffer and leaves the back buffer bound, for overlays such as
	// DebugText, with depth test and writes back on (LESS) and blending off.
	void apply(Renderer &renderer);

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
	};
	Result loadPass(Pass &pass, u32 id, const char *sampler);
	void drawPass(Renderer &renderer, Pass &pass, const Texture *input, const f32 *params,
				  const f32 *params2 = nullptr);

	Renderer *renderer_ = nullptr;
	Texture scene_;		// Half4: the frame's drawing
	Texture ldr_;		// Argb8: tone mapped, luma in alpha (FXAA's input)
	Pass toneMap_;
	Pass fxaaPass_;
	Pass fill_;
	Mesh quad_;			// full screen, in clip space
	f32 exposure_ = 1.0f;
	f32 knee_ = 0.8f;
	bool fxaa_ = false;
	bool enabled_ = false;
	bool ready_ = false;
};

} // namespace nucleus

#endif
