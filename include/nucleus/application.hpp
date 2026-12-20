#ifndef NUCLEUS_APPLICATION_HPP
#define NUCLEUS_APPLICATION_HPP

#include <ppu-types.h>

#include <nucleus/clock.hpp>
#include <nucleus/debug_text.hpp>
#include <nucleus/input.hpp>
#include <nucleus/renderer.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

struct AppConfig {
	RendererConfig renderer;
	f32 fixedStep = 1.0f / 60.0f;	// simulation step of onFixedUpdate, seconds
	u32 maxStepsPerFrame = 5;		// caps catch-up after a slow frame (avoids a spiral of death)
	bool showStats = true;			// FPS / frame time overlay; Select toggles it at run time
									// (NUCLEUS_DEBUG builds only)
};

// Base class of a game: override the on* hooks and call run().
//
// Per frame:  input -> onFixedUpdate (0..maxStepsPerFrame times, fixed dt)
//                   -> onUpdate (frame dt) -> beginFrame -> onRender(alpha) -> overlay -> flip
// alpha in [0, 1) is how far the frame is between the last two fixed steps, for interpolation.
class Application {
public:
	Application() = default;
	virtual ~Application() = default;

	Application(const Application &) = delete;
	Application &operator=(const Application &) = delete;

	// Initialises the engine, runs the loop until quit() or the XMB exit, shuts down.
	// Returns 0 on a clean exit, 1 when initialisation failed.
	int run(const AppConfig &config = AppConfig());

	// Leaves the loop after the current frame.
	void quit() { running_ = false; }

protected:
	virtual Result onInit() { return Result::Ok; }
	virtual void onFixedUpdate(f32 /*dt*/) {}
	virtual void onUpdate(f32 /*dt*/) {}
	virtual void onRender(f32 /*alpha*/) {}
	virtual void onShutdown() {}

	Renderer &renderer() { return renderer_; }
	Input &input() { return input_; }
	DebugText &debugText() { return debugText_; }
	const Clock &clock() const { return clock_; }
	const AppConfig &config() const { return config_; }

	// Fixed steps run in the last frame, and FPS averaged over the last half second.
	u32 stepsLastFrame() const { return stepsLastFrame_; }
	f32 fps() const { return fps_; }
	// The last frame's times, ms (as the stats line shows them): update + render command
	// building without waiting for the GPU; beginFrame() waiting for the GPU; the whole frame.
	// fps() and these are measured in NUCLEUS_DEBUG builds only (nucleus/debug.hpp); 0 otherwise.
	f32 cpuMs() const { return cpuMs_; }
	f32 waitMs() const { return waitMs_; }
	f32 frameMs() const { return frameMs_; }

private:
	Result initEngine();
	void shutdownEngine();
	void frame();
	void drawStats();

	AppConfig config_;
	Renderer renderer_;
	Input input_;
	DebugText debugText_;
	Clock clock_;

	bool running_ = false;
	bool showStats_ = true;
	f32 accumulator_ = 0.0f;
	u32 stepsLastFrame_ = 0;

	// stats
	f32 fps_ = 0.0f;
	f32 statTime_ = 0.0f;
	u32 statFrames_ = 0;
	f32 cpuMs_ = 0.0f;		// update + render command building, without waiting for the GPU
	f32 waitMs_ = 0.0f;		// beginFrame() waiting for the GPU (Fifo: for the display)
	f32 frameMs_ = 0.0f;
};

} // namespace nucleus

#endif
