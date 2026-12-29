/*! \file nucleus/application.hpp
\brief The base class of a game, with its main loop.
*/

#ifndef NUCLEUS_APPLICATION_HPP
#define NUCLEUS_APPLICATION_HPP

#include <ppu-types.h>

#include <nucleus/clock.hpp>
#include <nucleus/debug_text.hpp>
#include <nucleus/input.hpp>
#include <nucleus/renderer.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

/*! \brief What Application::run sets the engine up with. */
struct AppConfig {
	RendererConfig renderer;	/*!< \brief The renderer's settings. */
	/*! \brief The simulation step of Application::onFixedUpdate, in seconds. */
	f32 fixedStep = 1.0f / 60.0f;

	/*! \brief Fixed steps in a frame at most: caps the catch-up after a slow frame (avoids a spiral
	of death).
	*/
	u32 maxStepsPerFrame = 5;

	/*! \brief FPS and frame time overlay; Select toggles it at run time (NUCLEUS_PROFILE builds only). */
	bool showStats = true;
};

/*! \brief Base class of a game: override the on* hooks and call run().

Each frame runs, in this order: the input is read, onFixedUpdate() 0 to maxStepsPerFrame times with
a fixed dt, onUpdate() with the frame's dt, Renderer::beginFrame, onRender(), the overlay, and the
flip.

\code
class Game : public nucleus::Application {
    nucleus::Result onInit() override;
    void onUpdate(f32 dt) override;
    void onRender(f32 alpha) override;
};

int main()
{
    static Game game;
    return game.run();
}
\endcode
*/
class Application {
public:
	/*! \brief Creates the application; run() initializes the engine. */
	Application() = default;
	/*! \brief Nothing is left to release after run(). */
	virtual ~Application() = default;

	Application(const Application &) = delete;				/*!< \brief Not copyable. */
	Application &operator=(const Application &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Initializes the engine, runs the loop until quit() or the XMB's exit request, and
	shuts down.

	\param config The engine's settings.
	\return 0 on a clean exit, 1 when the initialization failed.
	*/
	int run(const AppConfig &config = AppConfig());

	/*! \brief Leaves the loop after the current frame. */
	void quit() { running_ = false; }

protected:
	/*! \brief Called once, when the engine is initialized: load and create things here.

	\return Result::Ok, or an error to end run() with 1.
	*/
	virtual Result onInit() { return Result::Ok; }

	/*! \brief Called for every fixed simulation step, 0 to AppConfig::maxStepsPerFrame times a
	frame.

	\param dt The step's length in seconds, always AppConfig::fixedStep.
	*/
	virtual void onFixedUpdate([[maybe_unused]] f32 dt) {}

	/*! \brief Called once per frame, after the fixed steps.

	\param dt The frame's length in seconds (Clock::delta()).
	*/
	virtual void onUpdate([[maybe_unused]] f32 dt) {}

	/*! \brief Called once per frame, between Renderer::beginFrame and Renderer::endFrame: draw
	here.

	\param alpha How far the frame is between the last two fixed steps, in [0, 1): for
	interpolation.
	*/
	virtual void onRender([[maybe_unused]] f32 alpha) {}

	/*! \brief Called before the engine shuts down, with the GPU idle: release meshes and textures
	here.
	*/
	virtual void onShutdown() {}

	/*! \brief Returns the renderer. */
	Renderer &renderer() { return renderer_; }
	/*! \brief Returns the controllers. */
	Input &input() { return input_; }
	/*! \brief Returns the on-screen text, drawn over the frame after onRender(). */
	DebugText &debugText() { return debugText_; }
	/*! \brief Returns the frame clock. */
	const Clock &clock() const { return clock_; }
	/*! \brief Returns the settings run() got. */
	const AppConfig &config() const { return config_; }

	/*! \brief Returns the fixed steps run in the last frame. */
	u32 stepsLastFrame() const { return stepsLastFrame_; }

	/*! \brief Returns the frames per second, averaged over the last half second (NUCLEUS_PROFILE
	builds; 0 otherwise).
	*/
	f32 fps() const { return fps_; }

	/*! \brief Returns the last frame's update and render command building in ms, without waiting
	for the GPU (NUCLEUS_PROFILE builds; 0 otherwise).
	*/
	f32 cpuMs() const { return cpuMs_; }

	/*! \brief Returns how long the last frame's beginFrame() waited for the GPU, in ms
	(NUCLEUS_PROFILE builds; 0 otherwise).
	*/
	f32 waitMs() const { return waitMs_; }

	/*! \brief Returns the whole last frame's time in ms (NUCLEUS_PROFILE builds; 0 otherwise). */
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
