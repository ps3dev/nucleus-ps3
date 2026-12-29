#include <nucleus/application.hpp>

#include <stdio.h>

#include <nucleus/system.hpp>

namespace nucleus {

int Application::run(const AppConfig &config)
{
	config_ = config;
	if (config_.fixedStep <= 0.0f)
		config_.fixedStep = 1.0f / 60.0f;
	if (config_.maxStepsPerFrame == 0)
		config_.maxStepsPerFrame = 1;
	showStats_ = config_.showStats;
	printf("nucleus: application starting\n");

	Result r = initEngine();
	if (ok(r)) {
		r = onInit();
		if (!ok(r))
			printf("nucleus: onInit: %s\n", resultString(r));
	}
	if (!ok(r)) {
		shutdownEngine();
		printf("nucleus: application ended: initialisation failed\n");
		return 1;
	}
	printf("nucleus: application started\n");

	clock_.reset();
	const u64 startTicks = Clock::now();
	accumulator_ = 0.0f;
	running_ = true;
	while (running_ && !System::quitRequested() && !renderer_.stalled())
		frame();
	const bool stalled = renderer_.stalled();
	const bool systemExit = running_ && !stalled;	// still set: the XMB asked to exit, not quit()
	const u64 frames = renderer_.frameIndex();
	const f64 seconds = Clock::toSeconds(Clock::now() - startTicks);

	// The GPU may still be drawing the last frames: let it finish before the game frees what
	// those frames read.
	renderer_.finish();
	onShutdown();
	shutdownEngine();
	printf("nucleus: application ended (%s) after %llu frames, %.1f s\n",
		   stalled ? "GPU stalled" : systemExit ? "exit from the XMB" : "quit",
		   static_cast<unsigned long long>(frames), seconds);
	return 0;
}

Result Application::initEngine()
{
	Result r = System::init();
	if (!ok(r)) {
		printf("nucleus: System::init: %s\n", resultString(r));
		return r;
	}
	r = renderer_.init(config_.renderer);
	if (!ok(r)) {
		printf("nucleus: Renderer::init: %s\n", resultString(r));
		return r;
	}
	r = input_.init();
	if (!ok(r)) {
		printf("nucleus: Input::init: %s\n", resultString(r));
		return r;
	}
	r = debugText_.init(renderer_);
	if (!ok(r)) {
		printf("nucleus: DebugText::init: %s\n", resultString(r));
		return r;
	}
	return Result::Ok;
}

void Application::shutdownEngine()
{
	// Order: GPU users first, then the renderer (waits for RSX idle), then the rest.
	if (renderer_.initialized())
		rsxFinish(renderer_.context(), 1);
	debugText_.release();
	renderer_.shutdown();
	input_.shutdown();
	System::shutdown();
}

void Application::frame()
{
	const f32 dt = clock_.tick();
#ifdef NUCLEUS_PROFILE
	const u64 cpuStart = Clock::now();
#endif

	System::pollEvents();
	input_.update();
#ifdef NUCLEUS_PROFILE
	if (input_.pressed(BtnSelect))
		showStats_ = !showStats_;
#endif

	accumulator_ += dt;
	u32 steps = 0;
	while (accumulator_ >= config_.fixedStep && steps < config_.maxStepsPerFrame) {
		onFixedUpdate(config_.fixedStep);
		accumulator_ -= config_.fixedStep;
		++steps;
	}
	if (steps == config_.maxStepsPerFrame && accumulator_ >= config_.fixedStep)
		accumulator_ = 0.0f;	// too far behind: drop the backlog instead of slowing down further
	stepsLastFrame_ = steps;

	onUpdate(dt);

#ifdef NUCLEUS_PROFILE
	const u64 waitStart = Clock::now();
	renderer_.beginFrame();
	const u64 waitTicks = Clock::now() - waitStart;
	onRender(accumulator_ / config_.fixedStep);
	if (showStats_)
		drawStats();
	debugText_.flush();

	const f32 allMs = static_cast<f32>(Clock::toSeconds(Clock::now() - cpuStart) * 1000.0);
	renderer_.endFrame();
	// In the middle of the frame the PPU waits when the command buffer is full.
	waitMs_ = static_cast<f32>(Clock::toSeconds(waitTicks) * 1000.0) + renderer_.lastFrameStats().bufferWaitMs;
	cpuMs_ = allMs - waitMs_;

	frameMs_ = dt * 1000.0f;
	statTime_ += dt;
	++statFrames_;
	if (statTime_ >= 0.5f) {
		fps_ = static_cast<f32>(statFrames_) / statTime_;
		statTime_ = 0.0f;
		statFrames_ = 0;
	}
#else
	renderer_.beginFrame();
	onRender(accumulator_ / config_.fixedStep);
	debugText_.flush();
	renderer_.endFrame();
#endif
}

void Application::drawStats()
{
#ifdef NUCLEUS_PROFILE
	DebugText &t = debugText_;
	t.setColor(1.0f, 1.0f, 0.2f);
	const RenderStats &rs = renderer_.lastFrameStats();
	// Two lines (y = 0 and one line down): games start their own text two lines down.
	const s32 y = t.printf(0, 0, "FPS %5.1f  frame %5.2f ms  cpu %5.2f ms  wait %5.2f ms  steps %u", fps_, frameMs_,
						   cpuMs_, waitMs_, stepsLastFrame_);
	t.printf(0, y, "gpu %5.2f ms  draws %u  binds %u  tris %u  present %s", renderer_.gpuFrameMs(), rs.drawCalls,
			 rs.vertexBinds, rs.triangles, renderer_.presentMode() == PresentMode::Fifo ? "fifo" : "latest");
	t.setColor(1.0f, 1.0f, 1.0f);
#endif
}

} // namespace nucleus
