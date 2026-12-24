// spu_job: an SPU program of your own, run on the job queue.
// spu/scale.c multiplies floats by a factor. The Makefile builds it and links it into this program.
// A job works on up to 16 KB per input, so the array is cut into pieces, a job each, which run side
// by side on 5 SPUs. The result is compared with the PPU's.
//
// Cross: run again   Start: quit

#include <malloc.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

#include "scale_job.h"	// spu/scale.c, built and linked in
#include "spu/scale_params.h"

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class SpuJobExample : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.1f, 0.1f, 0.15f);
		// SPUs read and write memory by DMA: aligned, and never on the stack.
		in_ = static_cast<f32 *>(memalign(128, kFloats * sizeof(f32)));
		out_ = static_cast<f32 *>(memalign(128, kFloats * sizeof(f32)));
		if (!in_ || !out_)
			return Result::ErrOutOfMemory;
		for (u32 i = 0; i < kFloats; ++i)
			in_[i] = static_cast<f32>(i % 1000);

		Result r = jobs_.init();
		if (ok(r)) r = program_.init(scale_job, scale_job_size);
		if (ok(r)) r = fence_.init();
		if (ok(r)) r = runJobs();
		return r;
	}

	void onUpdate(f32) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCross) && !ok(runJobs()))
			quit();
	}

	void onRender(f32) override
	{
		DebugText &text = debugText();
		s32 y = 2 * text.lineHeight();
		y = text.printf(0, y, "%u floats in %u jobs: %.3f ms, %u wrong", kFloats, kJobs, ms_, wrong_);
		text.print(0, y, "X: run again  START: quit");
	}

	void onShutdown() override
	{
		// Every job has finished (runJobs waits), so all of it may go.
		fence_.release();
		program_.release();
		jobs_.release();
		free(out_);
		free(in_);
	}

private:
	static constexpr u32 kPerJob = SpuJob::kMaxInputBytes / sizeof(f32);
	static constexpr u32 kJobs = 32;
	static constexpr u32 kFloats = kJobs * kPerJob;

	Result runJobs()
	{
		const f32 factor = 2.5f;
		const SpuJob *list[kJobs];
		for (u32 i = 0; i < kJobs; ++i) {
			// In this order: the program, the inputs, the sizes, then the job's own parameters.
			SpuJob &job = descriptors_[i];
			job.reset(program_);
			job.addInput(in_ + i * kPerJob, SpuJob::kMaxInputBytes);
			job.setOutputSize(SpuJob::kMaxInputBytes);
			ScaleParams *params = job.params<ScaleParams>();
			if (!params)
				return Result::ErrInvalidArgument;	// something above did not fit
			params->out_ea = reinterpret_cast<uintptr_t>(out_ + i * kPerJob);
			params->factor = factor;
			list[i] = &job;
		}

		const u64 start = Clock::now();
		Result r = jobs_.submitList(list, kJobs, fence_);
		if (ok(r)) r = fence_.wait();	// a game would go on, and test fence_.done() later
		ms_ = static_cast<f32>(Clock::toSeconds(Clock::now() - start) * 1000.0);
		if (!ok(r)) {
			printf("spu_job: %s\n", resultString(r));
			return r;
		}

		wrong_ = 0;
		for (u32 i = 0; i < kFloats; ++i)
			if (out_[i] != in_[i] * factor)
				++wrong_;
		printf("spu_job: %u floats in %u jobs: %.3f ms, %u wrong\n", kFloats, kJobs, ms_, wrong_);
		return Result::Ok;
	}

	SpuJobs jobs_;
	SpuProgram program_;
	SpuFence fence_;
	SpuJob descriptors_[kJobs];	// unchanged until their jobs finished; not on the stack either
	f32 *in_ = nullptr;
	f32 *out_ = nullptr;
	f32 ms_ = 0.0f;
	u32 wrong_ = 0;
};

int main(int, const char **)
{
	static SpuJobExample example;
	return example.run();
}
