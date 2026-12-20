// spu_demo: tests the SPU job queue (SpuJobs) with the built-in transform job, on the console.
//
// Transforms kVectors float4 vectors by one matrix on the PPU and in kJobs SPU jobs of 16 KB, on
// 5 SPUs and on 1, checks that the SPUs got what the PPU got and prints the times. Ends with
// "spu_demo PASSED" or "spu_demo FAILED".

#include <nucleus/builtin_jobs.hpp>
#include <nucleus/math.hpp>
#include <nucleus/spu/transform_job.h>
#include <nucleus/spu_jobs.hpp>

#include <malloc.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <sys/systime.h>

using namespace nucleus;

namespace {

constexpr u32 kVectorsPerJob = SpuJob::kMaxInputBytes / 16;	// 1024
constexpr u32 kJobs = 64;
constexpr u32 kVectors = kJobs * kVectorsPerJob;			// 65536: 1 MB in, 1 MB out
constexpr u32 kRounds = 10;

u64 nowUs()
{
	return sysGetSystemTime();
}

// Largest difference between the SPU's and the PPU's results, over every component.
float maxDifference(const Vector4 *a, const Vector4 *b)
{
	float worst = 0.0f;
	for (u32 i = 0; i < kVectors; ++i) {
		const Vector4 d = absPerElem(a[i] - b[i]);
		worst = fmaxf(worst, maxElem(d));
	}
	return worst;
}

struct Run {
	u32 spus = 0;
	u64 bestUs = ~0ull;
	u64 totalUs = 0;
	float maxDiff = 0.0f;
	bool ok = false;
};

// Runs kRounds of kJobs transform jobs on a context of spus SPUs.
Run runOnSpus(u32 spus, const Vector4 *in, Vector4 *out, const Vector4 *expected, const Matrix4 &m)
{
	Run run;
	run.spus = spus;

	SpuJobsConfig config;
	config.spuCount = spus;
	SpuJobs jobs;
	SpuProgram program;
	SpuFence fence;
	Result r = jobs.init(config);
	if (ok(r)) r = BuiltinJobs::load(program, BuiltinJobs::Id::Transform);
	if (ok(r)) r = fence.init();
	if (!ok(r)) {
		printf("spu_demo: SPU setup on %u SPUs failed: %s\n", spus, resultString(r));
		return run;
	}

	// The descriptors stay as they are while their jobs run: one per job, built once.
	static SpuJob descriptors[kJobs];
	const SpuJob *list[kJobs];
	for (u32 j = 0; j < kJobs; ++j) {
		SpuJob &job = descriptors[j];
		job.reset(program);
		job.addInput(&in[j * kVectorsPerJob], kVectorsPerJob * 16);
		job.setOutputSize(kVectorsPerJob * 16);
		NucleusTransformParams *p = job.params<NucleusTransformParams>();
		if (!p || !job.valid()) {
			printf("spu_demo: job %u could not be built\n", j);
			return run;
		}
		p->out_ea = reinterpret_cast<uintptr_t>(&out[j * kVectorsPerJob]);
		for (u32 c = 0; c < 4; ++c)
			for (u32 k = 0; k < 4; ++k)
				p->matrix[c * 4 + k] = m.getElem(c, k);
		list[j] = &job;
	}

	run.ok = true;
	for (u32 round = 0; round < kRounds; ++round) {
		memset(static_cast<void *>(out), 0, kVectors * sizeof(Vector4));	// so stale results cannot pass
		const u64 start = nowUs();
		r = jobs.submitList(list, kJobs, fence);
		if (ok(r))
			r = fence.wait(2000000);
		const u64 us = nowUs() - start;
		if (!ok(r)) {
			printf("spu_demo: round %u on %u SPUs failed: %s\n", round, spus, resultString(r));
			run.ok = false;
			break;
		}
		run.totalUs += us;
		if (us < run.bestUs)
			run.bestUs = us;
		run.maxDiff = fmaxf(run.maxDiff, maxDifference(out, expected));
	}
	if (run.maxDiff > 1e-4f)
		run.ok = false;

	fence.release();
	program.release();
	jobs.release();
	return run;
}

} // namespace

int main()
{
	printf("spu_demo: %u vectors, %u jobs of %u, %u rounds\n", kVectors, kJobs, kVectorsPerJob, kRounds);

	Vector4 *in = static_cast<Vector4 *>(memalign(128, kVectors * sizeof(Vector4)));
	Vector4 *out = static_cast<Vector4 *>(memalign(128, kVectors * sizeof(Vector4)));
	Vector4 *expected = static_cast<Vector4 *>(memalign(128, kVectors * sizeof(Vector4)));
	if (!in || !out || !expected) {
		printf("spu_demo: out of memory\nspu_demo FAILED\n");
		return 1;
	}
	for (u32 i = 0; i < kVectors; ++i)
		in[i] = Vector4(static_cast<float>(i % 97) - 48.0f, static_cast<float>(i % 53) * 0.5f,
						static_cast<float>(i % 31) * -0.25f, 1.0f);

	const Matrix4 m = Matrix4::translation(Vector3(1.5f, -2.0f, 3.25f)) * Matrix4::rotationY(0.7f) *
					  Matrix4::rotationX(-0.3f) * Matrix4::scale(Vector3(1.0f, 2.0f, 0.5f));

	// The PPU reference, timed the same way.
	u64 ppuBest = ~0ull;
	for (u32 round = 0; round < kRounds; ++round) {
		const u64 start = nowUs();
		for (u32 i = 0; i < kVectors; ++i)
			expected[i] = m * in[i];
		const u64 us = nowUs() - start;
		if (us < ppuBest)
			ppuBest = us;
	}
	printf("spu_demo: PPU          best %6llu us\n", static_cast<unsigned long long>(ppuBest));

	bool passed = true;
	const u32 spuCounts[] = { 5, 1 };
	for (u32 spus : spuCounts) {
		const Run run = runOnSpus(spus, in, out, expected, m);
		if (run.ok)
			printf("spu_demo: %u SPU%s        best %6llu us, average %6llu us, %.2f us a job, max difference %g\n",
				   spus, spus == 1 ? " " : "s", static_cast<unsigned long long>(run.bestUs),
				   static_cast<unsigned long long>(run.totalUs / kRounds),
				   static_cast<double>(run.bestUs) / kJobs, static_cast<double>(run.maxDiff));
		else
			printf("spu_demo: %u SPUs: FAIL (max difference %g)\n", spus, static_cast<double>(run.maxDiff));
		passed = passed && run.ok;
	}

	free(expected);
	free(out);
	free(in);
	printf("spu_demo %s\n", passed ? "PASSED" : "FAILED");
	return passed ? 0 : 1;
}
