// spu_demo: SPU jobs (SpuJobs) and synchronizing them with the GPU.
//
// 1. On the console, before the first frame: transforms kVectors float4 vectors by one matrix on
//    the PPU and in kJobs built-in transform jobs of 16 KB, on 5 SPUs and on 1, checks that the
//    SPUs got what the PPU got and prints the times: "spu_demo: benchmark PASSED" or "FAILED".
//    Then checks that an SPU reads and writes GPU labels and that job queue barriers hold.
// 2. Then every frame: SPU jobs write a texture in main memory that the GPU draws, ordered by two
//    GPU labels and a counter, without job queue barriers (see onRender). Moving diagonal stripes, without jags where the 16 bands meet,
//    mean every frame's bands were all written before the GPU read them, and none while it did.

#include <nucleus/nucleus.hpp>
#include <nucleus/spu/label_job.h>
#include <nucleus/spu/transform_job.h>

#include <malloc.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <sys/systime.h>

#include "stripes_params.h"
#include "stripes_job.h"	// spu/stripes.c, linked in with bin2o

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

bool runBenchmark()
{
	printf("spu_demo: %u vectors, %u jobs of %u, %u rounds\n", kVectors, kJobs, kVectorsPerJob, kRounds);

	Vector4 *in = static_cast<Vector4 *>(memalign(128, kVectors * sizeof(Vector4)));
	Vector4 *out = static_cast<Vector4 *>(memalign(128, kVectors * sizeof(Vector4)));
	Vector4 *expected = static_cast<Vector4 *>(memalign(128, kVectors * sizeof(Vector4)));
	bool passed = in && out && expected;
	if (passed) {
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

		const u32 spuCounts[] = { 5, 1 };
		for (u32 spus : spuCounts) {
			const Run run = runOnSpus(spus, in, out, expected, m);
			if (run.ok)
				printf("spu_demo: %u SPU%s        best %6llu us, average %6llu us, %.2f us a job, max difference "
					   "%g\n",
					   spus, spus == 1 ? " " : "s", static_cast<unsigned long long>(run.bestUs),
					   static_cast<unsigned long long>(run.totalUs / kRounds),
					   static_cast<double>(run.bestUs) / kJobs, static_cast<double>(run.maxDiff));
			else
				printf("spu_demo: %u SPUs: FAIL (max difference %g)\n", spus, static_cast<double>(run.maxDiff));
			passed = passed && run.ok;
		}
	} else {
		printf("spu_demo: out of memory\n");
	}

	free(expected);
	free(out);
	free(in);
	printf("spu_demo: benchmark %s\n", passed ? "PASSED" : "FAILED");
	return passed;
}

// Whether an SPU reaches the GPU's labels by DMA, with the PPU in control and a timeout on each
// step: a label job reads a label the PPU set, another writes one the PPU then reads. Runs on a
// context of its own (1 SPU): a job that hangs keeps its SPU, and the context cannot be destroyed
// then, so it is left as it is.
struct LabelProbe {
	bool readOk = false;
	bool writeOk = false;
	bool hung = false;
	bool barrierOk = false;		// a job, a barrier, a job: both ran
	u32 polls = 0;
	u32 seen = 0;
	u32 written = 0;
};

LabelProbe probeLabels(Renderer &renderer)
{
	LabelProbe probe;
	const u32 readLabel = Renderer::kUserLabelFirst + 2, writeLabel = Renderer::kUserLabelFirst + 3;
	volatile u32 *readAddr = renderer.labelAddress(readLabel);
	volatile u32 *writeAddr = renderer.labelAddress(writeLabel);

	// Left to leak when a job hangs: destroying them would wait for it.
	SpuJobs *jobs = new SpuJobs;
	SpuProgram *program = new SpuProgram;
	SpuFence *fence = new SpuFence;
	SpuJob *job = new SpuJob;
	NucleusLabelReport *report = static_cast<NucleusLabelReport *>(memalign(128, sizeof(NucleusLabelReport)));
	SpuJobsConfig config;
	config.spuCount = 1;
	Result r = jobs->init(config);
	if (ok(r)) r = BuiltinJobs::load(*program, BuiltinJobs::Id::Label);
	if (ok(r)) r = fence->init();
	if (!ok(r) || !report) {
		printf("spu_demo: label probe: setup failed: %s\n", resultString(r));
		probe.hung = true;	// keeps them, as above
		return probe;
	}
	memset(report, 0, sizeof(*report));

	// 1. The SPU reads a label the PPU wrote.
	*readAddr = 5;
	job->reset(*program);
	NucleusLabelParams *p = job->params<NucleusLabelParams>();
	p->label_ea = reinterpret_cast<uintptr_t>(readAddr);
	p->report_ea = reinterpret_cast<uintptr_t>(report);
	p->op = NUCLEUS_LABEL_WAIT;
	p->value = 5;
	p->max_polls = 1000;
	r = jobs->submit(*job, *fence);
	if (ok(r)) r = fence->wait(500000);
	if (!ok(r)) {
		printf("spu_demo: label probe: the SPU reading a label did not finish in 500 ms: it cannot DMA the "
			   "label area\n");
		probe.hung = true;
		return probe;
	}
	probe.polls = report->polls;
	probe.seen = report->label;
	probe.readOk = report->polls >= 1 && report->label == 5;

	// 2. The SPU writes a label the PPU reads.
	*writeAddr = 0;
	job->reset(*program);
	p = job->params<NucleusLabelParams>();
	p->label_ea = reinterpret_cast<uintptr_t>(writeAddr);
	p->op = NUCLEUS_LABEL_SIGNAL;
	p->value = 0x5a5a;
	r = jobs->submit(*job, *fence);
	if (ok(r)) r = fence->wait(500000);
	if (!ok(r)) {
		printf("spu_demo: label probe: the SPU writing a label did not finish in 500 ms\n");
		probe.hung = true;
		return probe;
	}
	probe.written = *writeAddr;
	probe.writeOk = probe.written == 0x5a5a;

	printf("spu_demo: label probe: SPU read %s (polls %u, saw 0x%x), SPU write %s (PPU sees 0x%x)\n",
		   probe.readOk ? "ok" : "FAILED", probe.polls, probe.seen, probe.writeOk ? "ok" : "FAILED", probe.written);

	// 3. A job, a barrier, a job: a label wait that is met at once, then a label write.
	SpuJob *second = new SpuJob;
	*writeAddr = 0;
	job->reset(*program);
	p = job->params<NucleusLabelParams>();
	p->label_ea = reinterpret_cast<uintptr_t>(readAddr);
	p->op = NUCLEUS_LABEL_WAIT;
	p->value = 5;
	p->max_polls = 1000;
	second->reset(*program);
	NucleusLabelParams *q = second->params<NucleusLabelParams>();
	q->label_ea = reinterpret_cast<uintptr_t>(writeAddr);
	q->op = NUCLEUS_LABEL_SIGNAL;
	q->value = 0x6b6b;
	r = jobs->submit(*job, *fence);
	if (ok(r)) r = jobs->barrier(1);
	if (ok(r)) r = jobs->submit(*second, *fence);
	if (ok(r)) r = fence->wait(500000);
	if (!ok(r)) {
		printf("spu_demo: barrier probe: a job, a barrier, a job did not finish in 500 ms (label 0x%x): the "
			   "barrier holds them\n",
			   *writeAddr);
		fflush(stdout);
		return probe;	// the context is left as it is
	}
	probe.barrierOk = *writeAddr == 0x6b6b;
	printf("spu_demo: barrier probe: %s\n", probe.barrierOk ? "ok" : "FAILED (the second job did not write)");
	delete second;
	delete job;
	delete fence;
	delete program;
	delete jobs;
	free(report);
	return probe;
}

// The texture the SPUs write and its bands, one job each (16 KB: the most a job puts at once).
constexpr u32 kTexSize = 256;
constexpr u32 kBandRows = 16;
constexpr u32 kBands = kTexSize / kBandRows;
// GPU labels: the GPU writes kLabelGpuAt at the start of each frame's drawing (band 0 reports it);
// the SPUs write kLabelSpuDone + set once they have written the frame's texture. One per set: the
// PPU runs ahead, so the next frame's jobs may finish before the GPU waits for this frame's, and
// the GPU waits for an exact value.
constexpr u32 kLabelGpuAt = Renderer::kUserLabelFirst;
constexpr u32 kLabelSpuDone = Renderer::kUserLabelFirst + 1;	// to + kSets
// Textures, jobs, counters and labels: a set for each frame the PPU may have on the way.
constexpr u32 kSets = Renderer::kFramesInFlight;

class SpuDemo : public Application {
protected:
	Result onInit() override
	{
		benchmarkPassed_ = runBenchmark();
		probe_ = probeLabels(renderer());
		synced_ = probe_.readOk && probe_.writeOk;

		renderer().setClearColor(0.08f, 0.08f, 0.1f);
		Result r = jobs_.init();
		if (ok(r)) r = stripesProgram_.init(stripes_job, stripes_job_size);
		for (SpuFence &f : fences_)
			if (ok(r)) r = f.init();
		for (Texture &t : textures_)
			if (ok(r)) r = t.createInHostMemory(renderer(), kTexSize, kTexSize);
		if (ok(r)) r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r)) r = Primitives::createPlane(plane_, 2.0f, 2.0f);
		if (ok(r)) r = scene_.init(4, 4);
		if (!ok(r))
			return r;
		reports_ = static_cast<StripesReport *>(memalign(128, kSets * sizeof(StripesReport)));
		counters_ = static_cast<u32 *>(memalign(128, kSets * 128));
		if (!reports_ || !counters_)
			return Result::ErrOutOfMemory;
		memset(reports_, 0, kSets * sizeof(StripesReport));
		memset(counters_, 0, kSets * 128);
		for (Texture &t : textures_)
			memset(t.data(), 0, t.sizeInBytes());
		gpuSignal_ = static_cast<volatile u32 *>(renderer().allocHostMemory(128, 128));
		if (!gpuSignal_)
			return Result::ErrHostAlloc;
		*gpuSignal_ = 0;

		for (u32 set = 0; set < kSets; ++set)
			*renderer().labelAddress(kLabelSpuDone + set) = 0;
		*renderer().labelAddress(kLabelGpuAt) = 0;

		material_.shader = &unlit_;
		material_.diffuseMap = &textures_[0];
		SceneNode *n = scene_.createNode();
		if (!n)
			return Result::ErrOutOfMemory;
		n->setRotation(Quat::rotationX(degToRad(90.0f)));	// the plane faces +Y: turned to face +Z
		n->setRenderable(&plane_, &material_);
		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 50.0f);
		camera_.lookAt(Point3(0.0f, 0.0f, 2.2f), Point3(0.0f, 0.0f, 0.0f));
		return Result::Ok;
	}

	void onShutdown() override
	{
		// Application::run finished the GPU; the SPUs may still wait for a label it will not write.
		// A queue whose jobs never finished cannot be destroyed: it is left as it is.
		bool finished = true;
		for (SpuFence &f : fences_)
			finished = ok(f.wait(1500000)) && finished;
		scene_.release();
		plane_.release();
		unlit_.release();
		for (Texture &t : textures_)
			t.release();
		renderer().freeHostMemory(const_cast<u32 *>(gpuSignal_));
		if (!finished) {
			printf("spu_demo: SPU jobs still running at the end: the job queue is left as it is\n");
			return;
		}
		for (SpuFence &f : fences_)
			f.release();
		stripesProgram_.release();
		jobs_.release();
		free(reports_);
		free(counters_);
	}

	void onUpdate(f32) override
	{
		if (input().pressed(BtnStart))
			quit();
	}

	void onRender(f32) override
	{
		if (!synced_) {
			DebugText &t = debugText();
			s32 y = 2 * t.lineHeight();
			t.setColor(1.0f, 0.5f, 0.4f);
			y = t.print(0, y, "nucleus spu_demo: SPUs cannot use GPU labels, no synced texture");
			t.setColor(1.0f, 1.0f, 1.0f);
			y = t.printf(0, y, "benchmark %s  label probe: read %s  write %s%s", benchmarkPassed_ ? "PASSED" : "FAILED",
						 probe_.readOk ? "ok" : "failed", probe_.writeOk ? "ok" : "failed",
						 probe_.hung ? "  (a probe job hung)" : "");
			t.print(0, y, "START: quit");
			return;
		}
		// The frame's jobs: kBands band jobs, no barriers, into texture set. Each writes its band and
		// counts it on the frame's counter; the last one writes the label the GPU waits for
		// (stripes_params.h). Their texture, descriptors and counter were last used kSets frames ago:
		// the renderer has waited for that frame on the GPU, so the GPU drew it and the SPUs
		// finished it.
		const u32 value = static_cast<u32>(renderer().frameIndex()) + 1;
		const u32 set = value % kSets;
		volatile u32 *counter = &counters_[set * 32];	// a 128-byte line each
		const u64 start = nowUs();
		if (!ok(fences_[set].wait(1000000))) {
			printf("spu_demo: the SPU jobs of frame %u did not finish\n", value - kSets);
			// How far the SPUs got: the label they write, the bands counted, band 0's report.
			printf("spu_demo: spu done label 0x%x (GPU waits for 0x%x); bands counted %u; band 0: ran %u, read GPU "
				   "word 0x%x, GPU label 0x%x\n",
				   *renderer().labelAddress(kLabelSpuDone + set), value - kSets, *counter, reports_[set].ran,
				   reports_[set].word, reports_[set].label);
			fflush(stdout);
			quit();
			return;
		}
		fenceWaitUs_ = nowUs() - start;
		lastReport_ = reports_[set];
		*counter = 0;

		const SpuJob *bands[kBands];
		for (u32 b = 0; b < kBands; ++b) {
			SpuJob &job = bandJobs_[set][b];
			job.reset(stripesProgram_);
			job.setOutputSize(kTexSize * kBandRows * 4);
			StripesParams *p = job.params<StripesParams>();
			p->out_ea = reinterpret_cast<uintptr_t>(static_cast<u8 *>(textures_[set].data()) +
													b * kBandRows * textures_[set].pitch());
			p->gpu_signal_ea = reinterpret_cast<uintptr_t>(gpuSignal_);
			p->gpu_label_ea = reinterpret_cast<uintptr_t>(renderer().labelAddress(kLabelGpuAt));
			p->spu_label_ea = reinterpret_cast<uintptr_t>(renderer().labelAddress(kLabelSpuDone + set));
			p->counter_ea = reinterpret_cast<uintptr_t>(counter);
			p->report_ea = b == 0 ? reinterpret_cast<uintptr_t>(&reports_[set]) : 0;
			p->width = kTexSize;
			p->first_row = b * kBandRows;
			p->rows = kBandRows;
			p->value = value;
			p->jobs = kBands;
			bands[b] = &job;
		}
		const Result r = jobs_.submitList(bands, kBands, fences_[set]);
		if (!ok(r)) {
			printf("spu_demo: submit failed: %s\n", resultString(r));
			quit();
			return;
		}

		// The GPU: tells the SPUs which frame it got to (for the report only), waits for this
		// frame's texture, then draws it.
		renderer().gpuWriteHostWord(gpuSignal_, value);
		renderer().gpuWriteLabel(kLabelGpuAt, value);
		renderer().gpuMark(5);	// Scene::render uses 1-4
		renderer().gpuWaitLabel(kLabelSpuDone + set, value);
		renderer().gpuMark(6);
		renderer().invalidateTextureCache();
		material_.diffuseMap = &textures_[set];
		scene_.render(renderer(), camera_);

		DebugText &t = debugText();
		s32 y = 2 * t.lineHeight();
		t.setColor(0.6f, 0.9f, 1.0f);
		y = t.print(0, y, "nucleus spu_demo: SPU-written texture, synced with GPU labels");
		t.setColor(1.0f, 1.0f, 1.0f);
		y = t.printf(0, y, "benchmark %s (see TTY)  %u band jobs of %u rows a frame on %u SPUs, no barriers",
					 benchmarkPassed_ ? "PASSED" : "FAILED", kBands, kBandRows, jobs_.spuCount());
#ifdef NUCLEUS_PROFILE	// GPU timestamps: profile builds only
		y = t.printf(0, y, "GPU waited for the SPUs %.2f ms  PPU fence wait %llu us", renderer().gpuMs(5, 6),
					 static_cast<unsigned long long>(fenceWaitUs_));
#else
		y = t.printf(0, y, "PPU fence wait %llu us", static_cast<unsigned long long>(fenceWaitUs_));
#endif
		y = t.printf(0, y, "band 0 %u frames ago (frame %u) read: GPU main-memory word %u, GPU label %u", kSets, value - kSets,
					 lastReport_.word, lastReport_.label);
		y = t.printf(0, y, "barrier probe %s", probe_.barrierOk ? "ok" : "failed");
		t.setColor(0.7f, 0.7f, 0.7f);
		t.print(0, y, "START: quit");
	}

private:
	bool benchmarkPassed_ = false;
	LabelProbe probe_;
	bool synced_ = false;
	SpuJobs jobs_;
	SpuProgram stripesProgram_;
	SpuFence fences_[kSets];
	SpuJob bandJobs_[kSets][kBands];
	StripesReport *reports_ = nullptr;	// band 0's wait for the GPU, per descriptor set
	u32 *counters_ = nullptr;					// bands written, per descriptor set (128 bytes apart)
	StripesReport lastReport_ = {};
	u64 fenceWaitUs_ = 0;
	Texture textures_[kSets];			// the SPUs write one while the GPU may still draw the others
	volatile u32 *gpuSignal_ = nullptr;	// host memory word the GPU writes (gpuWriteHostWord)
	ShaderProgram unlit_;
	Mesh plane_;
	Material material_;
	Scene scene_;
	Camera camera_;
};

} // namespace

int main()
{
	// On the heap: the job descriptors are members, and SPUs cannot reach the PPU stack.
	SpuDemo *demo = new SpuDemo;
	const int ret = demo->run();
	delete demo;
	return ret;
}
