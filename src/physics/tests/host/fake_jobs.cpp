// Stand-in for SpuJobs and SPU DMA, for the tests on the PC: queued jobs run when a fence is
// waited for, those between two barriers in random order. testLate: asked whether it is done, a
// fence finds that some of the queue ran meanwhile, or nothing.

#include <nucleus/builtin_jobs.hpp>
#include <nucleus/spu_jobs.hpp>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <mars/job.h>
#include <spu_mfcio.h>

extern "C" {
void job_changes(const marsJobEnv *env, const marsJob *job);
void job_pairs(const marsJobEnv *env, const marsJob *job);
void job_sleep(const marsJobEnv *env, const marsJob *job);
void job_contacts(const marsJobEnv *env, const marsJob *job);
void job_solve(const marsJobEnv *env, const marsJob *job);
uint32_t test_dma_mask;
}

namespace {

typedef void (*JobMain)(const marsJobEnv *, const marsJob *);
JobMain kMains[5] = {job_changes, job_pairs, job_sleep, job_contacts, job_solve};

void check(bool good, const char *what)
{
	if (!good) {
		printf("fake jobs: %s\n", what);
		abort();
	}
}

struct Dma {
	volatile void *ls;
	uint64_t ea;
	uint32_t bytes, tag;
	int put;
};
Dma dmas[16];		// the SPU's own queue holds as many
uint32_t dmaCount;

struct Entry {
	const marsJob *job;		// nullptr: a barrier
	uint64_t fence;
};
Entry queue[128];
uint32_t queued;
uint32_t seed = 1;
uint64_t fences;

void run(const marsJob *job)
{
	// On the console 28 KB are for the program, 56 KB for the contacts', and 8 KB for the stack.
	const uint32_t program = reinterpret_cast<JobMain>(job->program) == job_contacts ? 56 * 1024 : 28 * 1024;
	check(job->in_bytes + job->scratch_bytes + program + 8 * 1024 <= MARS_JOB_LS_MAX, "the job does not fit");
	marsJobEnv env;
	check(!posix_memalign(&env.in, 128, job->in_bytes) && !posix_memalign(&env.scratch, 128, job->scratch_bytes), "memory");
	memcpy(env.in, reinterpret_cast<const void *>(job->in), job->in_bytes);
	memset(env.scratch, 0xa5, job->scratch_bytes);
	reinterpret_cast<JobMain>(job->program)(&env, job);
	check(dmaCount == 0, "a job returned before its DMA was done");
	free(env.in);
	free(env.scratch);
}

uint32_t next(uint32_t below)
{
	seed = seed * 1664525u + 1013904223u;
	return (seed >> 8) % below;
}

// The jobs up to the next barrier.
void runPhase()
{
	uint32_t end = 0;
	while (end < queued && queue[end].job)
		++end;
	for (uint32_t i = 0; i < end; ++i) {
		const uint32_t k = i + next(end - i);
		const Entry e = queue[k];
		queue[k] = queue[i];
		run(e.job);
	}
	if (end < queued)
		++end;
	queued -= end;
	memmove(queue, queue + end, queued * sizeof(Entry));
}

bool finished(uint64_t fence)
{
	for (uint32_t i = 0; i < queued; ++i)
		if (queue[i].job && queue[i].fence == fence)
			return false;
	return true;
}

} // namespace

void test_dma(volatile void *ls, uint64_t ea, uint32_t bytes, uint32_t tag, int put)
{
	check(bytes && bytes <= 16384 && bytes % 16 == 0, "DMA of a wrong size");
	check(reinterpret_cast<uintptr_t>(ls) % 16 == 0 && ea % 16 == 0, "DMA not on 16 bytes");
	check(tag > 2 && tag < 29, "a tag that is not the job's");
	if (dmaCount == 16)
		test_dma_wait(1u << dmas[0].tag);	// the SPU would wait for room
	if (!put) {
		// Fenced: the tag's earlier transfers come first, such as this buffer's put.
		test_dma_wait(1u << tag);
		memset(const_cast<void *>(ls), 0xa5, bytes);
	}
	check(dmaCount < 16, "DMA queue");
	dmas[dmaCount++] = {ls, ea, bytes, tag, put};
}

void test_dma_wait(uint32_t mask)
{
	uint32_t left = 0;
	for (uint32_t i = 0; i < dmaCount; ++i) {
		const Dma d = dmas[i];
		void *ls = const_cast<void *>(d.ls), *main = reinterpret_cast<void *>(d.ea);
		if (!(mask >> d.tag & 1))
			dmas[left++] = d;
		else if (d.put)
			memcpy(main, ls, d.bytes);
		else
			memcpy(ls, main, d.bytes);
	}
	dmaCount = left;
}

bool testLate;

namespace nucleus {

const char *resultString(Result) { return "?"; }

Result BuiltinJobs::load(SpuProgram &program, Id id)
{
	return program.init(&kMains[static_cast<u32>(id) - static_cast<u32>(Id::PhysicsChanges)], 1);
}

Result SpuProgram::init(const void *elf, u32)
{
	ea_ = reinterpret_cast<uintptr_t>(*static_cast<const JobMain *>(elf));
	return Result::Ok;
}
void SpuProgram::release() { ea_ = 0; }

Result SpuFence::init()
{
	ea_ = ++fences;
	return Result::Ok;
}
void SpuFence::release() { ea_ = 0; }
Result SpuFence::wait(u32)
{
	while (!finished(ea_))
		runPhase();
	return Result::Ok;
}
bool SpuFence::done() const
{
	for (uint32_t phases = testLate ? next(5) : 128; phases && queued; --phases)
		runPhase();
	return finished(ea_);
}

void SpuJob::reset(const SpuProgram &program)
{
	memset(words_, 0, sizeof(words_));
	reinterpret_cast<marsJob *>(words_)->program = program.ea();
	valid_ = true;
}
bool SpuJob::addInput(const void *data, u32 bytes)
{
	reinterpret_cast<marsJob *>(words_)->in = reinterpret_cast<uintptr_t>(data);
	reinterpret_cast<marsJob *>(words_)->in_bytes = bytes;
	return true;
}
void SpuJob::setScratchSize(u32 bytes) { reinterpret_cast<marsJob *>(words_)->scratch_bytes = bytes; }
void *SpuJob::params(u32) { return reinterpret_cast<marsJob *>(words_)->data; }

Result SpuJobs::init(const SpuJobsConfig &config)
{
	mars_ = reinterpret_cast<_mars_context *>(this);
	spuCount_ = config.spuCount;
	return Result::Ok;
}
void SpuJobs::release() { mars_ = nullptr; }
Result SpuJobs::submitList(const SpuJob *const *jobs, u32 count, const SpuFence &fence, u32)
{
	for (u32 i = 0; i < count; ++i)
		queue[queued++] = {static_cast<const marsJob *>(jobs[i]->descriptor()), fence.ea()};
	return Result::Ok;
}
Result SpuJobs::barrier(u16)
{
	check(queued < 100, "the queue is full");
	queue[queued++] = {nullptr, 0};
	return Result::Ok;
}

} // namespace nucleus
