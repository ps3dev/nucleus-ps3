#ifndef NUCLEUS_SPU_JOBS_HPP
#define NUCLEUS_SPU_JOBS_HPP

#include <nucleus/result.hpp>

#include <ppu-types.h>

struct _mars_context;

namespace nucleus {

// SPU jobs, on a libspumars job queue. A job is a short SPU program (an SPU ELF linked as a
// MARS job, see spu/ and the README) run once on a set of inputs: its module on an SPU DMAs the
// inputs into local storage, runs the program, and the program DMAs its output back. While one
// job runs, the module already loads the next.
//
//   SpuJobs jobs;       jobs.init();                       // MARS context and one job queue
//   SpuProgram program; program.init(elf, elfSize);         // relocated copy of the job's ELF
//   SpuFence fence;     fence.init();
//   SpuJob job;
//   job.reset(program);
//   job.addInput(in, bytes);                                // 16-byte aligned, up to 16 KB each
//   job.setOutputSize(bytes);
//   auto *p = job.params<MyParams>();                       // the job's own data, last
//   jobs.submit(job, fence);
//   fence.wait();                                           // every job of the fence finished
//
// A descriptor (SpuJob), and what it names, must stay unchanged until its job finished. Neither
// may lie on a PPU thread's stack (local variables, or an object created in main()): SPU DMA
// does not reach PPU stacks, and the job's module would hang. Submit and addInput refuse them.

struct SpuJobsConfig {
	u32 spuCount = 5;		// SPUs of the context and its queue (the PS3 gives a game 6)
	u32 queueDepth = 256;	// jobs the queue holds, a power of 2 (16 to 16384); submit waits for room
	u8 priority = 128;		// among queues on the same SPUs: the higher one gets an SPU that comes free
};

class SpuProgram {
public:
	SpuProgram() = default;
	~SpuProgram() { release(); }
	SpuProgram(const SpuProgram &) = delete;
	SpuProgram &operator=(const SpuProgram &) = delete;

	// elf: a job's SPU ELF as linked (bin2o-embedded, as the library's built-in jobs are).
	Result init(const void *elf, u32 size);
	void release();
	bool valid() const { return ea_ != 0; }
	u64 ea() const { return ea_; }

private:
	u64 ea_ = 0;
};

// Counts the jobs submitted with it: wait() returns once they all finished. Reusable once
// they did.
class SpuFence {
public:
	SpuFence() = default;
	~SpuFence() { release(); }
	SpuFence(const SpuFence &) = delete;
	SpuFence &operator=(const SpuFence &) = delete;

	Result init();
	void release();
	bool valid() const { return ea_ != 0; }
	u64 ea() const { return ea_; }

	// Blocks until every job of the fence finished; timeoutUs 0 waits for ever. A job that
	// called marsJobFail() makes it ErrSpu (count and first error printed to TTY).
	Result wait(u32 timeoutUs = 0);
	// True once every job finished, without blocking.
	bool done() const;

private:
	u64 ea_ = 0;
};

// A job descriptor of kSize bytes. Build it in this order: reset(), the inputs, the read-only
// entries, the sizes, then params() (the job's own data sits after the DMA entries).
class SpuJob {
public:
	static constexpr u32 kSize = 256;
	static constexpr u32 kMaxInputBytes = 16384;	// per input (MARS_JOB_DMA_SIZE_MAX)
	static constexpr u32 kMaxReadOnly = 4;			// MARS_JOB_RO_MAX

	void reset(const SpuProgram &program);
	// Input data, DMAed into the job's LS before it runs (env->in, inputs back to back): a
	// multiple of 16 bytes from a 16-byte aligned address, up to kMaxInputBytes each. False when
	// not (the job is then invalid until reset).
	bool addInput(const void *data, u32 bytes);
	// Read-only data (env->ro[i]), after every input. Modules cache it by address and size for
	// later jobs: for data that does not change while jobs use it.
	bool addReadOnly(const void *data, u32 bytes);
	void setOutputSize(u32 bytes);	// env->out: a multiple of 16
	void setScratchSize(u32 bytes);	// env->scratch: a multiple of 16
	void setStackSize(u32 bytes);	// 0: 8 KB
	// The output goes to the input buffer (env->out == env->in): no output size.
	void setInOut();

	// The job's own data (MARS_JOB_USER_DATA on the SPU), after the DMA entries: at least
	// bytes, or nullptr when it does not fit. 8-byte aligned.
	void *params(u32 bytes);
	template <class T> T *params() { return static_cast<T *>(params(sizeof(T))); }

	bool valid() const { return valid_; }
	// The MARS job descriptor (marsJob).
	const void *descriptor() const { return words_; }

private:
	alignas(128) u64 words_[kSize / 8] = {};
	bool valid_ = false;
	bool sealed_ = false;	// params() taken: no more entries
};

class SpuJobs {
public:
	SpuJobs() = default;
	~SpuJobs() { release(); }
	SpuJobs(const SpuJobs &) = delete;
	SpuJobs &operator=(const SpuJobs &) = delete;

	Result init(const SpuJobsConfig &config = SpuJobsConfig());
	// A second queue on owner's SPUs (at most as many as owner has), for work beside the Scene's:
	// its jobs run while owner's wait behind a barrier, or when owner has none. A queue gives an
	// SPU back only once it has no job left to start, whatever the priorities: too much work here
	// delays the Scene's (the README has figures). Release it before owner.
	Result init(SpuJobs &owner, const SpuJobsConfig &config);
	// Waits for nothing: every fence's jobs must have finished.
	void release();
	bool ready() const { return mars_ != nullptr; }
	u32 spuCount() const { return spuCount_; }

	// Queues the job in group (0-15; 5-7 are the Scene's DeferredSpu lights', 8-15 the
	// ParticleSystems', one each), counted on fence.
	// Waits while the queue is full.
	Result submit(const SpuJob &job, const SpuFence &fence, u32 group = 0);
	// Several jobs of one group on one fence, in one update: cheaper than one at a time.
	Result submitList(const SpuJob *const *jobs, u32 count, const SpuFence &fence, u32 group = 0);
	// Jobs of the groups in groupMask submitted after it start once those submitted before it
	// finished.
	Result barrier(u16 groupMask);

	// The MARS context and the queue's id (marsJqId: context and queue addresses), for jobs
	// submitted from MARS tasks.
	_mars_context *context() const { return mars_; }
	u64 queueEa() const { return jqEa_; }

private:
	Result createQueue(_mars_context *mars, const SpuJobsConfig &config);

	_mars_context *mars_ = nullptr;
	u64 jqEa_ = 0;	// marsJqId::jq_ea; mars_context_ea is mars_
	u32 spuCount_ = 0;
	bool ownsContext_ = false;
};

} // namespace nucleus

#endif
