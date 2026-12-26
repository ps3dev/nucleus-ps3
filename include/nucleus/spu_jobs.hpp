/*! \file nucleus/spu_jobs.hpp
\brief SPU jobs on a job queue.
*/

#ifndef NUCLEUS_SPU_JOBS_HPP
#define NUCLEUS_SPU_JOBS_HPP

#include <nucleus/result.hpp>

#include <ppu-types.h>

struct _mars_context;

namespace nucleus {

/*! \brief What SpuJobs::init sets a queue up with. */
struct SpuJobsConfig {
	u32 spuCount = 5;	/*!< \brief SPUs of the context and its queue (the PS3 gives a game 6). */
	/*! \brief Jobs the queue holds, a power of 2 (16 to 16384); submitting waits for room. */
	u32 queueDepth = 256;
	/*! \brief Among queues on the same SPUs: the higher one gets an SPU that comes free. */
	u8 priority = 128;
};

/*! \brief A job's SPU program: a relocated copy of its ELF. */
class SpuProgram {
public:
	/*! \brief Creates an empty object. */
	SpuProgram() = default;
	/*! \brief Frees the copy, as release(). */
	~SpuProgram() { release(); }
	SpuProgram(const SpuProgram &) = delete;			/*!< \brief Not copyable. */
	SpuProgram &operator=(const SpuProgram &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Takes a job's SPU ELF.

	\param elf The ELF as linked (bin2o-embedded, as the library's built-in jobs are); copied.
	\param size Its size in bytes.
	\return Result::Ok, ErrAlreadyInitialized, ErrInvalidArgument or ErrSpu.
	*/
	Result init(const void *elf, u32 size);

	/*! \brief Frees the copy. No job may use it any more. */
	void release();
	/*! \brief Returns whether it holds a program. */
	bool valid() const { return ea_ != 0; }
	/*! \brief Returns the copy's address, for MARS. */
	u64 ea() const { return ea_; }

private:
	u64 ea_ = 0;
};

/*! \brief Counts the jobs submitted with it: wait() returns once they all finished.

It can be used again once they did.
*/
class SpuFence {
public:
	/*! \brief Creates an empty object. */
	SpuFence() = default;
	/*! \brief Frees the fence, as release(). */
	~SpuFence() { release(); }
	SpuFence(const SpuFence &) = delete;			/*!< \brief Not copyable. */
	SpuFence &operator=(const SpuFence &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates the fence.

	\return Result::Ok, ErrAlreadyInitialized or ErrSpu.
	*/
	Result init();

	/*! \brief Frees the fence. No job may use it any more. */
	void release();
	/*! \brief Returns whether init() succeeded. */
	bool valid() const { return ea_ != 0; }
	/*! \brief Returns the fence's address, for MARS. */
	u64 ea() const { return ea_; }

	/*! \brief Blocks until every job of the fence finished.

	\param timeoutUs Microseconds to wait at most; 0 waits for ever.
	\return Result::Ok; ErrSpu after the timeout, or when a job called marsJobFail() (count and
	first error printed to TTY); ErrNotInitialized.
	*/
	Result wait(u32 timeoutUs = 0);

	/*! \brief Tests the fence without blocking.

	\return True once every job finished.
	*/
	bool done() const;

private:
	u64 ea_ = 0;
};

/*! \brief A job descriptor: which program runs on which data.

Build it in this order: reset(), the inputs, the read-only entries, the sizes, then params() (the
job's own data sits after the DMA entries). It holds kSize bytes for all of them.

The descriptor, and what it names, must stay unchanged until its job finished. Neither may lie on a
PPU thread's stack (local variables, or an object created in main()): SPU DMA does not reach PPU
stacks, and the job's module would hang. SpuJobs::submit and addInput() refuse them.
*/
class SpuJob {
public:
	static constexpr u32 kSize = 256;	/*!< \brief The descriptor's size in bytes. */
	/*! \brief Bytes per input at most (MARS_JOB_DMA_SIZE_MAX). */
	static constexpr u32 kMaxInputBytes = 16384;
	static constexpr u32 kMaxReadOnly = 4;	/*!< \brief Read-only entries at most (MARS_JOB_RO_MAX). */

	/*! \brief Starts a new description.

	\param program The program to run; it must stay valid until the job finished.
	*/
	void reset(const SpuProgram &program);

	/*! \brief Adds input data, DMAed into the job's local storage before it runs (env->in, inputs
	back to back).

	\param data Where it is, 16-byte aligned.
	\param bytes Its size: a multiple of 16, up to kMaxInputBytes.
	\return False when it does not fit these rules or the descriptor; the job is then invalid until
	reset().
	*/
	bool addInput(const void *data, u32 bytes);

	/*! \brief Adds read-only data (env->ro[i]), after every input.

	Modules cache it by address and size for later jobs: use it for data that does not change while
	jobs use it.

	\param data Where it is, 16-byte aligned.
	\param bytes Its size: a multiple of 16.
	\return False as addInput().
	*/
	bool addReadOnly(const void *data, u32 bytes);

	/*! \brief Reserves an output buffer (env->out).

	\param bytes Its size, a multiple of 16.
	*/
	void setOutputSize(u32 bytes);

	/*! \brief Reserves a scratch buffer (env->scratch).

	\param bytes Its size, a multiple of 16.
	*/
	void setScratchSize(u32 bytes);

	/*! \brief Sets the program's stack size.

	\param bytes The size; 0: 8 KB.
	*/
	void setStackSize(u32 bytes);

	/*! \brief Has the output go to the input buffer (env->out == env->in): no output size. */
	void setInOut();

	/*! \brief The job's own data (MARS_JOB_USER_DATA on the SPU), after the DMA entries.

	\param bytes How much is needed.
	\return At least that many bytes, 8-byte aligned; nullptr when they do not fit.
	*/
	void *params(u32 bytes);

	/*! \brief The job's own data as a struct, as params(u32).

	\return The struct in the descriptor, for filling in; nullptr when it does not fit.
	*/
	template <class T> T *params() { return static_cast<T *>(params(sizeof(T))); }

	/*! \brief Returns whether the job was described without an error. */
	bool valid() const { return valid_; }
	/*! \brief Returns the MARS job descriptor (marsJob). */
	const void *descriptor() const { return words_; }

private:
	alignas(128) u64 words_[kSize / 8] = {};
	bool valid_ = false;
	bool sealed_ = false;	// params() taken: no more entries
};

/*! \brief SPU jobs, on a libspumars job queue.

A job is a short SPU program (an SPU ELF linked as a MARS job, see \ref guide_spu) run
once on a set of inputs: its module on an SPU DMAs the inputs into local storage, runs the program,
and the program DMAs its output back. While one job runs, the module already loads the next.

\code
SpuJobs jobs;       jobs.init();                 // MARS context and one job queue
SpuProgram program; program.init(elf, elfSize);  // relocated copy of the job's ELF
SpuFence fence;     fence.init();
static SpuJob job;                               // not on the stack: SPU DMA does not reach it
job.reset(program);
job.addInput(in, bytes);                         // 16-byte aligned, up to 16 KB each
job.setOutputSize(bytes);
auto *p = job.params<MyParams>();                // the job's own data, last
jobs.submit(job, fence);
fence.wait();                                    // every job of the fence finished
\endcode
*/
class SpuJobs {
public:
	/*! \brief Creates an empty object. */
	SpuJobs() = default;
	/*! \brief Frees the queue, as release(). */
	~SpuJobs() { release(); }
	SpuJobs(const SpuJobs &) = delete;				/*!< \brief Not copyable. */
	SpuJobs &operator=(const SpuJobs &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates a MARS context and a job queue on it.

	\param config The queue's settings.
	\return Result::Ok, ErrAlreadyInitialized, ErrInvalidArgument or ErrSpu.
	*/
	Result init(const SpuJobsConfig &config = SpuJobsConfig());

	/*! \brief Creates a second queue on another's SPUs, for work beside the Scene's.

	Its jobs run while the owner's wait behind a barrier, or when the owner has none. A queue gives
	an SPU back only once it has no job left to start, whatever the priorities: too much work here
	delays the Scene's (\ref guide_spu has figures).

	\param owner The queue whose context is shared; release this one before it.
	\param config The queue's settings; at most as many SPUs as the owner has.
	\return As the other init(), or ErrNotInitialized when the owner is not.
	*/
	Result init(SpuJobs &owner, const SpuJobsConfig &config);

	/*! \brief Frees the queue. It waits for nothing: every fence's jobs must have finished. */
	void release();
	/*! \brief Returns whether init() succeeded. */
	bool ready() const { return mars_ != nullptr; }
	/*! \brief Returns the number of SPUs the queue uses. */
	u32 spuCount() const { return spuCount_; }

	/*! \brief Queues a job. Waits while the queue is full.

	\param job The job; it must stay unchanged until it finished.
	\param fence Counts the job.
	\param group The job's group for barrier(), 0 to 15. 4 is PostProcess's MLAA's, 5 to 7 are the Scene's DeferredSpu lights',
	8 to 15 the \ref ParticleSystem "ParticleSystems'", one each.
	\return Result::Ok, ErrNotInitialized, ErrInvalidArgument or ErrSpu.
	*/
	Result submit(const SpuJob &job, const SpuFence &fence, u32 group = 0);

	/*! \brief Queues several jobs of one group on one fence, in one update: cheaper than one at a
	time.

	\param jobs The jobs; each must stay unchanged until it finished.
	\param count Their number.
	\param fence Counts them all.
	\param group Their group, as for submit().
	\return As submit().
	*/
	Result submitList(const SpuJob *const *jobs, u32 count, const SpuFence &fence, u32 group = 0);

	/*! \brief Orders jobs: those of some groups submitted after it start once those submitted
	before it finished.

	\param groupMask Bit g stands for group g.
	\return Result::Ok, ErrNotInitialized or ErrSpu.
	*/
	Result barrier(u16 groupMask);

	/*! \brief Returns the MARS context, for tasks and jobs submitted from them. */
	_mars_context *context() const { return mars_; }

	/*! \brief Returns the queue's address (marsJqId holds it and the context's), for jobs submitted
	from MARS tasks.
	*/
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
