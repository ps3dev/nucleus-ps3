#include <nucleus/spu_jobs.hpp>

#include "spu_system.h"

#include <stdio.h>
#include <string.h>

// PSL1GHT's headers are not C++17-clean.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wignored-qualifiers"
#pragma GCC diagnostic ignored "-Wregister"
#include <mars/context.h>
#include <mars/jq.h>
#include <sys/spu.h>
#pragma GCC diagnostic pop

namespace nucleus {

namespace {

// sysSpuInitialize may be called once per process.
bool g_spuInitialized = false;

} // namespace

Result initSpuSystem()
{
	if (!g_spuInitialized) {
		const s32 ret = sysSpuInitialize(6, 0);
		if (ret != 0) {
			printf("nucleus: sysSpuInitialize failed: 0x%08x\n", static_cast<u32>(ret));
			return Result::ErrSpu;
		}
		g_spuInitialized = true;
	}
	return Result::Ok;
}

namespace {

Result marsFailed(const char *what, int ret)
{
	printf("nucleus: %s failed: MARS error %d\n", what, ret);
	return Result::ErrSpu;
}

static_assert(SpuJob::kMaxInputBytes == MARS_JOB_DMA_SIZE_MAX && SpuJob::kMaxReadOnly == MARS_JOB_RO_MAX &&
				  SpuJob::kSize % 16 == 0 && SpuJob::kSize <= MARS_JOB_SIZE_MAX,
			  "SpuJob constants follow MARS");

marsJob *asJob(u64 *words)
{
	return reinterpret_cast<marsJob *>(words);
}

const marsJob *asJob(const void *words)
{
	return static_cast<const marsJob *>(words);
}

marsJqId queueId(_mars_context *mars, u64 jqEa)
{
	marsJqId id;
	id.mars_context_ea = marsPtrToEa(mars);
	id.jq_ea = jqEa;
	return id;
}

// PPU thread stacks lie at 0xD0000000 and up, where SPU DMA does not reach: a descriptor or data
// there would hang its job queue module.
bool inPpuStack(const void *p)
{
	return reinterpret_cast<uintptr_t>(p) >= 0xd0000000u && reinterpret_cast<uintptr_t>(p) < 0xe0000000u;
}

bool refuseStack(const void *p, const char *what)
{
	if (!inPpuStack(p))
		return false;
	printf("nucleus: %s at %p is on a PPU stack, which SPUs cannot reach\n", what, p);
	return true;
}

bool aligned16(const void *data, u32 bytes)
{
	return ((reinterpret_cast<uintptr_t>(data) | bytes) & 0xf) == 0;
}

} // namespace

//---------------------------------------------------------------------------------------------

Result SpuProgram::init(const void *elf, u32 size)
{
	if (ea_)
		return Result::ErrAlreadyInitialized;
	if (!elf || size == 0)
		return Result::ErrInvalidArgument;
	const int ret = marsJobProgramCreate(elf, size, &ea_);
	if (ret != MARS_SUCCESS) {
		ea_ = 0;
		return marsFailed("marsJobProgramCreate", ret);
	}
	return Result::Ok;
}

void SpuProgram::release()
{
	if (ea_)
		marsJobProgramDestroy(ea_);
	ea_ = 0;
}

//---------------------------------------------------------------------------------------------

Result SpuFence::init()
{
	if (ea_)
		return Result::ErrAlreadyInitialized;
	const int ret = marsJqFenceCreate(&ea_);
	if (ret != MARS_SUCCESS) {
		ea_ = 0;
		return marsFailed("marsJqFenceCreate", ret);
	}
	return Result::Ok;
}

void SpuFence::release()
{
	if (ea_)
		marsJqFenceDestroy(ea_);
	ea_ = 0;
}

Result SpuFence::wait(u32 timeoutUs)
{
	if (!ea_)
		return Result::ErrNotInitialized;
	const int ret = timeoutUs ? marsJqFenceWaitTimeout(ea_, timeoutUs) : marsJqFenceWait(ea_);
	if (ret != MARS_SUCCESS)
		return marsFailed(timeoutUs ? "marsJqFenceWaitTimeout" : "marsJqFenceWait", ret);
	u32 count = 0;
	s32 error = 0;
	if (marsJqFenceFailed(ea_, &count, &error) == MARS_SUCCESS && count) {
		printf("nucleus: %u SPU jobs failed, the first with error %d\n", count, error);
		return Result::ErrSpu;
	}
	return Result::Ok;
}

bool SpuFence::done() const
{
	return ea_ && marsJqFenceTryWait(ea_) == MARS_SUCCESS;
}

//---------------------------------------------------------------------------------------------

void SpuJob::reset(const SpuProgram &program)
{
	memset(words_, 0, sizeof(words_));
	marsJobHeader &h = asJob(words_)->header;
	h.program_ea = program.ea();
	h.size = kSize;
	valid_ = program.valid();
	sealed_ = false;
}

bool SpuJob::addInput(const void *data, u32 bytes)
{
	marsJobHeader &h = asJob(words_)->header;
	if (!valid_ || sealed_ || h.num_ro || !data || bytes == 0 || bytes > kMaxInputBytes ||
		!aligned16(data, bytes) || refuseStack(data, "SPU job input")) {
		valid_ = false;
		return false;
	}
	const u64 ea = marsPtrToEa(data);
	const u32 entries = h.num_in + h.num_ro;
	if ((entries && h.dma_ea_high != static_cast<u32>(ea >> 32)) ||
		MARS_JOB_HEADER_SIZE + (entries + 1) * sizeof(marsJobDma) > kSize) {
		valid_ = false;
		return false;
	}
	h.dma_ea_high = static_cast<u32>(ea >> 32);
	marsJobDmaSet(&MARS_JOB_DMA(asJob(words_))[h.num_in], bytes, ea);
	++h.num_in;
	h.in_size += bytes;
	return true;
}

bool SpuJob::addReadOnly(const void *data, u32 bytes)
{
	marsJobHeader &h = asJob(words_)->header;
	if (!valid_ || sealed_ || h.num_ro >= kMaxReadOnly || !data || bytes == 0 || !aligned16(data, bytes) ||
		refuseStack(data, "SPU job read-only data")) {
		valid_ = false;
		return false;
	}
	const u64 ea = marsPtrToEa(data);
	const u32 entries = h.num_in + h.num_ro;
	if ((entries && h.dma_ea_high != static_cast<u32>(ea >> 32)) ||
		MARS_JOB_HEADER_SIZE + (entries + 1) * sizeof(marsJobDma) > kSize) {
		valid_ = false;
		return false;
	}
	h.dma_ea_high = static_cast<u32>(ea >> 32);
	marsJobDmaSet(&MARS_JOB_DMA(asJob(words_))[entries], bytes, ea);
	++h.num_ro;
	return true;
}

void SpuJob::setOutputSize(u32 bytes)
{
	asJob(words_)->header.out_size = (bytes + 15) & ~15u;
}

void SpuJob::setScratchSize(u32 bytes)
{
	asJob(words_)->header.scratch_size = (bytes + 15) & ~15u;
}

void SpuJob::setStackSize(u32 bytes)
{
	asJob(words_)->header.stack_size = (bytes + 15) & ~15u;
}

void SpuJob::setInOut()
{
	asJob(words_)->header.flags |= MARS_JOB_FLAG_INOUT;
	asJob(words_)->header.out_size = 0;
}

void *SpuJob::params(u32 bytes)
{
	marsJob *j = asJob(words_);
	void *p = MARS_JOB_USER_DATA(j);
	const u32 offset = static_cast<u32>(static_cast<u8 *>(p) - reinterpret_cast<u8 *>(words_));
	if (!valid_ || offset + bytes > kSize)
		return nullptr;
	sealed_ = true;
	return p;
}

//---------------------------------------------------------------------------------------------

static bool validConfig(const SpuJobsConfig &config, u32 maxSpus)
{
	return config.spuCount != 0 && config.spuCount <= maxSpus && config.queueDepth >= MARS_JQ_DEPTH_MIN &&
		   config.queueDepth <= MARS_JQ_DEPTH_MAX && !(config.queueDepth & (config.queueDepth - 1));
}

Result SpuJobs::init(const SpuJobsConfig &config)
{
	if (mars_)
		return Result::ErrAlreadyInitialized;
	if (!validConfig(config, 6))
		return Result::ErrInvalidArgument;

	Result r = initSpuSystem();
	if (!ok(r))
		return r;

	_mars_context *mars = nullptr;
	const int ret = marsContextCreate(&mars, config.spuCount, 200, 100);
	if (ret != MARS_SUCCESS)
		return marsFailed("marsContextCreate", ret);
	r = createQueue(mars, config);
	if (!ok(r)) {
		marsContextDestroy(mars);
		return r;
	}
	ownsContext_ = true;
	return Result::Ok;
}

Result SpuJobs::init(SpuJobs &owner, const SpuJobsConfig &config)
{
	if (mars_)
		return Result::ErrAlreadyInitialized;
	if (!owner.mars_)
		return Result::ErrNotInitialized;
	if (!validConfig(config, owner.spuCount_))
		return Result::ErrInvalidArgument;
	return createQueue(owner.mars_, config);
}

Result SpuJobs::createQueue(_mars_context *mars, const SpuJobsConfig &config)
{
	marsJqParams params = {};
	params.depth = config.queueDepth;
	params.num_spus = static_cast<u8>(config.spuCount);
	params.priority = config.priority;
	marsJqId jq;
	const int ret = marsJqCreate(mars, &jq, "nucleus", &params);
	if (ret != MARS_SUCCESS)
		return marsFailed("marsJqCreate", ret);
	mars_ = mars;
	jqEa_ = jq.jq_ea;
	spuCount_ = config.spuCount;
	return Result::Ok;
}

void SpuJobs::release()
{
	if (!mars_)
		return;
	marsJqId jq = queueId(mars_, jqEa_);
	int ret = marsJqDestroy(&jq);
	if (ret != MARS_SUCCESS)
		marsFailed("marsJqDestroy", ret);
	if (ownsContext_) {
		ret = marsContextDestroy(mars_);
		if (ret != MARS_SUCCESS)
			marsFailed("marsContextDestroy", ret);
	}
	mars_ = nullptr;
	jqEa_ = 0;
	spuCount_ = 0;
	ownsContext_ = false;
}

Result SpuJobs::submit(const SpuJob &job, const SpuFence &fence, u32 group)
{
	if (!mars_)
		return Result::ErrNotInitialized;
	if (!job.valid() || !fence.valid() || group >= MARS_JQ_GROUPS || refuseStack(job.descriptor(), "SPU job"))
		return Result::ErrInvalidArgument;
	const marsJqId jq = queueId(mars_, jqEa_);
	const int ret = marsJqSubmit(&jq, asJob(job.descriptor()), group, fence.ea(), MARS_JQ_SUBMIT_NONE);
	return ret == MARS_SUCCESS ? Result::Ok : marsFailed("marsJqSubmit", ret);
}

Result SpuJobs::submitList(const SpuJob *const *jobs, u32 count, const SpuFence &fence, u32 group)
{
	if (!mars_)
		return Result::ErrNotInitialized;
	if (!jobs || !fence.valid() || group >= MARS_JQ_GROUPS)
		return Result::ErrInvalidArgument;
	constexpr u32 kBatch = 64;
	const marsJob *descriptors[kBatch];
	for (u32 first = 0; first < count; first += kBatch) {
		const u32 n = count - first < kBatch ? count - first : kBatch;
		for (u32 i = 0; i < n; ++i) {
			if (!jobs[first + i] || !jobs[first + i]->valid() || refuseStack(jobs[first + i]->descriptor(), "SPU job"))
				return Result::ErrInvalidArgument;
			descriptors[i] = asJob(jobs[first + i]->descriptor());
		}
		const marsJqId jq = queueId(mars_, jqEa_);
		const int ret = marsJqSubmitList(&jq, descriptors, n, group, fence.ea(), MARS_JQ_SUBMIT_NONE);
		if (ret != MARS_SUCCESS)
			return marsFailed("marsJqSubmitList", ret);
	}
	return Result::Ok;
}

Result SpuJobs::barrier(u16 groupMask)
{
	if (!mars_)
		return Result::ErrNotInitialized;
	const marsJqId jq = queueId(mars_, jqEa_);
	const int ret = marsJqBarrier(&jq, groupMask, MARS_JQ_SUBMIT_NONE);
	return ret == MARS_SUCCESS ? Result::Ok : marsFailed("marsJqBarrier", ret);
}

} // namespace nucleus
