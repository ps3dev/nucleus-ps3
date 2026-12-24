/* camera_demo's load job (load_params.h). */

#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include <nucleus_sync.h>

#include "load_params.h"

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const LoadParams *p = MARS_JOB_USER_DATA(job);
	const uint32_t start = spu_readch(SPU_RdDec);

	(void)env;
	while (start - spu_readch(SPU_RdDec) < p->ticks)
		;
	nucleus_atomic_add(p->ticks_ea, start - spu_readch(SPU_RdDec));
}
