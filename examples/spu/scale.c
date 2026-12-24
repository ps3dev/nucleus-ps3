/* The scale job of spu_job.cpp: out[i] = in[i] * factor. */

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include "scale_params.h"

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const ScaleParams *params = MARS_JOB_USER_DATA(job);
	const vec_float4 *in = env->in;	/* already in local storage */
	vec_float4 *out = env->out;
	const vec_float4 factor = spu_splats(params->factor);
	const uint32_t bytes = job->header.in_size, n = bytes / 16;
	uint32_t i;

	for (i = 0; i < n; i++)
		out[i] = spu_mul(in[i], factor);

	/* sent while the next job runs: the job counts as finished once it has landed */
	mfc_put(out, params->out_ea, bytes, env->dma_tag, 0, 0);
}
