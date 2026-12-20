/* The transform job: out[i] = matrix * in[i] over float4 vectors (nucleus/spu/transform_job.h). */

#include <string.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include <nucleus/spu/transform_job.h>

static inline vec_float4 transform(vec_float4 v, vec_float4 c0, vec_float4 c1, vec_float4 c2, vec_float4 c3)
{
	vec_float4 r = spu_mul(c0, spu_splats(spu_extract(v, 0)));
	r = spu_madd(c1, spu_splats(spu_extract(v, 1)), r);
	r = spu_madd(c2, spu_splats(spu_extract(v, 2)), r);
	return spu_madd(c3, spu_splats(spu_extract(v, 3)), r);
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const NucleusTransformParams *params = MARS_JOB_USER_DATA(job);
	const vec_float4 *in = env->in;
	vec_float4 *out = env->out;
	const uint32_t bytes = job->header.in_size, n = bytes / 16;
	vec_float4 c[4];
	uint32_t i;

	/* the params lie 8-byte aligned in the descriptor */
	memcpy(c, params->matrix, sizeof(c));

	for (i = 0; i + 4 <= n; i += 4) {
		vec_float4 a = in[i], b = in[i + 1], d = in[i + 2], e = in[i + 3];

		out[i] = transform(a, c[0], c[1], c[2], c[3]);
		out[i + 1] = transform(b, c[0], c[1], c[2], c[3]);
		out[i + 2] = transform(d, c[0], c[1], c[2], c[3]);
		out[i + 3] = transform(e, c[0], c[1], c[2], c[3]);
	}
	for (; i < n; i++)
		out[i] = transform(in[i], c[0], c[1], c[2], c[3]);

	/* the module waits for this tag: the output goes out while the next job runs */
	mfc_put(out, params->out_ea, bytes, env->dma_tag, 0, 0);
}
