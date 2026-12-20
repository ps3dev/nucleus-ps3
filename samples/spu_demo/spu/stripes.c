/* spu_demo's stripes job (stripes_params.h). */

#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include <nucleus/spu/sync.h>

#include "stripes_params.h"

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const StripesParams *p = MARS_JOB_USER_DATA(job);
	vec_uint4 *out = env->out;
	const vec_uint4 lane = { 0, 1, 2, 3 };
	const uint32_t shift = p->value * 6;
	static uint32_t report[4] __attribute__((aligned(16)));
	uint32_t row, x;

	if (p->report_ea) {
		/* that it started first, then what it reads */
		report[0] = 1;
		nucleus_put_wait(report, p->report_ea, sizeof(report));
		report[1] = nucleus_read_word(p->gpu_signal_ea);
		report[2] = nucleus_read_word(p->gpu_label_ea);
		nucleus_put_wait(report, p->report_ea, sizeof(report));
	}

	for (row = 0; row < p->rows; row++) {
		const uint32_t y = p->first_row + row;
		for (x = 0; x < p->width; x += 4) {
			/* 4 pixels: x .. x + 3 */
			vec_uint4 px = spu_add(spu_splats(x), lane);
			vec_uint4 d = spu_add(px, spu_splats(y + shift));
			vec_uint4 stripe = spu_and(spu_rlmask(d, -5), spu_splats(1u));	/* 32-pixel stripes */
			vec_uint4 red = spu_sl(spu_and(spu_add(px, spu_splats(shift)), spu_splats(255u)), 16);
			vec_uint4 green = spu_sl(spu_and(spu_splats(y), spu_splats(255u)), 8);
			vec_uint4 blue = spu_sel(spu_splats(40u), spu_splats(255u), spu_cmpeq(stripe, spu_splats(1u)));
			*out++ = spu_or(spu_or(spu_splats(0xff000000u), red), spu_or(green, blue));
		}
	}

	/* the band has landed before it counts; the last band tells the GPU */
	nucleus_put_wait(env->out, p->out_ea, p->width * p->rows * 4);
	if (nucleus_atomic_add(p->counter_ea, 1) + 1 == p->jobs)
		nucleus_write_label(p->spu_label_ea, p->value);
}
