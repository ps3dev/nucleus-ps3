/* The particle job: a frame's step of a run of particles, and their quads (src/particle_params.h). */

#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include <particle_params.h>
#include <nucleus_sync.h>

#define TAG			8
#define DMA_MAX		16384

typedef vector float vf;
typedef vector unsigned int vu;

#define INLINE		static inline __attribute__((always_inline))

INLINE vf rsqrt4(vf x)
{
	const vf y = spu_rsqrte(x);
	return spu_mul(y, spu_nmsub(spu_mul(spu_mul(x, spu_splats(0.5f)), y), y, spu_splats(1.5f)));
}

/* xorshift32: the job's random numbers */
INLINE uint32_t next(uint32_t *s)
{
	uint32_t x = *s;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	return *s = x;
}

/* 0 to 1 */
INLINE float unit(uint32_t *s)
{
	return (float)(next(s) >> 8) * (1.0f / 16777216.0f);
}

/* a point in the unit ball (w 0) */
static vf in_ball(uint32_t *s)
{
	for (;;) {
		const vf v = { 2.0f * unit(s) - 1.0f, 2.0f * unit(s) - 1.0f, 2.0f * unit(s) - 1.0f, 0.0f };
		const vf d = spu_mul(v, v);
		if (spu_extract(d, 0) + spu_extract(d, 1) + spu_extract(d, 2) <= 1.0f)
			return v;
	}
}

/* the word's lowest byte of each of 4 words, into one word (bytes in order r, g, b, a) */
static const vector unsigned char pack_bytes = { 3, 7, 11, 15, 3, 7, 11, 15, 3, 7, 11, 15, 3, 7, 11, 15 };

/* moves big DMAs in pieces of at most 16 KB */
static void dma(volatile void *ls, uint64_t ea, uint32_t size, int put)
{
	while (size) {
		const uint32_t n = size < DMA_MAX ? size : DMA_MAX;
		if (put)
			mfc_put(ls, ea, n, TAG, 0, 0);
		else
			mfc_get(ls, ea, n, TAG, 0, 0);
		ls = (volatile char *)ls + n;
		ea += n;
		size -= n;
	}
}

static inline void wait_tag(void)
{
	mfc_write_tag_mask(1 << TAG);
	mfc_read_tag_status_all();
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const NucleusParticleJob *p = MARS_JOB_USER_DATA(job);
	const NucleusParticleFrame *f = env->in;
	const uint32_t count = p->count;
	vf *state = env->scratch;				/* 2 a particle */
	vf *quads = state + 2 * count;			/* 9 a particle */
	const vf zero = spu_splats(0.0f), one = spu_splats(1.0f);
	const vf dt = spu_splats(f->dt);
	const vf step = { f->dt, f->dt, f->dt, 0.0f };				/* position += velocity * dt; age stays */
	const vf age_step = { 0.0f, 0.0f, 0.0f, f->dt };
	const vf gravity = { f->gravity[0] * f->dt, f->gravity[1] * f->dt, f->gravity[2] * f->dt, 0.0f };
	const vf drag = { f->gravity[3], f->gravity[3], f->gravity[3], 1.0f };	/* life stays */
	const vf origin = { f->position[0], f->position[1], f->position[2], 0.0f };
	const vf dir = { f->direction[0], f->direction[1], f->direction[2], 0.0f };
	const vf right = { f->right[0], f->right[1], f->right[2], 0.0f };
	const vf up = { f->up[0], f->up[1], f->up[2], 0.0f };
	const vf c0 = *(const vf *)f->color0, dc = spu_sub(*(const vf *)f->color1, c0);
	const float radius = f->position[3], spread = f->direction[3];
	const float size0 = f->size[0], dsize = f->size[1] - f->size[0];
	uint32_t seed = p->seed ? p->seed : 1, spawned = 0, alive = 0, i;
	const uint32_t start = spu_readch(SPU_RdDec);
	(void)dt;

	dma(state, p->state_ea, count * 32, 0);
	wait_tag();

	for (i = 0; i < count; i++) {
		vf pos = state[2 * i], vel = state[2 * i + 1];
		union {
			float f[36];
			uint32_t u[36];
			vf v[9];
		} q;
		vf a, b, c, color, t;
		float age = spu_extract(pos, 3), life = spu_extract(vel, 3), size;
		uint32_t rgba, k;

		if (age < life) {
			vel = spu_mul(spu_add(vel, gravity), drag);
			pos = spu_add(spu_madd(vel, step, pos), age_step);
			age = spu_extract(pos, 3);
		} else if (spawned < p->spawn) {
			/* a new one: in the ball around the emitter, along the direction spread by a point in
			 * the unit ball, at a speed and a lifetime between their bounds */
			vf d = spu_madd(in_ball(&seed), spu_splats(spread), dir);
			const vf dd = spu_mul(d, d);
			const float speed = f->speed[0] + (f->speed[1] - f->speed[0]) * unit(&seed);
			d = spu_mul(d, rsqrt4(spu_splats(spu_extract(dd, 0) + spu_extract(dd, 1) + spu_extract(dd, 2) + 1e-12f)));
			pos = spu_madd(in_ball(&seed), spu_splats(radius), origin);	/* age 0 */
			vel = spu_insert(f->life[0] + (f->life[1] - f->life[0]) * unit(&seed), spu_mul(d, spu_splats(speed)), 3);
			age = 0.0f;
			life = spu_extract(vel, 3);
			spawned++;
		}
		state[2 * i] = pos;
		state[2 * i + 1] = vel;

		if (!(age < life)) {
			for (k = 0; k < 9; k++)
				quads[9 * i + k] = zero;
			continue;
		}
		alive++;

		/* its quad: size and colour from birth to death */
		t = spu_splats(age * spu_extract(spu_re(spu_splats(life)), 0));
		t = spu_sel(t, one, spu_cmpgt(t, one));
		size = size0 + dsize * spu_extract(t, 0);
		color = spu_madd(dc, t, c0);
		color = spu_sel(color, zero, spu_cmpgt(zero, color));
		color = spu_sel(color, one, spu_cmpgt(color, one));
		rgba = spu_extract((vu)spu_shuffle(spu_convtu(spu_madd(color, spu_splats(255.0f), spu_splats(0.5f)), 0),
										 spu_splats(0u), pack_bytes), 0);
		a = spu_mul(right, spu_splats(size));
		b = spu_mul(up, spu_splats(size));
		for (k = 0; k < 4; k++) {
			/* corners around the quad: 0 (-a -b, uv 0 1), 1 (+a -b, 1 1), 2 (+a +b, 1 0), 3 (-a +b, 0 0) */
			const float sa = (k == 1 || k == 2) ? 1.0f : -1.0f, sb = (k & 2) ? 1.0f : -1.0f;
			c = spu_madd(b, spu_splats(sb), spu_madd(a, spu_splats(sa), pos));
			q.f[9 * k] = spu_extract(c, 0);
			q.f[9 * k + 1] = spu_extract(c, 1);
			q.f[9 * k + 2] = spu_extract(c, 2);
			q.f[9 * k + 3] = 0.0f;
			q.f[9 * k + 4] = 0.0f;
			q.f[9 * k + 5] = 1.0f;
			q.f[9 * k + 6] = (k == 1 || k == 2) ? 1.0f : 0.0f;
			q.f[9 * k + 7] = (k & 2) ? 0.0f : 1.0f;
			q.u[9 * k + 8] = rgba;
		}
		for (k = 0; k < 9; k++)
			quads[9 * i + k] = q.v[k];
	}

	dma(state, p->state_ea, count * 32, 1);
	dma(quads, p->vertex_ea, count * 4 * NUCLEUS_PARTICLE_VERTEX, 1);
	wait_tag();
	mfc_sync(TAG);
	wait_tag();

	/* the frame's counters; the last job lets the GPU draw */
	nucleus_atomic_add(p->counters_ea + 4, alive);
	nucleus_atomic_add(p->counters_ea + 8, spawned);
	nucleus_atomic_add(p->counters_ea + 12, start - spu_readch(SPU_RdDec));
	if (nucleus_atomic_add(p->counters_ea, 1) + 1 == p->jobs)
		nucleus_write_label(p->done_label_ea, p->value);
	(void)env;
}
