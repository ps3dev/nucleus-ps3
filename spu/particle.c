/* The particle job: a frame's step of a run of particles, and their quads (src/particle_params.h). */

#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include <particle_params.h>
#include <nucleus_sync.h>

#define TAG			8
#define TEXEL_TAG	9		/* the texels under the particles (scene collision) */
#define TEXEL_RUN	32		/* particles a DMA list: up to 16 lists in flight fetch in parallel */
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

/* halves to floats (low 16 bits of each word), without infinities or NaNs */
INLINE vf half_to_float(vu h)
{
	return (vf)spu_or(spu_sl(spu_and(h, spu_splats(0x8000u)), 16),
					  spu_add(spu_sl(spu_and(h, spu_splats(0x7fffu)), 13), spu_splats(0x38000000u)));
}

#define H_NONE		0x3c00u		/* depth / z_far of 1 (half bits) and more: no surface */

INLINE float dot3(vf a, vf b)
{
	const vf m = spu_mul(a, b);
	return spu_extract(m, 0) + spu_extract(m, 1) + spu_extract(m, 2);
}

/* reflects vel about the unit normal n (w 0) when it goes into the surface */
INLINE vf reflect(vf vel, vf n, vf bounce, vf keep)
{
	const float vn = dot3(n, vel);
	if (vn < 0.0f) {
		const vf vnv = spu_mul(n, spu_splats(vn));
		vel = spu_nmsub(vnv, bounce, spu_mul(spu_sub(vel, vnv), keep));
	}
	return vel;
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const NucleusParticleJob *p = MARS_JOB_USER_DATA(job);
	const NucleusParticleFrame *f = env->in;
	const uint32_t count = p->count;
	vf *state = env->scratch;				/* 2 a particle */
	vf *quads = state + 2 * count;			/* 9 a particle */
	vf *prev = quads + 9 * count;			/* 1 a particle: where it was (scene collision) */
	vu *texels = (vu *)(prev + count);		/* 1 a particle: the 16 bytes holding its pixel's texel */
	mfc_list_element_t *list = (mfc_list_element_t *)(texels + count);	/* 1 a particle */
	const vf zero = spu_splats(0.0f), one = spu_splats(1.0f);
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
	const uint32_t planes = f->plane_count < NUCLEUS_PARTICLE_PLANES ? f->plane_count : NUCLEUS_PARTICLE_PLANES;
	const vf bounce = spu_splats(f->bounce);
	const vf keep = { f->keep, f->keep, f->keep, 1.0f };	/* life stays */
	const int scene = f->depth_ea != 0;
	const vf view_x = *(const vf *)f->view[0], view_y = *(const vf *)f->view[1], view_z = *(const vf *)f->view[2];
	const float half_w = 0.5f * f->width, half_h = 0.5f * f->height;
	vf plane_n[NUCLEUS_PARTICLE_PLANES], plane_w[NUCLEUS_PARTICLE_PLANES];
	uint32_t seed = p->seed ? p->seed : 1, spawned = 0, alive = 0, hits = 0, timeout = 0, wait_ticks = 0, i, j;
	const uint32_t start = spu_readch(SPU_RdDec);

	for (j = 0; j < planes; j++) {
		plane_n[j] = spu_insert(0.0f, *(const vf *)f->planes[j], 3);
		plane_w[j] = spu_splats(f->planes[j][3]);
	}

	static uint8_t marks[NUCLEUS_PARTICLE_CHUNK];	/* bit 0: test it, bit 3: the texel's half */

	dma(state, p->state_ea, count * 32, 0);
	if (scene) {
		uint32_t label;
		const uint32_t w0 = spu_readch(SPU_RdDec);
		/* the GPU has copied the frame's G-buffer: first, so the step below can fetch from it */
		if (!nucleus_wait_label(f->ready_label_ea, f->depth_value, f->max_polls ? f->max_polls : 1000000, &label))
			timeout = 1;
		wait_ticks = w0 - spu_readch(SPU_RdDec);
	}
	wait_tag();

	/* the step: move, collide with the planes, emit; for the scene, where each one's pixel is,
	 * fetched in runs of TEXEL_RUN while the step goes on */
	for (i = 0; i < count; i++) {
		vf pos = state[2 * i], vel = state[2 * i + 1];
		float age = spu_extract(pos, 3), life = spu_extract(vel, 3);
		uint32_t texel_ea = (uint32_t)f->depth_ea, tagged = 0;

		prev[i] = pos;
		if (age < life) {
			vel = spu_mul(spu_add(vel, gravity), drag);
			pos = spu_add(spu_madd(vel, step, pos), age_step);
			age = spu_extract(pos, 3);
			/* the collision planes: back onto the plane, the velocity into it reflected */
			for (j = 0; j < planes; j++) {
				const float d = dot3(plane_n[j], pos) + spu_extract(plane_w[j], 0);
				if (d < 0.0f) {
					pos = spu_nmsub(plane_n[j], spu_splats(d), pos);
					vel = reflect(vel, plane_n[j], bounce, keep);
				}
			}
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
			prev[i] = pos;
			spawned++;
		}
		state[2 * i] = pos;
		state[2 * i + 1] = vel;

		if (scene && age < life) {
			/* its pixel: in front of the camera and on screen */
			const vf wpos = spu_insert(1.0f, pos, 3);
			const float vx = dot3(view_x, wpos) + spu_extract(view_x, 3);
			const float vy = dot3(view_y, wpos) + spu_extract(view_y, 3);
			const float dist = -(dot3(view_z, wpos) + spu_extract(view_z, 3));
			if (dist > 0.01f) {
				const float inv = 1.0f / dist;
				const float sx = (vx * f->p00 * inv + 1.0f) * half_w, sy = (1.0f - vy * f->p11 * inv) * half_h;
				if (sx >= 0.0f && sy >= 0.0f && sx < (float)f->width && sy < (float)f->height) {
					texel_ea = (uint32_t)f->depth_ea + (uint32_t)sy * f->depth_pitch + (uint32_t)sx * 8u;
					tagged = 1;
				}
			}
		}
		marks[i] = (uint8_t)((texel_ea & 8u) | tagged);
		list[i].notify = 0;
		list[i].reserved = 0;
		list[i].size = 16;
		list[i].eal = texel_ea & ~15u;
		if (scene && !timeout && ((i + 1) % TEXEL_RUN == 0 || i + 1 == count)) {
			const uint32_t first = i + 1 - ((i % TEXEL_RUN) + 1);
			mfc_getl(texels + first, f->depth_ea & 0xffffffff00000000ull, list + first,
					 (i + 1 - first) * sizeof(mfc_list_element_t), TEXEL_TAG, 0, 0);
		}
	}

	if (scene && !timeout) {
		mfc_write_tag_mask(1 << TEXEL_TAG);
		mfc_read_tag_status_all();

		for (i = 0; i < count; i++) {
			vf pos, vel, n, wpos, wprev;
			vu t;
			float depth, dist, dist_prev, nx, ny, nz, ox, oy;
			if (!(marks[i] & 1u))
				continue;
			/* the texel: depth, the octahedral normal (halves, big-endian) */
			t = (marks[i] & 8u) ? spu_rlqwbyte(texels[i], 8) : texels[i];
			if ((spu_extract(t, 0) >> 16) >= H_NONE)
				continue;	/* no surface: sky */
			{
				const vu h = { spu_extract(t, 0) >> 16, spu_extract(t, 0) & 0xffffu, spu_extract(t, 1) >> 16, 0 };
				const vf hf = half_to_float(h);
				depth = spu_extract(hf, 0) * f->z_far;
				ox = spu_extract(hf, 1);
				oy = spu_extract(hf, 2);
			}
			pos = state[2 * i];
			wpos = spu_insert(1.0f, pos, 3);
			wprev = spu_insert(1.0f, prev[i], 3);
			dist = -(dot3(view_z, wpos) + spu_extract(view_z, 3));
			dist_prev = -(dot3(view_z, wprev) + spu_extract(view_z, 3));
			/* behind the surface now, but by less than its thickness (or the step), and in front
			 * of it before: it went into the surface (not behind an object, out of sight) */
			{
				const vf mv = spu_sub(pos, prev[i]);
				const float moved = spu_extract(mv, 0) * spu_extract(mv, 0) + spu_extract(mv, 1) * spu_extract(mv, 1) +
									spu_extract(mv, 2) * spu_extract(mv, 2);
				const float depth_in = dist - depth;
				const float thick = f->thickness;
				if (depth_in <= 0.0f || dist_prev > depth + 0.01f)
					continue;
				if (depth_in > thick && depth_in * depth_in > moved)
					continue;
			}
			/* the view-space normal to world space: the view rotation's rows, transposed */
			nz = 1.0f - (ox < 0.0f ? -ox : ox) - (oy < 0.0f ? -oy : oy);
			nx = ox;
			ny = oy;
			if (nz < 0.0f) {
				nx = (1.0f - (oy < 0.0f ? -oy : oy)) * (ox < 0.0f ? -1.0f : 1.0f);
				ny = (1.0f - (ox < 0.0f ? -ox : ox)) * (oy < 0.0f ? -1.0f : 1.0f);
			}
			n = spu_madd(view_x, spu_splats(nx), spu_madd(view_y, spu_splats(ny), spu_mul(view_z, spu_splats(nz))));
			n = spu_insert(0.0f, n, 3);
			n = spu_mul(n, rsqrt4(spu_splats(dot3(n, n) + 1e-12f)));
			/* back where it was (its age moved on), the velocity reflected */
			vel = reflect(state[2 * i + 1], n, bounce, keep);
			state[2 * i] = spu_insert(spu_extract(pos, 3), prev[i], 3);
			state[2 * i + 1] = vel;
			hits++;
		}
	}

	/* the quads: size and colour from birth to death */
	for (i = 0; i < count; i++) {
		const vf pos = state[2 * i], vel = state[2 * i + 1];
		const float age = spu_extract(pos, 3), life = spu_extract(vel, 3);
		union {
			float f[36];
			uint32_t u[36];
			vf v[9];
		} q;
		vf a, b, c, color, t;
		float size;
		uint32_t rgba, k;

		if (!(age < life)) {
			for (k = 0; k < 9; k++)
				quads[9 * i + k] = zero;
			continue;
		}
		alive++;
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
	nucleus_atomic_add(p->counters_ea + 12, start - spu_readch(SPU_RdDec) - wait_ticks);
	if (hits)
		nucleus_atomic_add(p->counters_ea + 16, hits);
	if (timeout)
		nucleus_atomic_add(p->counters_ea + 20, 1);
	if (nucleus_atomic_add(p->counters_ea, 1) + 1 == p->jobs)
		nucleus_write_label(p->done_label_ea, p->value);
	(void)env;
}
