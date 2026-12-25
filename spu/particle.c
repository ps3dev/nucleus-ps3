/* The particle job: a frame's step of a run of particles, and their quads (src/particle_params.h).
 * Four particles at a time, a lane each: 'x of four' is a vector with the x of each. */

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

/* lanes of a (0 to 3) and b (4 to 7) */
#define BYTES(l)				4 * (l), 4 * (l) + 1, 4 * (l) + 2, 4 * (l) + 3
#define LANES(a, b, i, j, k, l)	spu_shuffle(a, b, ((vector unsigned char){ BYTES(i), BYTES(j), BYTES(k), BYTES(l) }))

/* four vectors to their x, y, z and w of four, and back */
#define TRANSPOSE(a, b, c, d, x, y, z, w)												\
	do {																				\
		const __typeof__(a) ab_ = LANES(a, b, 0, 4, 1, 5), cd_ = LANES(c, d, 0, 4, 1, 5);	\
		const __typeof__(a) ab2_ = LANES(a, b, 2, 6, 3, 7), cd2_ = LANES(c, d, 2, 6, 3, 7);	\
																						\
		(x) = LANES(ab_, cd_, 0, 1, 4, 5);												\
		(y) = LANES(ab_, cd_, 2, 3, 6, 7);												\
		(z) = LANES(ab2_, cd2_, 0, 1, 4, 5);											\
		(w) = LANES(ab2_, cd2_, 2, 3, 6, 7);											\
	} while (0)

#define LANE(v, l)				LANES(v, v, l, l, l, l)

/* a . v, x y z of four */
INLINE vf dot4(vf ax, vf ay, vf az, vf x, vf y, vf z)
{
	return spu_madd(az, z, spu_madd(ay, y, spu_mul(ax, x)));
}

/* 1 / a, to a float's precision or nearly */
INLINE vf rcp4(vf a)
{
	const vf e = spu_re(a);
	return spu_madd(spu_nmsub(a, e, spu_splats(1.0f)), e, e);
}

/* 0 to 1 */
INLINE vf clamp4(vf v)
{
	v = spu_sel(v, spu_splats(0.0f), spu_cmpgt(spu_splats(0.0f), v));
	return spu_sel(v, spu_splats(1.0f), spu_cmpgt(v, spu_splats(1.0f)));
}

/* a comparison's result as four bits, 8 for the first lane */
INLINE uint32_t bits4(vu m)
{
	return spu_extract(spu_gather(m), 0);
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

/* a new particle: in the ball around the source, along the direction spread by a point in the unit
 * ball, at a speed and a lifetime between their bounds */
static __attribute__((noinline)) void emit(const NucleusParticleSource *s, uint32_t *seed, vf *state)
{
	const vf origin = { s->position[0], s->position[1], s->position[2], 0.0f };
	const vf dir = { s->direction[0], s->direction[1], s->direction[2], 0.0f };
	vf d = spu_madd(in_ball(seed), spu_splats(s->direction[3]), dir);
	const float speed = s->speed[0] + (s->speed[1] - s->speed[0]) * unit(seed);

	d = spu_mul(d, rsqrt4(spu_splats(dot3(d, d) + 1e-12f)));
	state[0] = spu_madd(in_ball(seed), spu_splats(s->position[3]), origin);	/* age 0 */
	state[1] = spu_insert(s->life[0] + (s->life[1] - s->life[0]) * unit(seed), spu_mul(d, spu_splats(speed)), 3);
}

/* what the step leaves for the scene collision, of four particles */
typedef struct Four {
	vf dist, dist_prev;		/* ahead of the camera, now and before the step */
	vf moved;				/* squared */
	vu tested;				/* those with a pixel */
	vu half;				/* those whose texel is the second of its 16 bytes */
} Four;

/* one that went into the surface with the view-space octahedral normal (ox, oy): back where it was
 * (its age moved on), the velocity reflected */
static __attribute__((noinline)) void hit(const NucleusParticleFrame *f, vf *state, vf prev, float ox, float oy)
{
	const vf view_x = *(const vf *)f->view[0], view_y = *(const vf *)f->view[1], view_z = *(const vf *)f->view[2];
	const vf keep = { f->keep, f->keep, f->keep, 1.0f };	/* life stays */
	float nz = 1.0f - (ox < 0.0f ? -ox : ox) - (oy < 0.0f ? -oy : oy), nx = ox, ny = oy;
	vf n;

	if (nz < 0.0f) {
		nx = (1.0f - (oy < 0.0f ? -oy : oy)) * (ox < 0.0f ? -1.0f : 1.0f);
		ny = (1.0f - (ox < 0.0f ? -ox : ox)) * (oy < 0.0f ? -1.0f : 1.0f);
	}
	/* to world space: the view rotation's rows, transposed */
	n = spu_madd(view_x, spu_splats(nx), spu_madd(view_y, spu_splats(ny), spu_mul(view_z, spu_splats(nz))));
	n = spu_insert(0.0f, n, 3);
	n = spu_mul(n, rsqrt4(spu_splats(dot3(n, n) + 1e-12f)));
	state[0] = spu_insert(spu_extract(state[0], 3), prev, 3);
	state[1] = reflect(state[1], n, spu_splats(f->bounce), keep);
}

/* the step: moves the particles, keeps them off the planes, emits. With the scene: where each one's
 * pixel is, fetched in runs of TEXEL_RUN while the step goes on, unless it cannot be waited for */
INLINE uint32_t step_all(const NucleusParticleFrame *f, const NucleusParticleJob *p, vf *state, vf *prev, Four *fours,
						 vu *texels, vu *list, int scene)
{
	const vf zero = spu_splats(0.0f), one = spu_splats(1.0f);
	const vf dt = spu_splats(f->dt), drag = spu_splats(f->gravity[3]);
	const vf gx = spu_splats(f->gravity[0] * f->dt), gy = spu_splats(f->gravity[1] * f->dt), gz = spu_splats(f->gravity[2] * f->dt);
	const vf bounce = spu_splats(f->bounce), keep = spu_splats(f->keep);
	const uint32_t planes = f->plane_count < NUCLEUS_PARTICLE_PLANES ? f->plane_count : NUCLEUS_PARTICLE_PLANES;
	const uint32_t count = p->count, spawn = p->spawn;
	const vf vx = *(const vf *)f->view[0], vy = *(const vf *)f->view[1], vz = *(const vf *)f->view[2];
	const vf xx = LANE(vx, 0), xy = LANE(vx, 1), xz = LANE(vx, 2), xw = LANE(vx, 3);
	const vf yx = LANE(vy, 0), yy = LANE(vy, 1), yz = LANE(vy, 2), yw = LANE(vy, 3);
	const vf zx = LANE(vz, 0), zy = LANE(vz, 1), zz = LANE(vz, 2), zw = LANE(vz, 3);
	const vf half_w = spu_splats(0.5f * f->width), half_h = spu_splats(0.5f * f->height);
	const vf width = spu_splats((float)f->width), height = spu_splats((float)f->height);
	const vf p00 = spu_splats(f->p00), p11 = spu_splats(f->p11);
	const vu depth = spu_splats((uint32_t)f->depth_ea), pitch = spu_splats(f->depth_pitch), size = spu_splats(16u);
	const NucleusParticleSource *source = f->sources;
	uint32_t number = p->first / NUCLEUS_PARTICLE_CHUNK;	/* the next new one's */
	uint32_t seed = p->seed ? p->seed : 1, spawned = 0, i, j;

	for (i = 0; i < count; i += 4, state += 8) {
		vf x, y, z, age, u, v, w, life, x1, y1, z1, u1, v1, w1;
		vu moves;

		TRANSPOSE(state[0], state[2], state[4], state[6], x, y, z, age);
		TRANSPOSE(state[1], state[3], state[5], state[7], u, v, w, life);
		moves = spu_cmpgt(life, age);
		if (__builtin_expect(spawned < spawn, 0) && bits4(moves) != 15) {
			const uint32_t living = bits4(moves);

			for (j = 0; j < 4 && spawned < spawn; j++)
				if (!(living & (8u >> j))) {
					while (number >= source->end)
						source++;
					emit(source, &seed, &state[2 * j]);
					spawned++;
					number += p->jobs;
				}
			TRANSPOSE(state[0], state[2], state[4], state[6], x, y, z, age);
			TRANSPOSE(state[1], state[3], state[5], state[7], u, v, w, life);
		}

		u1 = spu_mul(spu_add(u, gx), drag);
		v1 = spu_mul(spu_add(v, gy), drag);
		w1 = spu_mul(spu_add(w, gz), drag);
		x1 = spu_madd(u1, dt, x);
		y1 = spu_madd(v1, dt, y);
		z1 = spu_madd(w1, dt, z);
		/* the collision planes: back onto the plane, the velocity into it reflected */
		for (j = 0; j < planes; j++) {
			const vf plane = *(const vf *)f->planes[j], nx = LANE(plane, 0), ny = LANE(plane, 1), nz = LANE(plane, 2);
			const vf d = spu_add(dot4(nx, ny, nz, x1, y1, z1), LANE(plane, 3)), vn = dot4(nx, ny, nz, u1, v1, w1);
			const vu behind = spu_cmpgt(zero, d), into = spu_and(behind, spu_cmpgt(zero, vn));
			const vf back = spu_sel(zero, d, behind);

			x1 = spu_nmsub(nx, back, x1);
			y1 = spu_nmsub(ny, back, y1);
			z1 = spu_nmsub(nz, back, z1);
			u1 = spu_sel(u1, spu_nmsub(spu_mul(nx, vn), bounce, spu_mul(spu_nmsub(nx, vn, u1), keep)), into);
			v1 = spu_sel(v1, spu_nmsub(spu_mul(ny, vn), bounce, spu_mul(spu_nmsub(ny, vn, v1), keep)), into);
			w1 = spu_sel(w1, spu_nmsub(spu_mul(nz, vn), bounce, spu_mul(spu_nmsub(nz, vn, w1), keep)), into);
		}
		x1 = spu_sel(x, x1, moves);
		y1 = spu_sel(y, y1, moves);
		z1 = spu_sel(z, z1, moves);
		age = spu_sel(age, spu_add(age, dt), moves);
		u1 = spu_sel(u, u1, moves);
		v1 = spu_sel(v, v1, moves);
		w1 = spu_sel(w, w1, moves);

		if (scene) {
			/* its pixel: in front of the camera and on screen */
			const vf sx = spu_add(dot4(xx, xy, xz, x1, y1, z1), xw), sy = spu_add(dot4(yx, yy, yz, x1, y1, z1), yw);
			const vf dist = spu_sub(zero, spu_add(dot4(zx, zy, zz, x1, y1, z1), zw)), inv = rcp4(dist);
			const vf px = spu_mul(spu_madd(spu_mul(sx, p00), inv, one), half_w);
			const vf py = spu_mul(spu_nmsub(spu_mul(sy, p11), inv, one), half_h);
			const vf mx = spu_sub(x1, x), my = spu_sub(y1, y), mz = spu_sub(z1, z);
			const vu off = spu_or(spu_or(spu_cmpgt(zero, px), spu_cmpgt(zero, py)),
								  spu_nand(spu_cmpgt(width, px), spu_cmpgt(height, py)));
			const vu tested = spu_andc(spu_and(spu_cmpgt(life, age), spu_cmpgt(dist, spu_splats(0.01f))), off);
			const vu row = spu_mulo((vector unsigned short)spu_convtu(py, 0), (vector unsigned short)pitch);
			const vu texel = spu_add(depth, spu_and(spu_add(row, spu_sl(spu_convtu(px, 0), 3)), tested));
			const vu at = spu_and(texel, spu_splats(~15u));
			Four *four = &fours[i / 4];

			prev[i] = state[0];		/* where it was: with the old age, which is not used */
			prev[i + 1] = state[2];
			prev[i + 2] = state[4];
			prev[i + 3] = state[6];
			four->dist = dist;
			four->dist_prev = spu_sub(zero, spu_add(dot4(zx, zy, zz, x, y, z), zw));
			four->moved = dot4(mx, my, mz, mx, my, mz);
			four->tested = tested;
			four->half = spu_cmpeq(spu_and(texel, spu_splats(8u)), spu_splats(8u));
			list[i / 2] = LANES(size, at, 0, 4, 1, 5);
			list[i / 2 + 1] = LANES(size, at, 2, 6, 3, 7);
			if ((i + 4) % TEXEL_RUN == 0 || i + 4 == count) {
				const uint32_t first = i - i % TEXEL_RUN;

				spu_dsync();		/* the list is written */
				mfc_getl(texels + first, f->depth_ea & 0xffffffff00000000ull, list + first / 2,
						 (i + 4 - first) * sizeof(mfc_list_element_t), TEXEL_TAG, 0, 0);
			}
		}

		TRANSPOSE(x1, y1, z1, age, state[0], state[2], state[4], state[6]);
		TRANSPOSE(u1, v1, w1, life, state[1], state[3], state[5], state[7]);
	}
	return spawned;
}

/* the scene: those behind the surface at their pixel now, but by less than its thickness (or the
 * step), and in front of it before went into it (not behind an object, out of sight). Returns how many */
static uint32_t collide(const NucleusParticleFrame *f, uint32_t count, vf *state, const vf *prev, const Four *four, const vu *texels)
{
	const vf z_far = spu_splats(f->z_far), thick = spu_splats(f->thickness), zero = spu_splats(0.0f);
	const vu low = spu_splats(0xffffu);
	uint32_t hits = 0, i, j;

	for (i = 0; i < count; i += 4, four++, texels += 4) {
		vu a, b, c, d, first, second, in;
		vf depth, depth_in;
		uint32_t some;

		/* the texels: depth, the octahedral normal (halves, big-endian) */
		TRANSPOSE(texels[0], texels[1], texels[2], texels[3], a, b, c, d);
		first = spu_sel(a, c, four->half);
		second = spu_sel(b, d, four->half);
		depth = spu_mul(half_to_float(spu_rlmask(first, -16)), z_far);
		depth_in = spu_sub(four->dist, depth);
		in = spu_and(four->tested, spu_cmpgt(spu_splats(H_NONE), spu_rlmask(first, -16)));	/* else sky */
		in = spu_and(in, spu_cmpgt(depth_in, zero));
		in = spu_andc(in, spu_cmpgt(four->dist_prev, spu_add(depth, spu_splats(0.01f))));
		in = spu_andc(in, spu_and(spu_cmpgt(depth_in, thick), spu_cmpgt(spu_mul(depth_in, depth_in), four->moved)));
		some = bits4(in);
		if (__builtin_expect(some != 0, 0)) {
			const vf ox = half_to_float(spu_and(first, low)), oy = half_to_float(spu_rlmask(second, -16));

			for (j = 0; j < 4; j++)
				if (some & (8u >> j)) {
					hit(f, &state[2 * (i + j)], prev[i + j], spu_extract(ox, j), spu_extract(oy, j));
					hits++;
				}
		}
	}
	return hits;
}

/* the quads: size and colour from birth to death; without area for the dead. Returns the living */
static uint32_t write_quads(const NucleusParticleFrame *f, uint32_t count, const vf *state, vf *quads)
{
	const vf one = spu_splats(1.0f), full = spu_splats(255.0f), half = spu_splats(0.5f);
	const vf right = { f->right[0], f->right[1], f->right[2], 0.0f }, up = { f->up[0], f->up[1], f->up[2], 0.0f };
	const vf c0 = *(const vf *)f->color0, dc = spu_sub(*(const vf *)f->color1, c0);
	const vf r0 = LANE(c0, 0), g0 = LANE(c0, 1), b0 = LANE(c0, 2), a0 = LANE(c0, 3);
	const vf dr = LANE(dc, 0), dg = LANE(dc, 1), db = LANE(dc, 2), da = LANE(dc, 3);
	const vf size0 = spu_splats(f->size[0]), dsize = spu_splats(f->size[1] - f->size[0]);
	const vf k0101 = { 0.0f, 1.0f, 0.0f, 1.0f }, k0011 = { 0.0f, 0.0f, 1.0f, 1.0f };
	vu living = spu_splats(0u);
	uint32_t i;

	for (i = 0; i < count; i += 4, state += 8, quads += 36) {
		const vf pa = LANES(state[0], state[2], 3, 7, 3, 7), pb = LANES(state[4], state[6], 3, 7, 3, 7);
		const vf la = LANES(state[1], state[3], 3, 7, 3, 7), lb = LANES(state[5], state[7], 3, 7, 3, 7);
		const vf age = LANES(pa, pb, 0, 1, 4, 5), life = LANES(la, lb, 0, 1, 4, 5);
		const vu lives = spu_cmpgt(life, age);
		vf t = spu_mul(age, spu_re(life)), size;
		vu r, g, b, a, rgba;

		t = spu_sel(t, one, spu_cmpgt(t, one));
		size = spu_madd(dsize, t, size0);
		r = spu_convtu(spu_madd(clamp4(spu_madd(dr, t, r0)), full, half), 0);
		g = spu_convtu(spu_madd(clamp4(spu_madd(dg, t, g0)), full, half), 0);
		b = spu_convtu(spu_madd(clamp4(spu_madd(db, t, b0)), full, half), 0);
		a = spu_convtu(spu_madd(clamp4(spu_madd(da, t, a0)), full, half), 0);
		rgba = spu_or(spu_or(spu_sl(r, 24), spu_sl(g, 16)), spu_or(spu_sl(b, 8), a));
		living = spu_sub(living, lives);

		/* corners around the quad: 0 (-a -b, uv 0 1), 1 (+a -b, 1 1), 2 (+a +b, 1 0), 3 (-a +b, 0 0); the
		 * four Vertex: position, normal 0 0 1, uv, colour. k: the colour, 1, 0, 0; all 0 for the dead */
#define QUAD(l)																			\
		do {																			\
			const vf pos = state[2 * (l)], s = LANE(size, l), e = spu_mul(right, s), h = spu_mul(up, s);	\
			const vf on = (vf)LANE(lives, l), plus = spu_add(pos, e), minus = spu_sub(pos, e);	\
			const vf q0 = spu_and(spu_sub(minus, h), on), q1 = spu_and(spu_sub(plus, h), on);	\
			const vf q2 = spu_and(spu_add(plus, h), on), q3 = spu_and(spu_add(minus, h), on);	\
			const vf k = spu_and(LANES((vf)rgba, k0101, l, 5, 4, 4), on);				\
			vf *q = quads + 9 * (l);													\
																						\
			q[0] = LANES(q0, k, 0, 1, 2, 6);											\
			q[1] = spu_and(k0101, on);													\
			q[2] = LANES(q1, k, 4, 0, 1, 2);											\
			q[3] = spu_and(k0011, on);													\
			q[4] = LANES(q2, k, 5, 4, 0, 1);											\
			q[5] = LANES(q2, k, 2, 6, 6, 5);											\
			q[6] = LANES(q3, k, 5, 6, 4, 0);											\
			q[7] = LANES(q3, k, 1, 2, 6, 6);											\
			q[8] = LANES(k, k, 1, 2, 2, 0);												\
		} while (0)
		QUAD(0);
		QUAD(1);
		QUAD(2);
		QUAD(3);
#undef QUAD
	}
	return spu_extract(living, 0) + spu_extract(living, 1) + spu_extract(living, 2) + spu_extract(living, 3);
}

#define KEY_DEAD	0xffffffffu		/* no living one's: its slot is below 16384 */

/* the sort keys: 16 bits of view depth, falling with it, over the slot. The top bits of a float from
 * 1/64 to 1024, so 4096 steps for each doubling of the distance; nearer or farther ones tie */
static void write_keys(const NucleusParticleFrame *f, uint32_t count, uint32_t first, const vf *state, vu *keys)
{
	const vf vz = *(const vf *)f->view[2];
	const vf zx = LANE(vz, 0), zy = LANE(vz, 1), zz = LANE(vz, 2), zw = LANE(vz, 3);
	const vf near = spu_splats(1.0f / 64.0f), far = spu_splats(1023.9f), zero = spu_splats(0.0f);
	const vu base = spu_splats(0x3c800000u), dead = spu_splats(KEY_DEAD);
	vu slot = spu_add(spu_splats(first), ((vu){ 0, 1, 2, 3 }));
	uint32_t i;

	for (i = 0; i < count; i += 4, state += 8, keys++, slot = spu_add(slot, spu_splats(4u))) {
		const vf la = LANES(state[1], state[3], 3, 7, 3, 7), lb = LANES(state[5], state[7], 3, 7, 3, 7);
		const vf life = LANES(la, lb, 0, 1, 4, 5);
		vf x, y, z, age, dist;
		vu key;

		TRANSPOSE(state[0], state[2], state[4], state[6], x, y, z, age);
		dist = spu_sub(zero, spu_add(dot4(zx, zy, zz, x, y, z), zw));
		dist = spu_sel(near, dist, spu_cmpgt(dist, near));
		dist = spu_sel(dist, far, spu_cmpgt(dist, far));
		key = spu_rlmask(spu_sub((vu)dist, base), -11);
		key = spu_or(spu_sl(spu_sub(spu_splats(0xffffu), key), 16), slot);
		*keys = spu_sel(dead, key, spu_cmpgt(life, age));
	}
}

/* the frame's particles by their keys: a radix sort, a byte of the depth at a time, and the index
 * buffer from it. In a function of its own: the counts are on the stack */
static __attribute__((noinline)) void sort(const NucleusParticleFrame *f, void *scratch)
{
	const uint32_t capacity = f->capacity, piece = NUCLEUS_PARTICLE_SORT_PIECE / 4;
	uint32_t *by_low = scratch;									/* the living's keys, by the low byte */
	uint16_t *slots = (uint16_t *)(by_low + capacity);			/* their slots, sorted */
	uint32_t *part = (uint32_t *)(slots + ((capacity + 7) & ~7u));	/* what is read or written */
	uint32_t low[256] = { 0 }, high[256] = { 0 };
	uint32_t i, k, n, at_low = 0, at_high = 0, dead = 0;

	for (i = 0; i < capacity; i += n) {
		n = capacity - i < piece ? capacity - i : piece;
		dma(part, f->keys_ea + i * 4, n * 4, 0);
		wait_tag();
		for (k = 0; k < n; k++) {
			const uint32_t key = part[k];

			if (key == KEY_DEAD) {
				dead = i + k;
				continue;
			}
			low[key >> 16 & 255]++;
			high[key >> 24]++;
		}
	}
	for (i = 0; i < 256; i++) {		/* counts to where each byte's keys start */
		const uint32_t l = low[i], h = high[i];

		low[i] = at_low;
		high[i] = at_high;
		at_low += l;
		at_high += h;
	}
	for (i = 0; i < capacity; i += n) {
		n = capacity - i < piece ? capacity - i : piece;
		if (capacity > piece) {		/* else it is still there */
			dma(part, f->keys_ea + i * 4, n * 4, 0);
			wait_tag();
		}
		for (k = 0; k < n; k++)
			if (part[k] != KEY_DEAD)
				by_low[low[part[k] >> 16 & 255]++] = part[k];
	}
	for (k = 0; k < at_low; k++)
		slots[high[by_low[k] >> 24]++] = (uint16_t)by_low[k];
	for (; k < ((capacity + 7) & ~7u); k++)		/* the rest: a dead one's quad, without area */
		slots[k] = (uint16_t)dead;

	/* 4 indices a slot, two slots a quadword */
	for (i = 0; i < capacity; i += n) {
		const vector unsigned short corner = { 0, 1, 2, 3, 0, 1, 2, 3 };
		const vector unsigned short *in = (const vector unsigned short *)(slots + i);
		vector unsigned short *out = (vector unsigned short *)part;

		n = capacity - i < piece / 2 ? capacity - i : piece / 2;
		for (k = 0; k < n; k += 8, in++) {
			const vector unsigned short s = spu_sl(*in, 2);

#define TWICE(h)	2 * (h), 2 * (h) + 1, 2 * (h), 2 * (h) + 1, 2 * (h), 2 * (h) + 1, 2 * (h), 2 * (h) + 1
#define PAIR(h)		spu_or(spu_shuffle(s, s, ((vector unsigned char){ TWICE(h), TWICE((h) + 1) })), corner)
			*out++ = PAIR(0);
			*out++ = PAIR(2);
			*out++ = PAIR(4);
			*out++ = PAIR(6);
#undef PAIR
#undef TWICE
		}
		dma(part, f->index_ea + i * 8, n * 8, 1);
		wait_tag();
	}
	mfc_sync(TAG);
	wait_tag();
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const NucleusParticleJob *p = MARS_JOB_USER_DATA(job);
	const NucleusParticleFrame *f = env->in;
	const uint32_t count = p->count;
	vf *state = env->scratch;				/* 2 a particle */
	vf *quads = state + 2 * count;			/* 9 a particle */
	/* for the scene collision */
	vf *prev = quads + 9 * count;			/* 1 a particle: where it was */
	vu *texels = (vu *)(prev + count);		/* 1 a particle: the 16 bytes holding its pixel's texel */
	vu *list = texels + count;				/* half a one a particle: a DMA list element */
	Four *fours = (Four *)(list + count / 2);	/* 1 for four */
	uint32_t spawned, alive, hits = 0, timeout = 0, wait_ticks = 0;
	const uint32_t start = spu_readch(SPU_RdDec);

	dma(state, p->state_ea, count * 32, 0);
	if (f->depth_ea) {
		uint32_t label;
		const uint32_t w0 = spu_readch(SPU_RdDec);
		/* the GPU has copied the frame's G-buffer: first, so the step below can fetch from it */
		if (!nucleus_wait_label(f->ready_label_ea, f->depth_value, f->max_polls ? f->max_polls : 1000000, &label))
			timeout = 1;
		wait_ticks = w0 - spu_readch(SPU_RdDec);
	}
	wait_tag();

	if (f->depth_ea && !timeout) {
		spawned = step_all(f, p, state, prev, fours, texels, list, 1);
		mfc_write_tag_mask(1 << TEXEL_TAG);
		mfc_read_tag_status_all();
		hits = collide(f, count, state, prev, fours, texels);
	} else {
		spawned = step_all(f, p, state, prev, fours, texels, list, 0);
	}
	alive = write_quads(f, count, state, quads);
	if (f->index_ea) {
		write_keys(f, count, p->first, state, (vu *)prev);	/* the scene collision is done with it */
		dma(prev, f->keys_ea + p->first * 4, count * 4, 1);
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
	if (nucleus_atomic_add(p->counters_ea, 1) + 1 == p->jobs) {
		if (f->index_ea) {
			const uint32_t s0 = spu_readch(SPU_RdDec);

			sort(f, env->scratch);
			nucleus_atomic_add(p->counters_ea + 12, s0 - spu_readch(SPU_RdDec));
		}
		nucleus_write_label(p->done_label_ea, p->value);
	}
	(void)env;
}
