#ifndef NUCLEUS_PHYSICS_VEC_H
#define NUCLEUS_PHYSICS_VEC_H

/*
 * Vectors in registers, for the inner loops: x y z and a fourth lane, which holds something else
 * or anything (finite). A number is a vector with the same in all lanes, so nothing goes between
 * registers of different kinds. Plain C on the PC; on the SPU, whose compiler takes much of that
 * apart into lanes, its own instructions.
 */

#include <math.h>

#include "physics_types.h"

#if defined(__SPU__)
#include <spu_intrinsics.h>
#endif

/* what seldom runs or needs no speed: once in a job's program, not at every call */
#define PHYS_APART		__attribute__((noinline, unused))

/* p: aligned to 16 bytes */
typedef float PhysF4Memory __attribute__((vector_size(16), may_alias));

static inline PhysF4 pf4_load(const float *p) { return *(const PhysF4Memory *)p; }
static inline void pf4_store(float *p, PhysF4 v) { *(PhysF4Memory *)p = v; }

#if defined(__SPU__)

static inline PhysF4 pf4(float f) { return (PhysF4)spu_splats(f); }
static inline PhysF4 pf4_madd(PhysF4 a, PhysF4 b, PhysF4 c) { return (PhysF4)spu_madd((vec_float4)a, (vec_float4)b, (vec_float4)c); }
static inline PhysF4 pf4_nmsub(PhysF4 a, PhysF4 b, PhysF4 c) { return (PhysF4)spu_nmsub((vec_float4)a, (vec_float4)b, (vec_float4)c); }
static inline PhysI4 pf4_above(PhysF4 a, PhysF4 b) { return (PhysI4)spu_cmpgt((vec_float4)a, (vec_float4)b); }
static inline PhysF4 pf4_select(PhysF4 no, PhysF4 yes, PhysI4 where) { return (PhysF4)spu_sel((vec_float4)no, (vec_float4)yes, (vec_uint4)where); }
#define PF4_BYTES(l)			4 * (l), 4 * (l) + 1, 4 * (l) + 2, 4 * (l) + 3
/* lanes of a (0 to 3) and b (4 to 7) */
#define pf4_shuffle(a, b, i, j, k, l)													\
	((PhysF4)spu_shuffle((vec_float4)(a), (vec_float4)(b),								\
						 ((vec_uchar16){ PF4_BYTES(i), PF4_BYTES(j), PF4_BYTES(k), PF4_BYTES(l) })))
/* 1 / sqrt(a), a > 0, to a float's precision or nearly */
static inline PhysF4 pf4_rsqrt(PhysF4 a)
{
	const vec_float4 x = (vec_float4)a, e = spu_rsqrte(x);

	return (PhysF4)spu_madd(spu_mul(e, spu_splats(0.5f)), spu_nmsub(spu_mul(x, e), e, spu_splats(1.0f)), e);
}
/* 1 / a, a not 0, likewise */
static inline PhysF4 pf4_rcp(PhysF4 a)
{
	const vec_float4 x = (vec_float4)a, e = spu_re(x);

	return (PhysF4)spu_madd(spu_nmsub(x, e, spu_splats(1.0f)), e, e);
}
/* x y z from lane i on, round and round, and the fourth lane; i: 0 to 2 */
static inline PhysF4 pf4_turn(PhysF4 v, uint32_t i)
{
	static const vec_uchar16 order[3] = { { PF4_BYTES(0), PF4_BYTES(1), PF4_BYTES(2), PF4_BYTES(3) },
										  { PF4_BYTES(1), PF4_BYTES(2), PF4_BYTES(0), PF4_BYTES(3) },
										  { PF4_BYTES(2), PF4_BYTES(0), PF4_BYTES(1), PF4_BYTES(3) } };

	return (PhysF4)spu_shuffle((vec_float4)v, (vec_float4)v, order[i]);
}
/* a comparison's result as four bits: 8 for the first lane */
static inline uint32_t phys_bits(PhysI4 m) { return spu_extract(spu_gather((vec_uint4)m), 0); }

#else

static inline PhysF4 pf4(float f) { return (PhysF4){ f, f, f, f }; }
/* a * b + c, c - a * b */
static inline PhysF4 pf4_madd(PhysF4 a, PhysF4 b, PhysF4 c) { return a * b + c; }
static inline PhysF4 pf4_nmsub(PhysF4 a, PhysF4 b, PhysF4 c) { return c - a * b; }
static inline PhysI4 pf4_above(PhysF4 a, PhysF4 b) { return a > b; }
static inline PhysF4 pf4_select(PhysF4 no, PhysF4 yes, PhysI4 where) { return (PhysF4)(((PhysI4)no & ~where) | ((PhysI4)yes & where)); }
#define pf4_shuffle(a, b, i, j, k, l)	__builtin_shuffle((a), (b), (PhysI4){ i, j, k, l })
static inline PhysF4 pf4_rsqrt(PhysF4 a)
{
#ifdef __ALTIVEC__
	const PhysF4 e = __builtin_altivec_vrsqrtefp(a);

	return e * pf4(0.5f) * (pf4(1.0f) - a * e * e) + e;
#else
	return (PhysF4){ 1.0f / sqrtf(a[0]), 1.0f / sqrtf(a[1]), 1.0f / sqrtf(a[2]), 1.0f / sqrtf(a[3]) };
#endif
}
static inline PhysF4 pf4_rcp(PhysF4 a)
{
#ifdef __ALTIVEC__
	const PhysF4 e = __builtin_altivec_vrefp(a);

	return (pf4(1.0f) - a * e) * e + e;
#else
	return pf4(1.0f) / a;
#endif
}
static inline PhysF4 pf4_turn(PhysF4 v, uint32_t i)
{
	static const PhysI4 order[3] = { { 0, 1, 2, 3 }, { 1, 2, 0, 3 }, { 2, 0, 1, 3 } };

	return __builtin_shuffle(v, order[i]);
}
static inline uint32_t phys_bits(PhysI4 m)
{
	union {
		PhysI4 v;
		uint64_t d[2];
		uint32_t w[4];
	} u;

	u.v = m;
	if (!(u.d[0] | u.d[1]))
		return 0;
	return (u.w[0] & 8) | (u.w[1] & 4) | (u.w[2] & 2) | (u.w[3] & 1);
}

#endif

/* the SPU's compiler makes a detour of the plain comparison */
static inline PhysI4 phys_shift_right(PhysI4 a, int by)
{
	const PhysI4 n = { by, by, by, by };

	return a >> n;
}

static inline PhysI4 phys_above_int(PhysI4 a, PhysI4 b)
{
#ifdef __SPU__
	return (PhysI4)spu_cmpgt((vec_int4)a, (vec_int4)b);
#else
	return a > b;
#endif
}

static inline PhysI4 phys_same(PhysI4 a, PhysI4 b)
{
#ifdef __SPU__
	return (PhysI4)spu_cmpeq((vec_int4)a, (vec_int4)b);
#else
	return a == b;
#endif
}

/* one lane as a number */
#define pf4_lane(v, l)			pf4_shuffle(v, v, l, l, l, l)
/* x y z of v, and w's fourth lane */
#define pf4_with(v, w)			pf4_shuffle(v, w, 0, 1, 2, 7)

static inline PhysF4 pf4_max(PhysF4 a, PhysF4 b) { return pf4_select(b, a, pf4_above(a, b)); }
static inline PhysF4 pf4_min(PhysF4 a, PhysF4 b) { return pf4_select(a, b, pf4_above(a, b)); }

static inline PhysF4 pf4_abs(PhysF4 v)
{
	const PhysI4 mask = { 0x7fffffff, 0x7fffffff, 0x7fffffff, 0x7fffffff };

	return (PhysF4)((PhysI4)v & mask);
}

/* the greatest of x y z, in all lanes */
static inline PhysF4 pf4_most3(PhysF4 v)
{
	return pf4_max(pf4_max(pf4_lane(v, 0), pf4_lane(v, 1)), pf4_lane(v, 2));
}

/* the greatest of the four, in all lanes */
static inline PhysF4 pf4_most(PhysF4 v)
{
	const PhysF4 m = pf4_max(v, pf4_shuffle(v, v, 2, 3, 0, 1));

	return pf4_max(m, pf4_shuffle(m, m, 1, 0, 3, 2));
}

/* the first lane of x y z that holds most, their greatest */
static inline uint32_t pf4_where3(PhysF4 v, PhysF4 most)
{
	return (uint32_t)__builtin_clz((~phys_bits(pf4_above(most, v)) & 14) | 1) - 28;
}

/* the fourth lane: 0 */
static inline PhysF4 pf4_xyz(PhysF4 v)
{
	const PhysI4 mask = { -1, -1, -1, 0 };

	return (PhysF4)((PhysI4)v & mask);
}

static inline PhysF4 pf4_cross(PhysF4 a, PhysF4 b)
{
	const PhysF4 r = pf4_nmsub(pf4_shuffle(a, a, 1, 2, 0, 3), b, a * pf4_shuffle(b, b, 1, 2, 0, 3));

	return pf4_shuffle(r, r, 1, 2, 0, 3);
}

/* x + y + z of a, b, c and d, a lane each */
static inline PhysF4 pf4_sums4(PhysF4 a, PhysF4 b, PhysF4 c, PhysF4 d)
{
	const PhysF4 ab = pf4_shuffle(a, b, 0, 4, 1, 5), cd = pf4_shuffle(c, d, 0, 4, 1, 5);

	return pf4_shuffle(ab, cd, 0, 1, 4, 5) + pf4_shuffle(ab, cd, 2, 3, 6, 7) +
		   pf4_shuffle(pf4_shuffle(a, b, 2, 6, 2, 6), pf4_shuffle(c, d, 2, 6, 2, 6), 0, 1, 4, 5);
}

/* x + y + z of a in the first lane, of b in the second; the others: 0 */
static inline PhysF4 pf4_sums(PhysF4 a, PhysF4 b)
{
	const PhysF4 none = { 0.0f, 0.0f, 0.0f, 0.0f };
	const PhysF4 xy = pf4_shuffle(a, b, 0, 4, 1, 5), z = pf4_shuffle(a, b, 2, 6, 2, 6);
	const PhysF4 s = xy + pf4_shuffle(xy, xy, 2, 3, 0, 1) + z;

	return pf4_shuffle(s, none, 0, 1, 4, 5);
}

/* x + y + z of a * b, in all lanes */
static inline PhysF4 pf4_dot(PhysF4 a, PhysF4 b)
{
	const PhysF4 p = a * b;

	return pf4_lane(p, 0) + pf4_lane(p, 1) + pf4_lane(p, 2);
}

/* the columns' x, their y and their z; the fourth lanes: anything */
static inline void pf4_transpose3(const PhysF4 *m, PhysF4 *t)
{
	const PhysF4 low = pf4_shuffle(m[0], m[1], 0, 4, 1, 5), high = pf4_shuffle(m[0], m[1], 2, 6, 2, 6);

	t[0] = pf4_shuffle(low, m[2], 0, 1, 4, 7);
	t[1] = pf4_shuffle(low, m[2], 2, 3, 5, 7);
	t[2] = pf4_shuffle(high, m[2], 0, 1, 6, 7);
}

/* four vectors' first lanes, their second, third and fourth */
static inline void pf4_transpose4(PhysF4 a, PhysF4 b, PhysF4 c, PhysF4 d, PhysF4 *t)
{
	const PhysF4 ab = pf4_shuffle(a, b, 0, 4, 1, 5), cd = pf4_shuffle(c, d, 0, 4, 1, 5);
	const PhysF4 ab2 = pf4_shuffle(a, b, 2, 6, 3, 7), cd2 = pf4_shuffle(c, d, 2, 6, 3, 7);

	t[0] = pf4_shuffle(ab, cd, 0, 1, 4, 5);
	t[1] = pf4_shuffle(ab, cd, 2, 3, 6, 7);
	t[2] = pf4_shuffle(ab2, cd2, 0, 1, 4, 5);
	t[3] = pf4_shuffle(ab2, cd2, 2, 3, 6, 7);
}

/* the rotation matrix's columns of a unit quaternion (x y z w); their fourth lanes: anything */
static inline void pf4_rotation(PhysF4 q, PhysF4 *m)
{
	const PhysF4 q2 = q + q, yzx = pf4_shuffle(q, q, 1, 2, 0, 3), zxy = pf4_shuffle(q, q, 2, 0, 1, 3);
	const PhysF4 yzx2 = pf4_shuffle(q2, q2, 1, 2, 0, 3), zxy2 = pf4_shuffle(q2, q2, 2, 0, 1, 3);
	const PhysF4 on = pf4_nmsub(zxy, zxy2, pf4_nmsub(yzx, yzx2, pf4(1.0f)));	/* the diagonal */
	const PhysF4 p = q * yzx2, w = pf4_lane(q, 3);								/* xy yz zx, twice */
	const PhysF4 plus = pf4_madd(w, zxy2, p), minus = pf4_nmsub(w, zxy2, p);

	m[0] = pf4_shuffle(pf4_shuffle(on, plus, 0, 4, 0, 4), minus, 0, 1, 6, 7);
	m[1] = pf4_shuffle(pf4_shuffle(minus, on, 0, 5, 0, 5), plus, 0, 1, 5, 7);
	m[2] = pf4_shuffle(pf4_shuffle(plus, minus, 2, 5, 2, 5), on, 0, 1, 6, 7);
}

/* two unit vectors square to the unit vector n (fourth lane 0) and to each other, theirs 0 too:
 * always the same for the same n */
static inline void pf4_basis(PhysF4 n, PhysF4 *t1, PhysF4 *t2)
{
	const PhysF4 x = { 1.0f, 0.0f, 0.0f, 0.0f }, y = { 0.0f, 1.0f, 0.0f, 0.0f }, z = { 0.0f, 0.0f, 1.0f, 0.0f };
	const PhysF4 nz = pf4_lane(n, 2), s = pf4_select(pf4(1.0f), pf4(-1.0f), pf4_above(pf4(0.0f), nz));
	const PhysF4 a = pf4(0.0f) - pf4_rcp(s + nz), m = pf4_madd(s, z, n);

	*t1 = pf4_madd(m, s * a * pf4_lane(n, 0), x);
	*t2 = pf4_madd(m, a * pf4_lane(n, 1), s * y);
}

/* a symmetric or other matrix of three columns times v */
static inline PhysF4 pf4_mul(const PhysF4 *m, PhysF4 v)
{
	return pf4_madd(m[2], pf4_lane(v, 2), pf4_madd(m[1], pf4_lane(v, 1), m[0] * pf4_lane(v, 0)));
}

#endif
