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

#endif

/* one lane as a number */
#define pf4_lane(v, l)			pf4_shuffle(v, v, l, l, l, l)
/* x y z of v, and w's fourth lane */
#define pf4_with(v, w)			pf4_shuffle(v, w, 0, 1, 2, 7)

static inline PhysF4 pf4_max(PhysF4 a, PhysF4 b) { return pf4_select(b, a, pf4_above(a, b)); }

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

/* x + y + z of a in the first lane, of b in the second; the others: 0 */
static inline PhysF4 pf4_sums(PhysF4 a, PhysF4 b)
{
	const PhysF4 none = { 0.0f, 0.0f, 0.0f, 0.0f };
	const PhysF4 xy = pf4_shuffle(a, b, 0, 4, 1, 5), z = pf4_shuffle(a, b, 2, 6, 2, 6);
	const PhysF4 s = xy + pf4_shuffle(xy, xy, 2, 3, 0, 1) + z;

	return pf4_shuffle(s, none, 0, 1, 4, 5);
}

/* a symmetric or other matrix of three columns times v */
static inline PhysF4 pf4_mul(const PhysF4 *m, PhysF4 v)
{
	return pf4_madd(m[2], pf4_lane(v, 2), pf4_madd(m[1], pf4_lane(v, 1), m[0] * pf4_lane(v, 0)));
}

#endif
