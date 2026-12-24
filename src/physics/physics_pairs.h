#ifndef NUCLEUS_PHYSICS_PAIRS_H
#define NUCLEUS_PHYSICS_PAIRS_H

/*
 * Phase 1: the bodies' bounds, and the pairs that overlap. Every body is compared with every one
 * after it, four at once: for some hundreds that costs less than keeping a structure up to date.
 */

#ifdef __SPU__
#include <spu_intrinsics.h>
#endif

#include "physics_math.h"
#include "physics_types.h"

static inline void phys_bounds(const PhysBody *body, PhysBounds *out)
{
	const PhysV3 p = pv_load(body->position);
	PhysV3 e;

	if (!(body->flags & PHYS_BODY_ACTIVE)) {
		out->movable = PHYS_BOUNDS_NONE;
		pv_store(out->min, p);
		pv_store(out->max, p);
		return;
	}
	out->movable = body->inv_mass > 0.0f ? PHYS_BOUNDS_MOVABLE : PHYS_BOUNDS_FIXED;
	if (body->shape == PHYS_PLANE) {
		/* everywhere, but for the side of a plane along an axis that nothing solid is on */
		const PhysV3 n = pv_load(body->size);
		const float d = body->size_w + PHYS_MARGIN;

		pv_store(out->min, pv3(-1e30f, -1e30f, -1e30f));
		pv_store(out->max, pv3(n.x > 0.9999f ? d : 1e30f, n.y > 0.9999f ? d : 1e30f, n.z > 0.9999f ? d : 1e30f));
		return;
	}
	if (body->shape == PHYS_SPHERE) {
		e = pv3(body->size[0], body->size[0], body->size[0]);
	} else {
		const PhysM3 r = pm_from_quat(body->rotation);
		const PhysV3 x = pv_scale(r.c[0], body->size[0]), y = pv_scale(r.c[1], body->size[1]),
					 z = pv_scale(r.c[2], body->size[2]);

		e = pv3(pf_abs(x.x) + pf_abs(y.x) + pf_abs(z.x), pf_abs(x.y) + pf_abs(y.y) + pf_abs(z.y),
				pf_abs(x.z) + pf_abs(y.z) + pf_abs(z.z));
	}
	e = pv_add(e, pv3(PHYS_MARGIN, PHYS_MARGIN, PHYS_MARGIN));
	pv_store(out->min, pv_sub(p, e));
	pv_store(out->max, pv_add(p, e));
}

/* how many PhysBounds4 count bodies take */
#define PHYS_BOUNDS4(count)		(((count) + 3) / 4)

/* puts body index's bounds among all of them. In ascending order from 0 on */
static inline void phys_bounds_put(PhysBounds4 *all, uint32_t index, const PhysBounds *b)
{
	PhysBounds4 *to = &all[index / 4];
	const uint32_t lane = index % 4;
	uint32_t i;

	if (lane == 0)		/* the lanes no body gets are free slots */
		to->movable = (PhysI4){ PHYS_BOUNDS_NONE, PHYS_BOUNDS_NONE, PHYS_BOUNDS_NONE, PHYS_BOUNDS_NONE };
	for (i = 0; i < 3; i++) {
		to->min[i][lane] = b->min[i];
		to->max[i][lane] = b->max[i];
	}
	to->movable[lane] = (int32_t)b->movable;
}

/* a comparison's result as four bits: 8 for the first lane */
static inline uint32_t phys_bits(PhysI4 m)
{
#ifdef __SPU__
	return spu_extract(spu_gather((vec_uint4)m), 0);
#else
	union {
		PhysI4 v;
		uint64_t d[2];
		uint32_t w[4];
	} u;

	u.v = m;
	if (!(u.d[0] | u.d[1]))
		return 0;
	return (u.w[0] & 8) | (u.w[1] & 4) | (u.w[2] & 2) | (u.w[3] & 1);
#endif
}

/* all bits of a lane set where a > b. The SPU's compiler makes a detour of the plain comparison */
static inline PhysI4 phys_above(PhysF4 a, PhysF4 b)
{
#ifdef __SPU__
	return (PhysI4)spu_cmpgt((vec_float4)a, (vec_float4)b);
#else
	return a > b;
#endif
}

static inline PhysI4 phys_above_int(PhysI4 a, PhysI4 b)
{
#ifdef __SPU__
	return (PhysI4)spu_cmpgt((vec_int4)a, (vec_int4)b);
#else
	return a > b;
#endif
}

static inline PhysF4 phys_splat(float f)
{
#ifdef __SPU__
	return (PhysF4)spu_splats(f);
#else
	return (PhysF4){ f, f, f, f };
#endif
}

/*
 * The pairs of the bodies first to first + rows - 1, each with every body after it (of count in
 * all), in ascending order: ranges one after the other give the same list as all at once. Writes at
 * most max to out; returns how many there are, which may be more.
 */
static inline uint32_t phys_find_pairs(const PhysBounds4 *bounds, uint32_t count, uint32_t first, uint32_t rows,
									   PhysPair *out, uint32_t max)
{
	const PhysBounds4 *const end = bounds + PHYS_BOUNDS4(count);
	uint32_t i, n = 0;

	for (i = first; i < first + rows && i + 1 < count; i++) {
		const PhysBounds4 *a = &bounds[i / 4], *b = &bounds[(i + 1) / 4];
		const uint32_t lane = i % 4;
		const int32_t kind = a->movable[lane];
		const PhysF4 min0 = phys_splat(a->min[0][lane]), min1 = phys_splat(a->min[1][lane]), min2 = phys_splat(a->min[2][lane]);
		const PhysF4 max0 = phys_splat(a->max[0][lane]), max1 = phys_splat(a->max[1][lane]), max2 = phys_splat(a->max[2][lane]);
		/* a movable one with a movable or fixed one, a fixed one with a movable one */
		const int32_t over = PHYS_BOUNDS_MOVABLE - kind;
		const PhysI4 above = { over, over, over, over };
		uint32_t mine = 15u >> ((i + 1) % 4);	/* the lanes after i */

		if (kind == PHYS_BOUNDS_NONE)
			continue;
		for (; b != end; b++, mine = 15) {
			const PhysI4 apart = phys_above(min0, b->max[0]) | phys_above(b->min[0], max0) |
								 phys_above(min1, b->max[1]) | phys_above(b->min[1], max1) |
								 phys_above(min2, b->max[2]) | phys_above(b->min[2], max2);
			uint32_t bits = phys_bits(phys_above_int(b->movable, above) & ~apart) & mine;

			while (__builtin_expect(bits != 0, 0)) {
				const uint32_t at = (uint32_t)__builtin_clz(bits) - 28;

				bits &= ~(8u >> at);
				if (n < max) {
					out[n].a = (uint16_t)i;
					out[n].b = (uint16_t)((uint32_t)(b - bounds) * 4 + at);
				}
				n++;
			}
		}
	}
	return n;
}

#endif
