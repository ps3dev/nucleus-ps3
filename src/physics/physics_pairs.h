#ifndef NUCLEUS_PHYSICS_PAIRS_H
#define NUCLEUS_PHYSICS_PAIRS_H

/*
 * Phase 1: the bodies' bounds, and the pairs that overlap. Every body is compared with every one
 * after it, four at once: for some hundreds that costs less than keeping a structure up to date.
 */

#include "physics_math.h"
#include "physics_sweep.h"
#include "physics_types.h"
#include "physics_vec.h"

/* from a capsule's centre to the middle of its upper round end */
static inline PhysV3 phys_capsule_half(const PhysBody *b)
{
	return pv_scale(pm_from_quat(b->rotation).c[1], b->size[1]);
}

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
	out->movable = body->flags >> PHYS_BODY_FILTER_SHIFT;
	out->movable |= body->inv_mass > 0.0f ? PHYS_BOUNDS_MOVABLE : PHYS_BOUNDS_FIXED;
	if (body->shape == PHYS_PLANE) {
		/* everywhere, but for the side of a plane along an axis that nothing solid is on */
		const PhysV3 n = pv_load(body->size);
		const float d = body->size_w + PHYS_MARGIN;

		pv_store(out->min, pv3(-1e30f, -1e30f, -1e30f));
		pv_store(out->max, pv3(n.x > 0.9999f ? d : 1e30f, n.y > 0.9999f ? d : 1e30f, n.z > 0.9999f ? d : 1e30f));
		return;
	}
	if (body->shape == PHYS_GROUND) {
		const float s = body->size[0];

		pv_store(out->min, pv3(p.x, -1e30f, p.z));
		pv_store(out->max, pv3(p.x + s * (float)((body->points & 0xffff) - 1), body->size[1] + PHYS_MARGIN,
							   p.z + s * (float)((body->points >> 16) - 1)));
		return;
	}
	if (body->shape == PHYS_SPHERE) {
		e = pv3(body->size[0], body->size[0], body->size[0]);
	} else if (body->shape == PHYS_CAPSULE) {
		const PhysV3 y = phys_capsule_half(body);

		e = pv3(pf_abs(y.x) + body->size[0], pf_abs(y.y) + body->size[0], pf_abs(y.z) + body->size[0]);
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

/* those for finding pairs: along a fast body's whole way in a step of dt. Marks it as such */
static inline void phys_bounds_ahead(PhysBody *body, float dt, PhysBounds *out)
{
	uint32_t i;

	phys_mark_fast(body, dt);
	phys_bounds(body, out);
	if (__builtin_expect(body->flags & PHYS_BODY_FAST, 0) && body->shape < PHYS_PLANE)
		for (i = 0; i < 3; i++) {
			const float way = body->velocity[i] * dt;

			out->min[i] += pf_min(way, 0.0f);
			out->max[i] += pf_max(way, 0.0f);
		}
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
		const int32_t kind = a->movable[lane], groups = kind & 0xff, ignores = kind >> 8 & 0xff;
		const PhysF4 min0 = pf4(a->min[0][lane]), min1 = pf4(a->min[1][lane]), min2 = pf4(a->min[2][lane]);
		const PhysF4 max0 = pf4(a->max[0][lane]), max1 = pf4(a->max[1][lane]), max2 = pf4(a->max[2][lane]);
		/* a movable one with a movable or fixed one, a fixed one with a movable one */
		const int32_t over = (PHYS_BOUNDS_MOVABLE - (kind & ~0xffff)) | 0xffff;
		const PhysI4 above = { over, over, over, over };
		uint32_t mine = 15u >> ((i + 1) % 4);	/* the lanes after i */

		if (kind == PHYS_BOUNDS_NONE)
			continue;
		for (; b != end; b++, mine = 15) {
			const PhysI4 apart = pf4_above(min0, b->max[0]) | pf4_above(b->min[0], max0) |
								 pf4_above(min1, b->max[1]) | pf4_above(b->min[1], max1) |
								 pf4_above(min2, b->max[2]) | pf4_above(b->min[2], max2);
			uint32_t bits = phys_bits(phys_above_int(b->movable, above) & ~apart) & mine;

			if (__builtin_expect(bits != 0 && (groups | ignores) != 0, 0)) {
				const PhysI4 is = { groups, groups, groups, groups }, shuns = { ignores, ignores, ignores, ignores };
				const PhysI4 none = { 0, 0, 0, 0 };

				bits &= ~phys_bits(phys_above_int((b->movable & shuns) | (phys_shift_right(b->movable, 8) & is), none));
			}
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
