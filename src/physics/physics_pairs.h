#ifndef NUCLEUS_PHYSICS_PAIRS_H
#define NUCLEUS_PHYSICS_PAIRS_H

/*
 * Phase 1: the bodies' bounds, and the pairs that overlap. Every body is compared with every one
 * after it: for some hundreds that costs less than keeping a structure up to date.
 */

#include "physics_math.h"
#include "physics_types.h"

static inline void phys_bounds(const PhysBody *body, PhysBounds *out)
{
	const PhysV3 p = pv_load(body->position);
	PhysV3 e;

	out->pad = 0;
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

/*
 * The pairs of the bodies first to first + rows - 1, each with every body after it (of count in
 * all), in ascending order: ranges one after the other give the same list as all at once. Writes at
 * most max to out; returns how many there are, which may be more.
 */
static inline uint32_t phys_find_pairs(const PhysBounds *bounds, uint32_t count, uint32_t first, uint32_t rows,
									   PhysPair *out, uint32_t max)
{
	uint32_t i, j, n = 0;

	for (i = first; i < first + rows && i < count; i++) {
		const PhysBounds *a = &bounds[i];

		if (a->movable == PHYS_BOUNDS_NONE)
			continue;
		for (j = i + 1; j < count; j++) {
			const PhysBounds *b = &bounds[j];

			/* a movable one with a fixed or movable one: 3 or 4 */
			if (a->movable + b->movable < 3)
				continue;
			if (a->min[0] > b->max[0] || b->min[0] > a->max[0] || a->min[1] > b->max[1] || b->min[1] > a->max[1] ||
				a->min[2] > b->max[2] || b->min[2] > a->max[2])
				continue;
			if (n < max) {
				out[n].a = (uint16_t)i;
				out[n].b = (uint16_t)j;
			}
			n++;
		}
	}
	return n;
}

#endif
