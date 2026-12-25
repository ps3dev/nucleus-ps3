#ifndef NUCLEUS_PHYSICS_CHANGES_H
#define NUCLEUS_PHYSICS_CHANGES_H

/* What a game changes between two steps, made in its order before the next one: by the PPU, or by
 * the changes job (spu/physics_changes.c). */

#include <string.h>

#include "physics_math.h"
#include "physics_types.h"

/* the inverse inertia of a capsule along y: a cylinder and two half balls of the same stuff */
static inline void phys_capsule_inertia(float *inv, float r, float half, float mass)
{
	const float cylinder = mass * half / (half + (2.0f / 3.0f) * r), ends = mass - cylinder;

	inv[1] = 1.0f / (0.5f * cylinder * r * r + 0.4f * ends * r * r);
	inv[0] = inv[2] = 1.0f / (cylinder * (0.25f * r * r + half * half / 3.0f) +
							  ends * (0.4f * r * r + half * half + 0.75f * r * half));
}

#define PHYS_ADD			0	/* the body is in a list of its own, by index */
#define PHYS_REMOVE			1
#define PHYS_PLACE			2	/* v: position, v + 4: rotation */
#define PHYS_VELOCITY		3
#define PHYS_ANGULAR		4
#define PHYS_IMPULSE		5
#define PHYS_IMPULSE_AT		6	/* v + 4: the point */
#define PHYS_FILTER			7	/* filter */

typedef struct PhysChange {
	uint32_t change;		/* PHYS_ADD, ... */
	uint32_t index;			/* the body's */
	float v[8];
	uint32_t filter;		/* PHYS_BODY_FILTER */
	uint32_t pad;
} __attribute__((aligned(16))) PhysChange;

PHYS_STATIC_ASSERT(sizeof(PhysChange) == 48, "PhysChange is DMAed: keep its size");

/* any change but PHYS_ADD */
static inline void phys_change(PhysBody *b, const PhysChange *c)
{
	const PhysV3 v = pv_load(c->v);

	b->still = 0.0f;
	switch (c->change) {
	case PHYS_REMOVE:
		memset(b, 0, sizeof(*b));
		break;
	case PHYS_PLACE:
		b->flags |= PHYS_BODY_PLACED;
		if (b->shape == PHYS_PLANE) {
			b->size_w = pv_dot(pv_load(b->size), v);
		} else {
			pv_store(b->position, v);
			memcpy(b->rotation, c->v + 4, sizeof(b->rotation));
		}
		break;
	case PHYS_FILTER:
		/* as if it was placed: what it held wakes and falls */
		b->flags = (b->flags & ((1u << PHYS_BODY_FILTER_SHIFT) - 1)) | c->filter | PHYS_BODY_PLACED;
		break;
	case PHYS_VELOCITY:
		if (b->shape < PHYS_PLANE)
			pv_store(b->velocity, v);
		break;
	case PHYS_ANGULAR:
		if (b->shape < PHYS_PLANE)
			pv_store(b->angular, v);
		break;
	case PHYS_IMPULSE:
		pv_store(b->velocity, pv_madd(pv_load(b->velocity), v, b->inv_mass));
		break;
	case PHYS_IMPULSE_AT: {
		const PhysV3 arm = pv_sub(pv_load(c->v + 4), pv_load(b->position));
		const PhysM3 r = pm_from_quat(b->rotation), inertia = pm_rotate_diag(&r, b->inv_inertia);

		pv_store(b->velocity, pv_madd(pv_load(b->velocity), v, b->inv_mass));
		pv_store(b->angular, pv_add(pv_load(b->angular), pm_mul(&inertia, pv_cross(arm, v))));
		break;
	}
	}
}

#endif
