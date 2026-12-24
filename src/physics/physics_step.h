#ifndef NUCLEUS_PHYSICS_STEP_H
#define NUCLEUS_PHYSICS_STEP_H

/* A whole step in one go, on one processor: the reference for the SPU jobs. */

#include "physics_contacts.h"
#include "physics_pairs.h"
#include "physics_solve.h"

/* the memory a step works in; the arrays' sizes in brackets */
typedef struct PhysWork {
	PhysBounds *bounds;				/* [bodies] */
	PhysPair *pairs;				/* [max_pairs] */
	PhysManifold *manifolds;		/* [max_pairs]: this step's contacts, ordered by a, then b */
	PhysManifold *old;				/* [max_pairs]: the last step's */
	PhysSolverBody *solver_bodies;	/* [bodies] */
	PhysConstraint *constraints;	/* [max_pairs] */
	uint32_t max_pairs;
	uint32_t pair_count;			/* found, max_pairs at most */
	uint32_t manifold_count;		/* touching */
	uint32_t dropped;				/* pairs there was no room for */
} PhysWork;

/* the contact of (a, b) among count contacts ordered by a, then b; 0: none */
static inline const PhysManifold *phys_find_old(const PhysManifold *old, uint32_t count, uint16_t a, uint16_t b)
{
	const uint32_t key = (uint32_t)a << 16 | b;
	uint32_t lo = 0, hi = count;

	while (lo < hi) {
		const uint32_t mid = (lo + hi) / 2, k = (uint32_t)old[mid].a << 16 | old[mid].b;

		if (k == key)
			return &old[mid];
		if (k < key)
			lo = mid + 1;
		else
			hi = mid;
	}
	return 0;
}

/* moves the bodies by step->dt. work keeps the contacts from step to step */
static inline void phys_step(PhysBody *bodies, uint32_t count, const PhysStep *step, PhysWork *work)
{
	const float h = step->dt / PHYS_SUBSTEPS;
	const uint32_t old_count = work->manifold_count;
	PhysManifold *swap = work->old;
	uint32_t i, s, n;

	work->old = work->manifolds;
	work->manifolds = swap;

	for (i = 0; i < count; i++)
		phys_bounds(&bodies[i], &work->bounds[i]);
	n = phys_find_pairs(work->bounds, count, 0, count, work->pairs, work->max_pairs);
	work->pair_count = n < work->max_pairs ? n : work->max_pairs;
	work->dropped = n - work->pair_count;

	for (i = 0, n = 0; i < work->pair_count; i++) {
		const uint16_t a = work->pairs[i].a, b = work->pairs[i].b;

		phys_collide(&bodies[a], &bodies[b], a, b, phys_find_old(work->old, old_count, a, b), &work->manifolds[n]);
		if (work->manifolds[n].count)
			n++;
	}
	work->manifold_count = n;

	for (i = 0; i < count; i++)
		phys_solver_body(&bodies[i], step, &work->solver_bodies[i]);
	for (i = 0; i < n; i++) {
		const PhysManifold *m = &work->manifolds[i];

		phys_constraint(m, &work->solver_bodies[m->a], &work->solver_bodies[m->b], pv_load(bodies[m->a].position),
						pv_load(bodies[m->b].position), step, &work->constraints[i]);
	}
	for (s = 0; s < PHYS_SUBSTEPS; s++) {
		for (i = 0; i < count; i++)
			phys_begin_substep(&work->solver_bodies[i]);
		phys_warm_start(work->constraints, n, work->solver_bodies);
		phys_solve(work->constraints, n, work->solver_bodies, h, 1);
		for (i = 0; i < count; i++)
			phys_end_substep(&work->solver_bodies[i], h);
		phys_solve(work->constraints, n, work->solver_bodies, h, 0);
	}
	phys_bounce(work->constraints, n, work->solver_bodies);
	for (i = 0; i < n; i++)
		phys_store(&work->constraints[i], &work->manifolds[i]);
	for (i = 0; i < count; i++)
		if (bodies[i].flags & PHYS_BODY_ACTIVE)
			phys_store_body(&work->solver_bodies[i], &bodies[i]);
}

#endif
