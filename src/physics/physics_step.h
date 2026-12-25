#ifndef NUCLEUS_PHYSICS_STEP_H
#define NUCLEUS_PHYSICS_STEP_H

/* A whole step in one go, on one processor: the reference for the SPU jobs (physics_jobs.h). */

#include "physics_contacts.h"
#include "physics_four.h"
#include "physics_pairs.h"
#include "physics_sleep.h"
#include "physics_solve.h"
#include "physics_sweep.h"

/* the memory a step works in; the arrays' sizes in brackets */
typedef struct PhysWork {
	PhysBounds4 *bounds;			/* [PHYS_BOUNDS4(bodies)] */
	PhysPair *pairs;				/* [max_pairs] */
	PhysManifold *manifolds;		/* [max_pairs]: this step's contacts, ordered by a, then b */
	PhysManifold *old;				/* [max_pairs]: the last step's */
	PhysSolverBody *solver_bodies;	/* [bodies] */
	PhysConstraint *constraints;	/* [max_pairs, a multiple of 4]; then the PhysBatches */
	PhysBatch *open;				/* [PHYS_WINDOW + 1] */
	uint16_t *in;					/* [bodies]: with it, to group the constraints */
	PhysGroups groups;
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

/* the last step's contact, unless it was another body's in the same slot, or never came to be */
static inline const PhysManifold *phys_carry(const PhysBody *a, const PhysBody *b, const PhysManifold *old)
{
	return (a->flags | b->flags) & PHYS_BODY_FRESH || (old && phys_unmet(old)) ? 0 : old;
}

/* whether the two met at speed or faster in this step, which was solved; fills hit */
static inline int phys_hit(const PhysManifold *m, float speed, PhysHit *hit)
{
	if (m->hit <= 0.0f || m->hit < speed || phys_unmet(m))
		return 0;
	hit->a = m->a;
	hit->b = m->b;
	hit->speed = m->hit;
	pv_store(hit->position, pv_load(m->points[0].position));
	pv_store(hit->normal, pv_load(m->normal));
	return 1;
}

/* moves the bodies by step->dt. work keeps the contacts from step to step */
static inline void phys_step(PhysBody *bodies, uint32_t count, const PhysStep *step, PhysWork *work)
{
	const float h = step->dt / PHYS_SUBSTEPS;
	const PhysF4 gravity = phys_gravity(step);
	const PhysSoft soft = phys_soft(step);
	const uint32_t old_count = work->manifold_count;
	PhysManifold *swap = work->old;
	PhysBatch *batches = (PhysBatch *)work->constraints;
	PhysWindow window;
	uint32_t i, k, s, n, awake, solve = 0;	/* contacts to solve, and batches */

	work->old = work->manifolds;
	work->manifolds = swap;

	for (i = 0; i < count; i++) {
		PhysBounds b;

		phys_bounds_ahead(&bodies[i], step->dt, &b);
		phys_bounds_put(work->bounds, i, &b);
	}
	n = phys_find_pairs(work->bounds, count, 0, count, work->pairs, work->max_pairs);
	work->pair_count = n < work->max_pairs ? n : work->max_pairs;
	work->dropped = n - work->pair_count;

	if (step->still_speed > 0.0f) {
		for (i = 0; i < count; i++)
			phys_group_body(&bodies[i], i, step, &work->groups);
		phys_group_pairs(&work->groups, work->pairs, work->pair_count);
		if (step->touched)
			phys_group_touched(&work->groups, count, work->old, old_count);
		phys_group_close(&work->groups, count);
		for (i = 0; i < count; i++)
			phys_group_apply(&work->groups, i, &bodies[i]);
	}

	for (i = 0; i < count; i++)
		phys_solver_body(&bodies[i], step, &work->solver_bodies[i]);
	for (i = 0, n = 0, awake = 0; i < work->pair_count; i++) {
		const uint16_t a = work->pairs[i].a, b = work->pairs[i].b;
		const PhysManifold *old = phys_carry(&bodies[a], &bodies[b], phys_find_old(work->old, old_count, a, b));
		const int field = phys_ground_which(&bodies[a], &bodies[b]);
		PhysManifold *m = &work->manifolds[n];
		PhysGround ground;

		if (phys_pair_asleep(&bodies[a], &bodies[b])) {
			phys_keep(old, m);
		} else {
			const PhysGround *here = field >= 0 && phys_ground_here(&bodies[field ? b : a], &bodies[field ? a : b], &ground) ? &ground : 0;
			const uint32_t fast = (bodies[a].flags | bodies[b].flags) & PHYS_BODY_FAST;
			const PhysBody *at_a = &bodies[a], *at_b = &bodies[b];
			PhysSweep sweep;

			sweep.tries = 0;
			for (;;) {
				phys_collide(at_a, at_b, a, b, old, here, m);
				if (!fast || !phys_sweep(&sweep, at_a, at_b, step->dt, m))
					break;
				at_a = &sweep.a;
				at_b = &sweep.b;
			}
			if (m->count)
				phys_constraint(m, n, &work->solver_bodies[a], &work->solver_bodies[b], pf4_load(at_a->position),
								pf4_load(at_b->position), phys_rolling(at_a, at_b), &soft, &work->constraints[awake++]);
		}
		if (m->count)
			n++;
	}
	work->manifold_count = n;
	phys_window_start(&window, work->open, work->in, count);
	for (i = 0; i < awake; i++)
		solve += phys_window_add(&window, &work->constraints[i], work->solver_bodies, &batches[solve]);
	while (phys_window_end(&window, &batches[solve]))
		solve++;

	for (s = 0; s < PHYS_SUBSTEPS; s++) {
		for (i = 0; i < count; i++)
			phys_begin_substep(&work->solver_bodies[i], gravity);
		phys_warm_start_batches(batches, solve, work->solver_bodies);
		phys_solve_batches(batches, solve, work->solver_bodies, h, 1);
		for (i = 0; i < count; i++)
			phys_end_substep(&work->solver_bodies[i], h);
		phys_solve_batches(batches, solve, work->solver_bodies, h, 0);
	}
	phys_bounce_batches(batches, solve, work->solver_bodies);
	for (s = 0; s < solve; s++) {				/* the impulses, for the next step */
		phys_batch_finish(&batches[s]);
		for (i = 0; i < 4; i++) {
			const uint32_t contact = phys_batch_contact(&batches[s], i);

			for (k = 0; k < (contact & 7); k++)
				pf4_store((float *)&work->manifolds[contact >> 3].points[k].id, *phys_batch_impulse(&batches[s], i, k));
		}
	}
	for (i = 0; i < count; i++)
		if (bodies[i].flags & PHYS_BODY_ACTIVE)
			phys_store_body(&work->solver_bodies[i], step, &bodies[i]);
}

#endif
