#ifndef NUCLEUS_PHYSICS_SLEEP_H
#define NUCLEUS_PHYSICS_SLEEP_H

/*
 * Bodies at rest sleep: they are not moved, and the contacts among them not solved, only kept, with
 * their impulses, so that a stack wakes as it fell asleep. A body sleeps once it has been still for
 * PHYS_STILL_TIME. Between the pairs and the contacts it is found who wakes:
 *
 *   a restless body (still for less than half that time) wakes those its bounds overlap, not more:
 *   in a large pile one always fidgets
 *   a fast one wakes its whole group: those it overlaps, those they overlap, and so on. So does a
 *   body the game changed, one that touched a changed or removed body in the last step, and one
 *   near a fixed body that moves or was changed. One that only spins is not fast: a ball may do
 *   so for long
 *
 * So whatever hits sleeping bodies wakes them before the contacts are solved: they give way as if
 * they never slept. Whoever is woken stays so for half the time at least: when what held it is
 * gone, it falls. Nothing is kept from step to step but each body's still time.
 */

#include "physics_math.h"
#include "physics_types.h"

#define PHYS_RESTLESS_TIME		(0.5f * PHYS_STILL_TIME)
#define PHYS_FAST				10.0f	/* times the speed that is still */

/* about a body, while that is found */
#define PHYS_STATE_MOVABLE		1
#define PHYS_STATE_RESTLESS		2
#define PHYS_STATE_NEAR			4	/* near a restless one */
#define PHYS_STATE_GROUP		8	/* wakes its group */
#define PHYS_STATE_RESET		16	/* its still time starts again */
#define PHYS_STATE_CHANGED		32	/* free, or changed by the game: wakes what it touched */
#define PHYS_STATE_MOVING		64	/* fixed, but moves or was changed: wakes what is near */

typedef struct PhysGroups {
	uint16_t *parent;			/* [bodies]: a body of the same group before it, or itself */
	uint8_t *state;				/* [bodies] */
} PhysGroups;

static inline void phys_group_body(const PhysBody *b, uint32_t index, const PhysStep *step, PhysGroups *g)
{
	const PhysV3 v = pv_load(b->velocity), w = pv_load(b->angular);
	const float fast = PHYS_FAST * step->still_speed;
	uint32_t s = 0;

	g->parent[index] = (uint16_t)index;
	if (!(b->flags & PHYS_BODY_ACTIVE)) {
		s = PHYS_STATE_CHANGED;
	} else {
		const int changed = (b->flags & (PHYS_BODY_FRESH | PHYS_BODY_PLACED)) != 0;

		if (changed)
			s = PHYS_STATE_CHANGED;
		if (b->inv_mass > 0.0f) {
			s |= PHYS_STATE_MOVABLE;
			if (step->wake)
				s |= PHYS_STATE_RESET;
			if (b->still < PHYS_RESTLESS_TIME)
				s |= PHYS_STATE_RESTLESS;
			if (changed || pv_dot(v, v) > fast * fast)
				s |= PHYS_STATE_GROUP;
		} else if (changed || pv_dot(v, v) + pv_dot(w, w) > 0.0f) {
			s |= PHYS_STATE_MOVING;
		}
	}
	g->state[index] = (uint8_t)s;
}

static inline uint32_t phys_group_of(PhysGroups *g, uint32_t i)
{
	while (g->parent[i] != i) {
		g->parent[i] = g->parent[g->parent[i]];
		i = g->parent[i];
	}
	return i;
}

/* after every body: the pairs, in any order */
static inline void phys_group_pairs(PhysGroups *g, const PhysPair *pairs, uint32_t count)
{
	uint32_t i;

	for (i = 0; i < count; i++) {
		const uint32_t a = pairs[i].a, b = pairs[i].b;

		if (g->state[a] & g->state[b] & PHYS_STATE_MOVABLE) {
			const uint32_t ra = phys_group_of(g, a), rb = phys_group_of(g, b);

			if (g->state[a] & PHYS_STATE_RESTLESS)
				g->state[b] |= PHYS_STATE_NEAR;
			if (g->state[b] & PHYS_STATE_RESTLESS)
				g->state[a] |= PHYS_STATE_NEAR;
			if (ra < rb)
				g->parent[rb] = (uint16_t)ra;
			else
				g->parent[ra] = (uint16_t)rb;
		} else if (g->state[a] & PHYS_STATE_MOVING) {
			g->state[b] |= PHYS_STATE_GROUP | PHYS_STATE_RESET;
		} else if (g->state[b] & PHYS_STATE_MOVING) {
			g->state[a] |= PHYS_STATE_GROUP | PHYS_STATE_RESET;
		}
	}
}

/* the last step's contacts, when the game changed bodies since. Of bodies there are fewer now if the
 * last ones were removed */
static inline void phys_group_touched(PhysGroups *g, uint32_t bodies, const PhysManifold *old, uint32_t count)
{
	uint32_t i;

	for (i = 0; i < count; i++) {
		const uint32_t a = old[i].a, b = old[i].b;

		if (b < bodies && (a >= bodies || g->state[a] & PHYS_STATE_CHANGED))
			g->state[b] |= PHYS_STATE_GROUP | PHYS_STATE_RESET;
		if (a < bodies && (b >= bodies || g->state[b] & PHYS_STATE_CHANGED))
			g->state[a] |= PHYS_STATE_GROUP | PHYS_STATE_RESET;
	}
}

/* after those: tells the groups */
static inline void phys_group_close(PhysGroups *g, uint32_t bodies)
{
	uint32_t i;

	for (i = 0; i < bodies; i++)
		if (g->state[i] & PHYS_STATE_GROUP)
			g->state[phys_group_of(g, i)] |= PHYS_STATE_GROUP;
}

/* then, for every body: puts it to sleep or wakes it. Returns whether that changed it */
static inline int phys_group_apply(PhysGroups *g, uint32_t index, PhysBody *b)
{
	const uint32_t s = g->state[index], flags = b->flags;
	const float still = b->still;

	if (!(s & PHYS_STATE_MOVABLE))
		return 0;
	if (s & PHYS_STATE_RESET)
		b->still = 0.0f;
	else if (s & PHYS_STATE_NEAR || g->state[phys_group_of(g, index)] & PHYS_STATE_GROUP)
		b->still = pf_min(still, PHYS_RESTLESS_TIME);
	if (b->still < PHYS_STILL_TIME) {
		b->flags &= ~(uint32_t)PHYS_BODY_ASLEEP;
	} else if (!(flags & PHYS_BODY_ASLEEP)) {
		b->flags |= PHYS_BODY_ASLEEP;
		pv_store(b->velocity, pv3(0.0f, 0.0f, 0.0f));
		pv_store(b->angular, pv3(0.0f, 0.0f, 0.0f));
	}
	return b->flags != flags || b->still != still;
}

/* whether a pair's contact is only kept: one asleep, and the other too or fixed */
static inline int phys_pair_asleep(const PhysBody *a, const PhysBody *b)
{
	return ((a->flags | b->flags) & PHYS_BODY_ASLEEP) != 0 && (a->flags & PHYS_BODY_ASLEEP || a->inv_mass <= 0.0f) &&
		   (b->flags & PHYS_BODY_ASLEEP || b->inv_mass <= 0.0f);
}

/* such a pair's contact, from the last step's (0: they do not touch) */
static inline void phys_keep(const PhysManifold *old, PhysManifold *m)
{
	if (old) {
		*m = *old;
		m->hit = 0.0f;
	} else {
		m->count = 0;
	}
}

#endif
