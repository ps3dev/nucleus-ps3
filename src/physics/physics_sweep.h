#ifndef NUCLEUS_PHYSICS_SWEEP_H
#define NUCLEUS_PHYSICS_SWEEP_H

/*
 * Fast bodies: one that moves more than its least half size in a step could be past another before
 * they ever overlapped. Where such a one touches nothing at the step's start, its way is followed to
 * the first touch, and the contact there taken, with the way to it as the gap: the solver lets them
 * close it, no more. Turning is not followed. In a loop with phys_collide():
 *
 *   sweep.tries = 0;
 *   for (;;) {
 *       phys_collide(a, b, ..., m);
 *       if (neither is PHYS_BODY_FAST || !phys_sweep(&sweep, a, b, dt, m)) break;
 *       a = &sweep.a, b = &sweep.b;
 *   }
 *
 * after which a and b are the bodies where they touch. Planes and the ground need none of it: they
 * are solid however deep.
 */

#include "physics_types.h"
#include "physics_vec.h"

#define PHYS_SWEEP_STEPS	16	/* looks along the way, at most */
#define PHYS_SWEEP_HALVES	5	/* then between the last without a touch and the first with one */

typedef struct PhysSweep {
	PhysBody a, b;				/* where they are looked at */
	PhysF4 from_a, from_b, way_a, way_b;
	float t, step, end;			/* of the way, 0 to 1 */
	float before, touch;		/* the last place without a touch, and one with; below 0: none yet */
	uint32_t tries, halves;		/* tries 0: not begun */
} PhysSweep;

/* half the size along its shortest side; the lanes all the same */
static inline PhysF4 phys_least_half(const PhysBody *b)
{
	const PhysF4 size = pf4_load(b->size), x = pf4_lane(size, 0);
	const PhysI4 shape = (PhysI4)pf4_lane(pf4_load(b->inv_inertia), 3), box = { PHYS_BOX, PHYS_BOX, PHYS_BOX, PHYS_BOX };

	return pf4_select(x, pf4_min(x, pf4_min(pf4_lane(size, 1), pf4_lane(size, 2))), phys_same(shape, box));
}

/* sets or clears PHYS_BODY_FAST, for steps of dt */
static inline void phys_mark_fast(PhysBody *b, float dt)
{
	const PhysF4 v = pf4_load(b->velocity), way = v * pf4(dt), least = phys_least_half(b);	/* v: and the flags */
	const PhysI4 mark = { 0, 0, 0, PHYS_BODY_FAST };

	pf4_store(b->velocity, (PhysF4)(((PhysI4)v & ~mark) | (pf4_above(pf4_dot(way, way), least * least) & mark)));
}

/* the radius around its centre, for shapes before PHYS_PLANE */
static inline float phys_reach(const PhysBody *b)
{
	const float *s = b->size;

	return b->shape == PHYS_SPHERE ? s[0] : b->shape == PHYS_CAPSULE ? s[0] + s[1] : sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
}

static inline int phys_sweep_look(PhysSweep *s, float t)
{
	s->t = t;
	pf4_store(s->a.position, pf4_madd(s->way_a, pf4(t), s->from_a));
	pf4_store(s->b.position, pf4_madd(s->way_b, pf4(t), s->from_b));
	return 1;
}

static inline int phys_sweep_begin(PhysSweep *s, const PhysBody *a, const PhysBody *b, float dt)
{
	const float half_a = phys_least_half(a)[0], half_b = phys_least_half(b)[0], least = pf_min(half_a, half_b);
	PhysF4 way, apart;
	float square, half, room, r;

	if (a->shape >= PHYS_PLANE || b->shape >= PHYS_PLANE)
		return 0;
	s->way_a = pf4_xyz(pf4_load(a->velocity)) * pf4(dt);
	s->way_b = pf4_xyz(pf4_load(b->velocity)) * pf4(dt);
	s->from_a = pf4_load(a->position);
	s->from_b = pf4_load(b->position);
	way = s->way_b - s->way_a;
	apart = pf4_xyz(s->from_b - s->from_a);
	square = pf4_dot(way, way)[0];
	if (square <= least * least)		/* side by side */
		return 0;

	/* the part of the way on which the spheres around them overlap */
	square = 1.0f / square;
	r = phys_reach(a) + phys_reach(b) + PHYS_MARGIN;
	half = -pf4_dot(apart, way)[0] * square;
	room = half * half - (pf4_dot(apart, apart)[0] - r * r) * square;
	if (room <= 0.0f)
		return 0;
	room = sqrtf(room);
	s->before = pf_max(half - room, 0.0f);
	s->end = pf_min(half + room, 1.0f);
	if (s->before >= s->end)
		return 0;
	s->step = pf_max((half_a + half_b) * sqrtf(square), (s->end - s->before) * (1.0f / PHYS_SWEEP_STEPS));
	s->touch = -1.0f;
	s->tries = 1;
	s->halves = PHYS_SWEEP_HALVES;
	s->a = *a;
	s->b = *b;
	return phys_sweep_look(s, pf_min(s->before + s->step, s->end));
}

/* after phys_collide() filled m: whether it has to look again, at s->a and s->b */
static PHYS_APART int phys_sweep(PhysSweep *s, const PhysBody *a, const PhysBody *b, float dt, PhysManifold *m)
{
	uint32_t i;
	float gap;

	if (!s->tries)
		return !m->count && phys_sweep_begin(s, a, b, dt);
	if (m->count) {
		s->touch = s->t;
	} else {
		s->before = s->t;
		if (s->touch < 0.0f)			/* further on */
			return s->t < s->end && s->tries++ <= PHYS_SWEEP_STEPS && phys_sweep_look(s, pf_min(s->t + s->step, s->end));
		if (!s->halves)
			return phys_sweep_look(s, s->touch);
	}
	if (s->halves) {
		s->halves--;
		return phys_sweep_look(s, 0.5f * (s->before + s->touch));
	}

	gap = -pf4_dot(pf4_load(m->normal), s->way_b - s->way_a)[0] * s->touch;
	if (gap <= 0.0f)					/* they part, or pass by */
		m->count = 0;
	for (i = 0; i < m->count; i++) {
		PhysPoint *p = &m->points[i];

		p->separation += gap;
		p->id = PHYS_ID_AHEAD;
		p->normal_impulse = p->tangent_impulse[0] = p->tangent_impulse[1] = 0.0f;
	}
	return 0;
}

/* Whether nothing came of a contact found ahead: something else stopped them before. After the
 * solver ran */
static inline int phys_unmet(const PhysManifold *m)
{
	uint32_t i;

	if (__builtin_expect(m->points[0].id != PHYS_ID_AHEAD, 1))
		return 0;
	for (i = 1; i < m->count; i++)
		if (m->points[i].id != PHYS_ID_AHEAD)
			return 0;
	return 1;
}

#endif
