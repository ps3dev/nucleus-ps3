#ifndef NUCLEUS_PHYSICS_SOLVE_H
#define NUCLEUS_PHYSICS_SOLVE_H

/*
 * Phase 3: sequential impulses over PHYS_SUBSTEPS short steps. Each one adds gravity, solves the
 * contacts once with a soft push out of overlaps, moves the bodies, and solves once more without
 * the push, so it adds no energy. Impulses carry over from step to step. Contacts are taken in the
 * same order every time: the same input gives the same result. Most are solved four at once
 * (physics_four.h); here are the loops for one.
 *
 * The passes take any run of the contacts, so that a job can stream them through its memory:
 *
 *   phys_soft(), phys_solver_body() for every body, phys_constraint() for every contact
 *   for each substep:
 *     phys_begin_substep() for every body
 *     phys_warm_start() and phys_solve(push 1), over all contacts each
 *     phys_end_substep() for every body
 *     phys_solve(push 0) over all contacts
 *   phys_bounce() over all contacts, then phys_store_body() for every body
 */

#include "physics_math.h"
#include "physics_types.h"
#include "physics_vec.h"

/* the approach speed from which things bounce, and the fastest push out of an overlap */
#define PHYS_BOUNCE_SPEED	1.0f
#define PHYS_PUSH_SPEED		3.0f

/* a body while it is solved: 144 bytes. One asleep has no velocity, mass or gravity here: to those
 * awake it is as good as fixed */
typedef struct PhysSolverBody {
	PhysF4 v;				/* velocity */
	PhysF4 w;				/* angular velocity */
	PhysF4 dp;				/* moved since the step began */
	PhysF4 dr;				/* turned since: a rotation vector, small */
	PhysF4 inertia[3];		/* inverse, in the world's axes: columns */
	PhysF4 rotation;
	PhysF4 has;				/* PHYS_HAS_* */
} PhysSolverBody;

/* lanes of PhysSolverBody::has */
#define PHYS_HAS_INV_MASS	0
#define PHYS_HAS_LINEAR		1	/* the velocity's part left after a substep's damping */
#define PHYS_HAS_ANGULAR	2
#define PHYS_HAS_GRAVITY	3	/* times the step's */

/* a contact point while it is solved: 64 bytes */
typedef struct PhysRow {
	PhysF4 ra;				/* from a's centre; and the separation at the step's start */
	PhysF4 rb;				/* from b's; and the mass along the normal */
	PhysF4 has;				/* PHYS_ROW_* */
	PhysF4 tangent;			/* the impulses along t1 and t2, PhysPoint::id, and phys_rolling() */
} PhysRow;

/* lanes of PhysRow::has */
#define PHYS_ROW_MASS		0	/* along both tangents: friction then turns against the sliding */
#define PHYS_ROW_APPROACH	1	/* the normal velocity at the step's start */
#define PHYS_ROW_MOST		2	/* the largest normal impulse */
#define PHYS_ROW_IMPULSE	3	/* the normal one */

/* a pair's contact while it is solved: 320 bytes */
typedef struct PhysConstraint {
	uint16_t a, b;
	uint32_t contact;		/* 8 times its place among the contacts, and how many points it has */
	float friction;
	float restitution;
	PhysF4 normal;			/* and the soft push's rate */
	PhysF4 t1;				/* ... its part of the mass */
	PhysF4 t2;				/* ... and of the impulse */
	PhysRow rows[PHYS_POINTS_MAX];
} PhysConstraint;

PHYS_STATIC_ASSERT(sizeof(PhysSolverBody) == 144, "keep the size stated");
PHYS_STATIC_ASSERT(sizeof(PhysRow) == 64, "keep the size stated");
PHYS_STATIC_ASSERT(sizeof(PhysConstraint) == 320, "PhysConstraint is DMAed: keep its size");

static inline uint32_t phys_points(const PhysConstraint *c)
{
	return c->contact & 7;
}

static inline void phys_solver_body(const PhysBody *b, const PhysStep *step, PhysSolverBody *s)
{
	const float h = step->dt / PHYS_SUBSTEPS;
	const PhysF4 none = { 0.0f, 0.0f, 0.0f, 0.0f };

	s->v = pf4_xyz(pf4_load(b->velocity));
	s->w = pf4_xyz(pf4_load(b->angular));
	s->dp = s->dr = none;
	s->rotation = pf4_load(b->rotation);
	if (b->flags & PHYS_BODY_ASLEEP) {
		s->inertia[0] = s->inertia[1] = s->inertia[2] = s->has = none;
	} else {
		const PhysF4 d = pf4_load(b->inv_inertia), damping = pf4_load(&b->linear_damping);	/* and gravity_scale */
		const PhysF4 mass = pf4_lane(pf4_load(b->position), 3), kept = pf4_rcp(pf4_madd(damping, pf4(h), pf4(1.0f)));
		const PhysF4 gravity = pf4_select(none, damping, pf4_above(mass, none));
		PhysF4 r[3], t[3];

		/* r * diag(d) * r^T */
		pf4_rotation(s->rotation, r);
		pf4_transpose3(r, t);
		r[0] = pf4_xyz(r[0]) * pf4_lane(d, 0);
		r[1] = pf4_xyz(r[1]) * pf4_lane(d, 1);
		r[2] = pf4_xyz(r[2]) * pf4_lane(d, 2);
		s->inertia[0] = pf4_mul(r, t[0]);
		s->inertia[1] = pf4_mul(r, t[1]);
		s->inertia[2] = pf4_mul(r, t[2]);
		s->has = pf4_shuffle(pf4_shuffle(mass, kept, 0, 4, 0, 5), gravity, 0, 1, 3, 6);
	}
}

/* the velocity a substep's gravity adds */
static inline PhysF4 phys_gravity(const PhysStep *step)
{
	const float h = step->dt / PHYS_SUBSTEPS;

	return (PhysF4){ step->gravity[0] * h, step->gravity[1] * h, step->gravity[2] * h, 0.0f };
}

/* of b's point against a's */
static inline PhysF4 phys_relative(PhysF4 va, PhysF4 wa, PhysF4 vb, PhysF4 wb, PhysF4 ra, PhysF4 rb)
{
	return vb + pf4_cross(wb, rb) - va - pf4_cross(wa, ra);
}

/* a contact's soft push, a damped spring: its rate, its part of the mass and of the impulse. As stiff
 * as the substep allows, stiffer against what does not move (the second) */
typedef struct PhysSoft {
	PhysF4 push[2];
} PhysSoft;

static inline PhysSoft phys_soft(const PhysStep *step)
{
	const float h = step->dt / PHYS_SUBSTEPS, hertz = pf_min(30.0f, 0.25f / h);
	PhysSoft s;
	uint32_t i;

	for (i = 0; i < 2; i++) {
		const float omega = 6.2831853f * hertz * (float)(i + 1), a1 = 2.0f * 10.0f + h * omega, a2 = h * omega * a1;
		const float a3 = 1.0f / (1.0f + a2);

		s.push[i] = (PhysF4){ omega / a1, a2 * a3, a3, 0.0f };
	}
	return s;
}

/* what a unit impulse with the lever arm r along the axis turns a body along it, before the sum over x y z */
static inline PhysF4 phys_turning(const PhysSolverBody *s, PhysF4 r, PhysF4 axis)
{
	const PhysF4 x = pf4_cross(r, axis);

	return x * pf4_mul(s->inertia, x);
}

/* how far from a round body's middle its weight seems to press, which stops it from rolling; of two
 * bodies the larger, 0: no such friction */
static inline float phys_rolling(const PhysBody *a, const PhysBody *b)
{
	return pf_max(a->shape <= PHYS_CAPSULE ? a->rolling : 0.0f, b->shape <= PHYS_CAPSULE ? b->rolling : 0.0f);
}

/* place: m's among the contacts; pa, pb: the bodies' positions at the step's start; rolling:
 * phys_rolling() */
static inline void phys_constraint(const PhysManifold *m, uint32_t place, const PhysSolverBody *a, const PhysSolverBody *b,
								   PhysF4 pa, PhysF4 pb, float rolling, const PhysSoft *soft, PhysConstraint *c)
{
	const PhysF4 none = pf4(0.0f), n = pf4_xyz(pf4_load(m->normal));
	const PhysF4 mass_a = pf4_lane(a->has, PHYS_HAS_INV_MASS), mass_b = pf4_lane(b->has, PHYS_HAS_INV_MASS);
	const PhysF4 push = pf4_select(soft->push[1], soft->push[0], pf4_above(mass_a, none) & pf4_above(mass_b, none));
	const PhysF4 masses = pf4_xyz(mass_a + mass_b);
	const uint32_t count = m->count;
	PhysF4 t1, t2;
	uint32_t i;

	pf4_basis(n, &t1, &t2);
	pf4_store((float *)c, pf4_load((const float *)m));	/* a, b, count, friction, restitution */
	c->contact = place * 8 + count;
	c->normal = pf4_with(n, pf4_lane(push, 0));
	c->t1 = pf4_with(t1, pf4_lane(push, 1));
	c->t2 = pf4_with(t2, pf4_lane(push, 2));
	for (i = 0; i < count; i++) {
		const PhysPoint *p = &m->points[i];
		PhysRow *r = &c->rows[i];
		const PhysF4 at = pf4_load(p->position);				/* and the separation */
		const PhysF4 had = pf4_load((const float *)&p->id);		/* the impulses, after it */
		const PhysF4 ra = pf4_xyz(at - pa), rb = pf4_xyz(at - pb);
		/* what unit impulses along n, t1 and t2 change the relative velocity by; and that along n */
		const PhysF4 k = pf4_sums4(phys_turning(a, ra, n) + phys_turning(b, rb, n), phys_turning(a, ra, t1) + phys_turning(b, rb, t1),
								   phys_turning(a, ra, t2) + phys_turning(b, rb, t2),
								   phys_relative(a->v, a->w, b->v, b->w, ra, rb) * n) + masses;
		const PhysF4 most = pf4_max(k, pf4_shuffle(k, k, 0, 2, 1, 3));
		const PhysF4 mass = pf4_select(none, pf4_rcp(pf4_max(most, pf4(1e-20f))), pf4_above(most, none));	/* 1/k, 1/most */

		r->ra = pf4_with(ra, at);
		r->rb = pf4_with(rb, pf4_lane(mass, 0));
		r->has = pf4_shuffle(pf4_shuffle(mass, k, 1, 7, 1, 7), pf4_shuffle(none, had, 0, 5, 0, 5), 0, 1, 4, 5);
		r->tangent = pf4_with(pf4_shuffle(had, had, 2, 3, 0, 0), pf4(rolling));
	}
}

static inline void phys_begin_substep(PhysSolverBody *s, PhysF4 gravity)
{
	s->v = pf4_madd(gravity, pf4_lane(s->has, PHYS_HAS_GRAVITY), s->v) * pf4_lane(s->has, PHYS_HAS_LINEAR);
	s->w = s->w * pf4_lane(s->has, PHYS_HAS_ANGULAR);
}

/* h: a substep */
static inline void phys_end_substep(PhysSolverBody *s, float h)
{
	const PhysF4 hh = pf4(h), q = s->rotation, w = s->w;
	/* half of w times q, as quaternions */
	const PhysF4 xyz = pf4_madd(w, pf4_lane(q, 3), pf4_cross(w, q));
	const PhysF4 turned = pf4_madd(pf4_with(xyz, -pf4_lane(pf4_sums(w * q, w), 0)), pf4(0.5f * h), q);
	const PhysF4 squares = turned * turned;

	s->dp = pf4_madd(s->v, hh, s->dp);
	s->dr = pf4_madd(w, hh, s->dr);
	s->rotation = turned * pf4_rsqrt(pf4_lane(pf4_sums(squares, squares), 0) + pf4_lane(squares, 3));
}

static PHYS_APART void phys_warm_start(const PhysConstraint *c, uint32_t count, PhysSolverBody *bodies)
{
	uint32_t i, k;

	for (i = 0; i < count; i++, c++) {
		PhysSolverBody *a = &bodies[c->a], *b = &bodies[c->b];
		const PhysF4 n = pf4_xyz(c->normal), t1 = pf4_xyz(c->t1), t2 = pf4_xyz(c->t2);
		PhysF4 sum = { 0.0f, 0.0f, 0.0f, 0.0f }, turn_a = sum, turn_b = sum;

		for (k = 0; k < phys_points(c); k++) {
			const PhysRow *r = &c->rows[k];
			const PhysF4 p = pf4_madd(t2, pf4_lane(r->tangent, 1),
									  pf4_madd(t1, pf4_lane(r->tangent, 0), n * pf4_lane(r->has, PHYS_ROW_IMPULSE)));

			sum = sum + p;
			turn_a = turn_a + pf4_cross(r->ra, p);
			turn_b = turn_b + pf4_cross(r->rb, p);
		}
		a->v = pf4_nmsub(sum, pf4_lane(a->has, PHYS_HAS_INV_MASS), a->v);
		a->w = a->w - pf4_mul(a->inertia, turn_a);
		b->v = pf4_madd(sum, pf4_lane(b->has, PHYS_HAS_INV_MASS), b->v);
		b->w = b->w + pf4_mul(b->inertia, turn_b);
	}
}

/* Friction against rolling and spinning: turns b against a slower, by an impulse of most at most,
 * which is not carried over: the friction of the points sees to the rest */
static PHYS_APART void phys_roll(PhysSolverBody *a, PhysSolverBody *b, PhysF4 most)
{
	const PhysF4 w = pf4_xyz(b->w - a->w), turn_a = pf4_mul(a->inertia, w), turn_b = pf4_mul(b->inertia, w), ww = pf4_dot(w, w);
	/* what stops it, and what there is, both over w's length */
	const PhysF4 all = ww * pf4_rcp(pf4_max(pf4_dot(w, turn_a + turn_b), pf4(1e-20f)));
	const PhysF4 much = pf4_min(all, most * pf4_rsqrt(pf4_max(ww, pf4(1e-20f))));

	a->w = pf4_madd(turn_a, much, a->w);
	b->w = pf4_nmsub(turn_b, much, b->w);
}

/* push: 1 pushes overlapping bodies apart, 0 only keeps them from closing in. h: a substep */
static PHYS_APART void phys_solve(PhysConstraint *c, uint32_t count, PhysSolverBody *bodies, float h, int push)
{
	const PhysF4 inv_h = pf4(1.0f / h), none = pf4(0.0f), one = pf4(1.0f), fastest = pf4(-PHYS_PUSH_SPEED);
	uint32_t i, k;

	for (i = 0; i < count; i++, c++) {
		PhysSolverBody *a = &bodies[c->a], *b = &bodies[c->b];
		const PhysF4 n = pf4_xyz(c->normal), t1 = pf4_xyz(c->t1), t2 = pf4_xyz(c->t2), friction = pf4(c->friction);
		const PhysF4 rate = push ? pf4_lane(c->normal, 3) : none, scale = push ? pf4_lane(c->t1, 3) : one;
		const PhysF4 soft = push ? pf4_lane(c->t2, 3) : none;
		const PhysF4 ma = pf4_lane(a->has, PHYS_HAS_INV_MASS), mb = pf4_lane(b->has, PHYS_HAS_INV_MASS);
		/* how far apart they came since the step began */
		const PhysF4 moved = n * (b->dp - a->dp), dra = a->dr, drb = b->dr;
		PhysF4 va = a->v, wa = a->w, vb = b->v, wb = b->w;

		/* friction first, the normal last: not to sink in matters more */
		for (k = 0; k < phys_points(c); k++) {
			PhysRow *r = &c->rows[k];
			const PhysF4 ra = r->ra, rb = r->rb, dv = phys_relative(va, wa, vb, wb, ra, rb), was = r->tangent;
			const PhysF4 limit = friction * pf4_lane(r->has, PHYS_ROW_IMPULSE);
			const PhysF4 to = pf4_nmsub(pf4_sums(dv * t1, dv * t2), pf4_lane(r->has, PHYS_ROW_MASS), was);
			const PhysF4 squares = to * to, ll = pf4_lane(squares, 0) + pf4_lane(squares, 1);
			const PhysF4 now = to * pf4_select(one, limit * pf4_rsqrt(pf4_max(ll, pf4(1e-30f))), pf4_above(ll, limit * limit));
			const PhysF4 d = now - was, p = pf4_madd(t2, pf4_lane(d, 1), t1 * pf4_lane(d, 0));

			r->tangent = pf4_shuffle(now, was, 0, 1, 6, 7);
			va = pf4_nmsub(p, ma, va);
			wa = wa - pf4_mul(a->inertia, pf4_cross(ra, p));
			vb = pf4_madd(p, mb, vb);
			wb = wb + pf4_mul(b->inertia, pf4_cross(rb, p));
		}
		for (k = 0; k < phys_points(c); k++) {
			PhysRow *r = &c->rows[k];
			const PhysF4 ca = pf4_cross(r->ra, n), cb = pf4_cross(r->rb, n);
			const PhysF4 was = pf4_lane(r->has, PHYS_ROW_IMPULSE), mass = pf4_lane(r->rb, 3);
			/* the normal velocity, and where the point is now */
			const PhysF4 sums = pf4_sums(pf4_nmsub(ca, wa, pf4_madd(cb, wb, n * (vb - va))),
										 pf4_nmsub(ca, dra, pf4_madd(cb, drb, moved)));
			const PhysF4 vn = pf4_lane(sums, 0), s = pf4_lane(r->ra, 3) + pf4_lane(sums, 1);
			const PhysI4 open = pf4_above(s, none);
			/* it may close a gap, no more */
			const PhysF4 bias = pf4_select(pf4_max(rate * s, fastest), s * inv_h, open);
			const PhysF4 change = pf4_madd(mass * pf4_select(scale, one, open), vn + bias, pf4_select(soft, none, open) * was);
			const PhysF4 now = pf4_max(was - change, none), d = now - was, p = n * d;

			/* the largest, and this one */
			r->has = pf4_shuffle(pf4_max(r->has, now), pf4_with(r->has, now), 4, 5, 2, 7);
			va = pf4_nmsub(p, ma, va);
			wa = pf4_nmsub(pf4_mul(a->inertia, ca), d, wa);
			vb = pf4_madd(p, mb, vb);
			wb = pf4_madd(pf4_mul(b->inertia, cb), d, wb);
		}
		a->v = va;
		a->w = wa;
		b->v = vb;
		b->w = wb;
		if (push && phys_points(c) && c->rows[0].tangent[3] > 0.0f) {
			PhysF4 sum = none;

			for (k = 0; k < phys_points(c); k++)
				sum = sum + pf4_lane(c->rows[k].has, PHYS_ROW_IMPULSE);
			phys_roll(a, b, sum * pf4_lane(c->rows[0].tangent, 3));
		}
	}
}

static PHYS_APART void phys_bounce(PhysConstraint *c, uint32_t count, PhysSolverBody *bodies)
{
	uint32_t i, k;

	for (i = 0; i < count; i++, c++) {
		PhysSolverBody *a = &bodies[c->a], *b = &bodies[c->b];
		const PhysF4 n = pf4_xyz(c->normal);

		if (c->restitution <= 0.0f)
			continue;
		for (k = 0; k < phys_points(c); k++) {
			PhysRow *r = &c->rows[k];
			const PhysF4 was = pf4_lane(r->has, PHYS_ROW_IMPULSE), ca = pf4_cross(r->ra, n), cb = pf4_cross(r->rb, n);
			PhysF4 vn, now, d;

			if (r->has[PHYS_ROW_APPROACH] > -PHYS_BOUNCE_SPEED || r->has[PHYS_ROW_MOST] <= 0.0f)
				continue;
			vn = pf4_lane(pf4_sums(phys_relative(a->v, a->w, b->v, b->w, r->ra, r->rb) * n, n), 0);
			now = pf4_max(pf4_nmsub(pf4_lane(r->rb, 3),
									pf4_madd(pf4(c->restitution), pf4_lane(r->has, PHYS_ROW_APPROACH), vn), was), pf4(0.0f));
			d = now - was;
			r->has = pf4_with(r->has, now);
			a->v = pf4_nmsub(n * d, pf4_lane(a->has, PHYS_HAS_INV_MASS), a->v);
			a->w = pf4_nmsub(pf4_mul(a->inertia, ca), d, a->w);
			b->v = pf4_madd(n * d, pf4_lane(b->has, PHYS_HAS_INV_MASS), b->v);
			b->w = pf4_madd(pf4_mul(b->inertia, cb), d, b->w);
		}
	}
}

/* of an active body */
static inline void phys_store_body(const PhysSolverBody *s, const PhysStep *step, PhysBody *b)
{
	const float limit = step->still_speed * step->still_speed;
	const PhysF4 speeds = pf4_sums(s->v * s->v, s->w * s->w);

	if (b->flags & PHYS_BODY_ASLEEP)
		return;
	b->still = speeds[0] < limit && speeds[1] < limit ? b->still + step->dt : 0.0f;
	/* each with what lies behind it */
	pf4_store(b->position, pf4_with(pf4_load(b->position) + s->dp, pf4_load(b->position)));
	pf4_store(b->velocity, pf4_with(s->v, pf4_load(b->velocity)));
	pf4_store(b->angular, pf4_with(s->w, pf4_load(b->angular)));
	pf4_store(b->rotation, s->rotation);
	b->flags &= ~(uint32_t)(PHYS_BODY_FRESH | PHYS_BODY_PLACED);
}

#endif
