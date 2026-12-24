#ifndef NUCLEUS_PHYSICS_SOLVE_H
#define NUCLEUS_PHYSICS_SOLVE_H

/*
 * Phase 3: sequential impulses over PHYS_SUBSTEPS short steps. Each one adds gravity, solves the
 * contacts once with a soft push out of overlaps, moves the bodies, and solves once more without
 * the push, so it adds no energy. Impulses carry over from step to step. Contacts are taken in the
 * same order every time: the same input gives the same result.
 *
 * The passes take any run of the contacts, so that a job can stream them through its memory:
 *
 *   phys_solver_body() for every body, phys_constraint() for every contact
 *   for each substep:
 *     phys_begin_substep() for every body
 *     phys_warm_start() and phys_solve(push 1), over all contacts each
 *     phys_end_substep() for every body
 *     phys_solve(push 0) over all contacts
 *   phys_bounce() over all contacts, then phys_store() for each contact and phys_store_body()
 */

#include "physics_math.h"
#include "physics_types.h"

/* the approach speed from which things bounce, and the fastest push out of an overlap */
#define PHYS_BOUNCE_SPEED	1.0f
#define PHYS_PUSH_SPEED		3.0f

/* a body while it is solved: 144 bytes */
typedef struct PhysSolverBody {
	PhysV3 v;				/* velocity */
	float inv_mass;
	PhysV3 w;				/* angular velocity */
	float linear_keep;		/* the velocity's part left after a substep's damping */
	PhysV3 dp;				/* moved since the step began */
	float angular_keep;
	PhysV3 dr;				/* turned since: a rotation vector, small */
	uint32_t asleep;		/* stays where it is */
	PhysV3 gravity;			/* the velocity a substep adds */
	float pad1;
	PhysM3 inertia;			/* inverse, in the world's axes */
	float pad2[3];
	float rotation[4];
} PhysSolverBody;

/* a contact point while it is solved: 64 bytes */
typedef struct PhysRow {
	PhysV3 ra;				/* from a's centre */
	float separation;		/* at the step's start, less what the lever arms account for */
	PhysV3 rb;
	float normal_mass;
	float tangent_mass;		/* one for both directions: friction then turns against the sliding */
	float approach;			/* the normal velocity at the step's start */
	float most;				/* the largest normal impulse */
	float normal_impulse;
	float tangent_impulse[2];
	float pad[2];
} PhysRow;

/* a pair's contact while it is solved: 320 bytes */
typedef struct PhysConstraint {
	uint16_t a, b;
	uint32_t count;
	float friction;
	float restitution;
	PhysV3 normal;
	float bias_rate;		/* the soft push */
	PhysV3 t1;
	float mass_scale;
	PhysV3 t2;
	float impulse_scale;
	PhysRow rows[PHYS_POINTS_MAX];
} PhysConstraint;

PHYS_STATIC_ASSERT(sizeof(PhysSolverBody) == 144, "keep the size stated");
PHYS_STATIC_ASSERT(sizeof(PhysRow) == 64, "keep the size stated");
PHYS_STATIC_ASSERT(sizeof(PhysConstraint) == 320, "PhysConstraint is DMAed: keep its size");

static inline void phys_solver_body(const PhysBody *b, const PhysStep *step, PhysSolverBody *s)
{
	const float h = step->dt / PHYS_SUBSTEPS;
	const PhysM3 r = pm_from_quat(b->rotation);
	uint32_t i;

	s->v = pv_load(b->velocity);
	s->w = pv_load(b->angular);
	s->inv_mass = b->inv_mass;
	s->linear_keep = 1.0f / (1.0f + h * b->linear_damping);
	s->angular_keep = 1.0f / (1.0f + h * b->angular_damping);
	s->dp = s->dr = pv3(0.0f, 0.0f, 0.0f);
	s->gravity = pv_scale(pv_load(step->gravity), b->inv_mass > 0.0f ? h * b->gravity_scale : 0.0f);
	s->inertia = pm_rotate_diag(&r, b->inv_inertia);
	s->asleep = b->flags & PHYS_BODY_ASLEEP;
	s->pad1 = s->pad2[0] = s->pad2[1] = s->pad2[2] = 0.0f;
	for (i = 0; i < 4; i++)
		s->rotation[i] = b->rotation[i];
	if (s->asleep) {	/* to those awake it is as good as fixed */
		s->inv_mass = 0.0f;
		s->inertia.c[0] = s->inertia.c[1] = s->inertia.c[2] = pv3(0.0f, 0.0f, 0.0f);
	}
}

static inline PhysV3 phys_relative(const PhysSolverBody *a, const PhysSolverBody *b, PhysV3 ra, PhysV3 rb)
{
	return pv_sub(pv_add(b->v, pv_cross(b->w, rb)), pv_add(a->v, pv_cross(a->w, ra)));
}

/* what a unit impulse along n at the lever arms changes the relative velocity by, inverted */
static inline float phys_mass(const PhysSolverBody *a, const PhysSolverBody *b, PhysV3 ra, PhysV3 rb, PhysV3 n)
{
	const PhysV3 xa = pv_cross(ra, n), xb = pv_cross(rb, n);
	const float k = a->inv_mass + b->inv_mass + pv_dot(xa, pm_mul(&a->inertia, xa)) + pv_dot(xb, pm_mul(&b->inertia, xb));

	return k > 0.0f ? 1.0f / k : 0.0f;
}

/* pa, pb: the bodies' positions at the step's start */
static inline void phys_constraint(const PhysManifold *m, const PhysSolverBody *a, const PhysSolverBody *b, PhysV3 pa,
								   PhysV3 pb, const PhysStep *step, PhysConstraint *c)
{
	const float h = step->dt / PHYS_SUBSTEPS;
	/* a damped spring: as stiff as the substep allows, stiffer against what does not move */
	const float hertz = pf_min(30.0f, 0.25f / h) * (a->inv_mass > 0.0f && b->inv_mass > 0.0f ? 1.0f : 2.0f);
	const float omega = 6.2831853f * hertz, a1 = 2.0f * 10.0f + h * omega, a2 = h * omega * a1, a3 = 1.0f / (1.0f + a2);
	uint32_t i;

	c->a = m->a;
	c->b = m->b;
	c->count = m->count;
	c->friction = m->friction;
	c->restitution = m->restitution;
	c->normal = pv_load(m->normal);
	pv_basis(c->normal, &c->t1, &c->t2);
	c->bias_rate = omega / a1;
	c->mass_scale = a2 * a3;
	c->impulse_scale = a3;
	for (i = 0; i < m->count; i++) {
		const PhysPoint *p = &m->points[i];
		PhysRow *r = &c->rows[i];
		const PhysV3 at = pv_load(p->position);

		r->ra = pv_sub(at, pa);
		r->rb = pv_sub(at, pb);
		r->separation = p->separation;
		r->normal_mass = phys_mass(a, b, r->ra, r->rb, c->normal);
		r->tangent_mass = pf_min(phys_mass(a, b, r->ra, r->rb, c->t1), phys_mass(a, b, r->ra, r->rb, c->t2));
		r->approach = pv_dot(phys_relative(a, b, r->ra, r->rb), c->normal);
		r->most = 0.0f;
		r->normal_impulse = p->normal_impulse;
		r->tangent_impulse[0] = p->tangent_impulse[0];
		r->tangent_impulse[1] = p->tangent_impulse[1];
		r->pad[0] = r->pad[1] = 0.0f;
	}
}

static inline void phys_apply(PhysSolverBody *a, PhysSolverBody *b, PhysV3 ra, PhysV3 rb, PhysV3 p)
{
	a->v = pv_madd(a->v, p, -a->inv_mass);
	a->w = pv_sub(a->w, pm_mul(&a->inertia, pv_cross(ra, p)));
	b->v = pv_madd(b->v, p, b->inv_mass);
	b->w = pv_add(b->w, pm_mul(&b->inertia, pv_cross(rb, p)));
}

static inline void phys_begin_substep(PhysSolverBody *s)
{
	if (s->asleep)
		return;
	s->v = pv_scale(pv_add(s->v, s->gravity), s->linear_keep);
	s->w = pv_scale(s->w, s->angular_keep);
}

static inline void phys_end_substep(PhysSolverBody *s, float h)
{
	if (s->asleep)
		return;
	s->dp = pv_madd(s->dp, s->v, h);
	s->dr = pv_madd(s->dr, s->w, h);
	pq_integrate(s->rotation, s->w, h);
}

static inline void phys_warm_start(const PhysConstraint *c, uint32_t count, PhysSolverBody *bodies)
{
	uint32_t i, k;

	for (i = 0; i < count; i++, c++) {
		for (k = 0; k < c->count; k++) {
			const PhysRow *r = &c->rows[k];
			const PhysV3 p = pv_madd(pv_madd(pv_scale(c->normal, r->normal_impulse), c->t1, r->tangent_impulse[0]), c->t2,
									 r->tangent_impulse[1]);
			phys_apply(&bodies[c->a], &bodies[c->b], r->ra, r->rb, p);
		}
	}
}

/* push: 1 pushes overlapping bodies apart, 0 only keeps them from closing in. h: a substep */
static inline void phys_solve(PhysConstraint *c, uint32_t count, PhysSolverBody *bodies, float h, int push)
{
	const float inv_h = 1.0f / h;
	uint32_t i, k;

	for (i = 0; i < count; i++, c++) {
		PhysSolverBody *a = &bodies[c->a], *b = &bodies[c->b];

		/* friction first, the normal last: not to sink in matters more */
		for (k = 0; k < c->count; k++) {
			PhysRow *r = &c->rows[k];
			const PhysV3 dv = phys_relative(a, b, r->ra, r->rb);
			const float limit = c->friction * r->normal_impulse;
			float x = r->tangent_impulse[0] - r->tangent_mass * pv_dot(dv, c->t1);
			float y = r->tangent_impulse[1] - r->tangent_mass * pv_dot(dv, c->t2);
			const float ll = x * x + y * y;
			PhysV3 p;

			if (ll > limit * limit) {
				const float s = limit / sqrtf(ll);
				x *= s;
				y *= s;
			}
			p = pv_madd(pv_scale(c->t1, x - r->tangent_impulse[0]), c->t2, y - r->tangent_impulse[1]);
			r->tangent_impulse[0] = x;
			r->tangent_impulse[1] = y;
			phys_apply(a, b, r->ra, r->rb, p);
		}
		for (k = 0; k < c->count; k++) {
			PhysRow *r = &c->rows[k];
			/* where the point is now: the bodies moved and turned since the step began */
			const PhysV3 da = pv_add(a->dp, pv_cross(a->dr, r->ra)), db = pv_add(b->dp, pv_cross(b->dr, r->rb));
			const float s = r->separation + pv_dot(pv_sub(db, da), c->normal);
			const float vn = pv_dot(phys_relative(a, b, r->ra, r->rb), c->normal);
			float bias = 0.0f, mass = 1.0f, soft = 0.0f, impulse;

			if (s > 0.0f) {
				bias = s * inv_h;	/* may close the gap, no more */
			} else if (push) {
				bias = pf_max(c->bias_rate * s, -PHYS_PUSH_SPEED);
				mass = c->mass_scale;
				soft = c->impulse_scale;
			}
			impulse = pf_max(r->normal_impulse - r->normal_mass * mass * (vn + bias) - soft * r->normal_impulse, 0.0f);
			phys_apply(a, b, r->ra, r->rb, pv_scale(c->normal, impulse - r->normal_impulse));
			r->normal_impulse = impulse;
			r->most = pf_max(r->most, impulse);
		}
	}
}

static inline void phys_bounce(PhysConstraint *c, uint32_t count, PhysSolverBody *bodies)
{
	uint32_t i, k;

	for (i = 0; i < count; i++, c++) {
		PhysSolverBody *a = &bodies[c->a], *b = &bodies[c->b];

		if (c->restitution <= 0.0f)
			continue;
		for (k = 0; k < c->count; k++) {
			PhysRow *r = &c->rows[k];
			float vn, impulse;

			if (r->approach > -PHYS_BOUNCE_SPEED || r->most <= 0.0f)
				continue;
			vn = pv_dot(phys_relative(a, b, r->ra, r->rb), c->normal);
			impulse = pf_max(r->normal_impulse - r->normal_mass * (vn + c->restitution * r->approach), 0.0f);
			phys_apply(a, b, r->ra, r->rb, pv_scale(c->normal, impulse - r->normal_impulse));
			r->normal_impulse = impulse;
		}
	}
}

static inline int phys_is_of(const PhysConstraint *c, const PhysManifold *m)
{
	return c->a == m->a && c->b == m->b;
}

/* the impulses, for the next step */
static inline void phys_store(const PhysConstraint *c, PhysManifold *m)
{
	uint32_t i;

	for (i = 0; i < c->count; i++) {
		m->points[i].normal_impulse = c->rows[i].normal_impulse;
		m->points[i].tangent_impulse[0] = c->rows[i].tangent_impulse[0];
		m->points[i].tangent_impulse[1] = c->rows[i].tangent_impulse[1];
	}
}

/* of an active body */
static inline void phys_store_body(const PhysSolverBody *s, const PhysStep *step, PhysBody *b)
{
	const float limit = step->still_speed * step->still_speed;
	uint32_t i;

	if (s->asleep)
		return;
	b->still = pv_dot(s->v, s->v) < limit && pv_dot(s->w, s->w) < limit ? b->still + step->dt : 0.0f;
	pv_store(b->position, pv_add(pv_load(b->position), s->dp));
	pv_store(b->velocity, s->v);
	pv_store(b->angular, s->w);
	for (i = 0; i < 4; i++)
		b->rotation[i] = s->rotation[i];
	b->flags &= ~(uint32_t)(PHYS_BODY_FRESH | PHYS_BODY_PLACED);
}

#endif
