#ifndef NUCLEUS_PHYSICS_FOUR_H
#define NUCLEUS_PHYSICS_FOUR_H

/*
 * The solver's loops for four contacts at once, one a lane. The four have no body in common that
 * moves, so none waits for another's velocities. Such a group is four constraints transposed, and
 * as large: groups go where the constraints were. Contacts that found no company, as those of a
 * slab everything lies on, stay as they are, four to a batch, and are solved one by one.
 *
 *   phys_window_start(), phys_window_add() for each constraint in order, phys_window_end() until it
 *   returns 0: the batches
 *   phys_warm_start_batches(), phys_solve_batches(), phys_bounce_batches() instead of the plain ones
 *   phys_batch_finish(), then phys_batch_impulse() of each point, for the next step
 */

#include "physics_solve.h"

/* a point of each of the four; 0 where a contact has fewer */
typedef struct PhysRowOfFour {
	PhysF4 ra[3], separation;
	PhysF4 rb[3], mass;
	PhysF4 tangent_mass, approach, most, impulse;	/* as PHYS_ROW_*; phys_batch_finish(): points' impulses */
	PhysF4 along[2], id, rolling;
} PhysRowOfFour;

typedef struct PhysFour {
	uint32_t contact[4];		/* PHYS_FOUR set */
	uint16_t body[4][2];		/* a, b */
	PhysF4 friction, restitution;
	PhysF4 n[3], rate;
	PhysF4 t1[3], scale;
	PhysF4 t2[3], soft;
	PhysRowOfFour rows[PHYS_POINTS_MAX];
} PhysFour;

#define PHYS_FOUR		0x80000000u

typedef union PhysBatch {
	PhysFour four;				/* if one[0].contact has PHYS_FOUR */
	PhysConstraint one[4];		/* contact 0: none */
} PhysBatch;

PHYS_STATIC_ASSERT(sizeof(PhysFour) == 4 * sizeof(PhysConstraint), "groups go where the constraints were");

static inline uint32_t phys_is_four(const PhysBatch *b)
{
	return b->one[0].contact & PHYS_FOUR;
}

/* finds the groups: puts each contact with others that share no moving body with it, of as many
 * points if there are any */
#define PHYS_WINDOW		16		/* groups being filled */

typedef struct PhysWindow {
	PhysBatch *open;			/* [PHYS_WINDOW + 1]; the last: those without company */
	uint16_t *in;				/* [bodies]: a bit for each group a moving body is in, all 0 at the start */
	uint8_t held[PHYS_WINDOW + 1];
	uint8_t points[PHYS_WINDOW];	/* the most of its contacts */
	uint32_t used;				/* a bit for each group with something in it */
	uint32_t with[PHYS_POINTS_MAX + 1];	/* ... whose most points are so many */
	uint32_t oldest;
} PhysWindow;

static inline void phys_window_start(PhysWindow *w, PhysBatch *open, uint16_t *in, uint32_t bodies)
{
	uint32_t i;

	w->open = open;
	w->in = in;
	for (i = 0; i < bodies; i++)
		in[i] = 0;
	for (i = 0; i <= PHYS_WINDOW; i++)
		w->held[i] = 0;
	for (i = 0; i <= PHYS_POINTS_MAX; i++)
		w->with[i] = 0;
	w->used = w->oldest = 0;
}

/* 0 in the points it does not have */
static inline void phys_copy_constraint(const PhysConstraint *from, PhysConstraint *to)
{
	const PhysF4Memory *f = (const PhysF4Memory *)from;
	PhysF4Memory *t = (PhysF4Memory *)to;
	const int points = (int)phys_points(from);
	const PhysI4 count = { points, points, points, points };
	int k;

	t[0] = f[0];
	t[1] = f[1];
	t[2] = f[2];
	t[3] = f[3];
	for (k = 0; k < PHYS_POINTS_MAX; k++) {
		const PhysI4 has = phys_above_int(count, (PhysI4){ k, k, k, k });

		f += 4;
		t += 4;
		t[0] = (PhysF4)((PhysI4)f[0] & has);
		t[1] = (PhysF4)((PhysI4)f[1] & has);
		t[2] = (PhysF4)((PhysI4)f[2] & has);
		t[3] = (PhysF4)((PhysI4)f[3] & has);
	}
}

/* the same, where it is seldom done */
static PHYS_APART void phys_move_constraint(const PhysConstraint *from, PhysConstraint *to)
{
	phys_copy_constraint(from, to);
}

static inline void phys_make_four(const PhysConstraint *c, PhysFour *f)
{
	const PhysF4Memory *from = (const PhysF4Memory *)c;
	PhysF4Memory *to = (PhysF4Memory *)f;
	const uint32_t step = sizeof(PhysConstraint) / 16;
	uint32_t i;

	for (i = 0; i < step; i++, from++, to += 4) {
		PhysF4 t[4];

		pf4_transpose4(from[0], from[step], from[2 * step], from[3 * step], t);
		to[0] = t[i == 0];			/* contact before the bodies */
		to[1] = t[i != 0];
		to[2] = t[2];
		to[3] = t[3];
	}
	for (i = 0; i < 4; i++)
		f->contact[i] |= PHYS_FOUR;
}

/* empties a group: into out if full (returns 1), else among those without company, which may fill
 * their batch and go out (1) */
static PHYS_APART uint32_t phys_window_close(PhysWindow *w, uint32_t g, PhysBatch *out)
{
	PhysBatch *b = &w->open[g], *rest = &w->open[PHYS_WINDOW];
	const uint32_t held = w->held[g], bit = 1u << g;
	uint32_t i, k, full = 0;

	for (i = 0; i < held; i++) {
		w->in[b->one[i].a] &= (uint16_t)~bit;
		w->in[b->one[i].b] &= (uint16_t)~bit;
	}
	w->used &= ~bit;
	w->with[w->points[g]] &= ~bit;
	w->held[g] = 0;
	if (held == 4) {
		phys_make_four(b->one, &out->four);
		return 1;
	}
	for (i = 0; i < held; i++) {
		phys_move_constraint(&b->one[i], &rest->one[w->held[PHYS_WINDOW]]);
		if (++w->held[PHYS_WINDOW] == 4) {
			for (k = 0; k < 4; k++)
				phys_move_constraint(&rest->one[k], &out->one[k]);
			w->held[PHYS_WINDOW] = 0;
			full = 1;
		}
	}
	return full;
}

/* the first group of some, a bit each and not 0 */
static inline uint32_t phys_first_group(uint32_t some)
{
	return 31 - (uint32_t)__builtin_clz(some & (0u - some));
}

/* returns whether it filled out. out may lie over the constraints added so far, c among them */
static inline uint32_t phys_window_add(PhysWindow *w, const PhysConstraint *c, const PhysSolverBody *bodies, PhysBatch *out)
{
	const uint32_t points = phys_points(c), a = c->a, b = c->b, all = (1u << PHYS_WINDOW) - 1;
	const uint32_t free = w->used & ~((uint32_t)w->in[a] | w->in[b]), alike = free & w->with[points], empty = all & ~w->used;
	PhysConstraint own;
	uint32_t g, bit, filled = 0;

	if (alike) {
		g = phys_first_group(alike);
	} else if (empty) {
		g = phys_first_group(empty);
		w->points[g] = 0;
	} else if (free) {
		g = phys_first_group(free);
	} else {
		g = w->oldest;
		w->oldest = (g + 1) % PHYS_WINDOW;
		phys_move_constraint(c, &own);
		c = &own;
		filled = phys_window_close(w, g, out);
		w->points[g] = 0;
	}
	bit = 1u << g;
	phys_copy_constraint(c, &w->open[g].one[w->held[g]++]);
	if (points > w->points[g]) {
		w->with[w->points[g]] &= ~bit;
		w->with[points] |= bit;
		w->points[g] = (uint8_t)points;
	}
	w->used |= bit;
	/* what does not move may be in all four */
	if (bodies[a].has[PHYS_HAS_INV_MASS] > 0.0f)
		w->in[a] |= (uint16_t)bit;
	if (bodies[b].has[PHYS_HAS_INV_MASS] > 0.0f)
		w->in[b] |= (uint16_t)bit;
	return w->held[g] == 4 ? phys_window_close(w, g, out) : filled;
}

/* the rest, a batch a call; returns 0 if there was none */
static inline uint32_t phys_window_end(PhysWindow *w, PhysBatch *out)
{
	const PhysBatch *rest = &w->open[PHYS_WINDOW];
	uint32_t i, k;

	while (w->used)
		if (phys_window_close(w, phys_first_group(w->used), out))
			return 1;
	if (!w->held[PHYS_WINDOW])
		return 0;
	for (i = 0; i < 4; i++) {
		if (i < w->held[PHYS_WINDOW]) {
			phys_move_constraint(&rest->one[i], &out->one[i]);
		} else {
			for (k = 0; k < sizeof(PhysConstraint) / 16; k++)
				((PhysF4Memory *)&out->one[i])[k] = pf4(0.0f);
		}
	}
	w->held[PHYS_WINDOW] = 0;
	return 1;
}

/* x y z of the four, a vector each */
typedef struct PhysV4 {
	PhysF4 x, y, z;
} PhysV4;

static inline PhysV4 pv4_load(const PhysF4 *v)
{
	return (PhysV4){ v[0], v[1], v[2] };
}

static inline PhysV4 pv4_gather(PhysF4 a, PhysF4 b, PhysF4 c, PhysF4 d)
{
	const PhysF4 ab = pf4_shuffle(a, b, 0, 4, 1, 5), cd = pf4_shuffle(c, d, 0, 4, 1, 5);
	const PhysF4 ab2 = pf4_shuffle(a, b, 2, 6, 2, 6), cd2 = pf4_shuffle(c, d, 2, 6, 2, 6);

	return (PhysV4){ pf4_shuffle(ab, cd, 0, 1, 4, 5), pf4_shuffle(ab, cd, 2, 3, 6, 7), pf4_shuffle(ab2, cd2, 0, 1, 4, 5) };
}

static inline void pv4_scatter(PhysV4 v, PhysF4 *a, PhysF4 *b, PhysF4 *c, PhysF4 *d)
{
	PhysF4 t[4];

	pf4_transpose4(v.x, v.y, v.z, pf4(0.0f), t);
	*a = t[0];
	*b = t[1];
	*c = t[2];
	*d = t[3];
}

static inline PhysF4 pv4_dot(PhysV4 a, PhysV4 b)
{
	return pf4_madd(a.z, b.z, pf4_madd(a.y, b.y, a.x * b.x));
}

/* a * s + b, b - a * s */
static inline PhysV4 pv4_madd(PhysV4 a, PhysF4 s, PhysV4 b)
{
	return (PhysV4){ pf4_madd(a.x, s, b.x), pf4_madd(a.y, s, b.y), pf4_madd(a.z, s, b.z) };
}

static inline PhysV4 pv4_nmsub(PhysV4 a, PhysF4 s, PhysV4 b)
{
	return (PhysV4){ pf4_nmsub(a.x, s, b.x), pf4_nmsub(a.y, s, b.y), pf4_nmsub(a.z, s, b.z) };
}

/* a cross b */
static inline PhysV4 pv4_cross(PhysV4 a, PhysV4 b)
{
	return (PhysV4){ pf4_nmsub(a.z, b.y, a.y * b.z), pf4_nmsub(a.x, b.z, a.z * b.x), pf4_nmsub(a.y, b.x, a.x * b.y) };
}

/* phys_relative() */
static inline PhysV4 pv4_relative(PhysV4 va, PhysV4 wa, PhysV4 vb, PhysV4 wb, PhysV4 ra, PhysV4 rb)
{
	return (PhysV4){
		pf4_nmsub(wb.z, rb.y, pf4_madd(wb.y, rb.z, vb.x)) - pf4_nmsub(wa.z, ra.y, pf4_madd(wa.y, ra.z, va.x)),
		pf4_nmsub(wb.x, rb.z, pf4_madd(wb.z, rb.x, vb.y)) - pf4_nmsub(wa.x, ra.z, pf4_madd(wa.z, ra.x, va.y)),
		pf4_nmsub(wb.y, rb.x, pf4_madd(wb.x, rb.y, vb.z)) - pf4_nmsub(wa.y, ra.x, pf4_madd(wa.x, ra.y, va.z)),
	};
}

/* one side's four bodies */
typedef struct PhysSide {
	PhysSolverBody *body[4];
	PhysV4 v, w;
	PhysF4 inv_mass;
	PhysF4 xx, xy, xz, yy, yz, zz;		/* the inverse inertia: symmetric */
} PhysSide;

static inline void phys_side_load(PhysSide *s, const PhysFour *f, uint32_t which, PhysSolverBody *bodies)
{
	PhysSolverBody *a = &bodies[f->body[0][which]], *b = &bodies[f->body[1][which]];
	PhysSolverBody *c = &bodies[f->body[2][which]], *d = &bodies[f->body[3][which]];
	const PhysV4 x = pv4_gather(a->inertia[0], b->inertia[0], c->inertia[0], d->inertia[0]);
	const PhysV4 y = pv4_gather(a->inertia[1], b->inertia[1], c->inertia[1], d->inertia[1]);
	const PhysV4 z = pv4_gather(a->inertia[2], b->inertia[2], c->inertia[2], d->inertia[2]);

	s->body[0] = a;
	s->body[1] = b;
	s->body[2] = c;
	s->body[3] = d;
	s->v = pv4_gather(a->v, b->v, c->v, d->v);
	s->w = pv4_gather(a->w, b->w, c->w, d->w);
	s->inv_mass = pv4_gather(a->has, b->has, c->has, d->has).x;	/* PHYS_HAS_INV_MASS */
	s->xx = x.x;
	s->xy = x.y;
	s->xz = x.z;
	s->yy = y.y;
	s->yz = y.z;
	s->zz = z.z;
}

/* a body in more than one lane does not move: it gets back what it had */
static inline void phys_side_store(const PhysSide *s)
{
	pv4_scatter(s->v, &s->body[0]->v, &s->body[1]->v, &s->body[2]->v, &s->body[3]->v);
	pv4_scatter(s->w, &s->body[0]->w, &s->body[1]->w, &s->body[2]->w, &s->body[3]->w);
}

/* the inverse inertia times v */
static inline PhysV4 phys_side_turn(const PhysSide *s, PhysV4 v)
{
	return (PhysV4){ pf4_madd(s->xz, v.z, pf4_madd(s->xy, v.y, s->xx * v.x)),
					 pf4_madd(s->yz, v.z, pf4_madd(s->yy, v.y, s->xy * v.x)),
					 pf4_madd(s->zz, v.z, pf4_madd(s->yz, v.y, s->xz * v.x)) };
}

/* the impulse p, on b at rb and against a at ra */
static inline void phys_push_four(PhysSide *a, PhysSide *b, PhysV4 ra, PhysV4 rb, PhysV4 p)
{
	const PhysV4 ta = phys_side_turn(a, pv4_cross(ra, p)), tb = phys_side_turn(b, pv4_cross(rb, p));

	a->v = pv4_nmsub(p, a->inv_mass, a->v);
	b->v = pv4_madd(p, b->inv_mass, b->v);
	a->w = (PhysV4){ a->w.x - ta.x, a->w.y - ta.y, a->w.z - ta.z };
	b->w = (PhysV4){ b->w.x + tb.x, b->w.y + tb.y, b->w.z + tb.z };
}

/* the most points a contact of it has */
static inline uint32_t phys_four_points(const PhysFour *f)
{
	uint32_t i, most = 0;

	for (i = 0; i < 4; i++)
		most = (f->contact[i] & 7) > most ? f->contact[i] & 7 : most;
	return most;
}

static inline void phys_warm_start_four(const PhysFour *f, PhysSolverBody *bodies)
{
	const PhysV4 n = pv4_load(f->n), t1 = pv4_load(f->t1), t2 = pv4_load(f->t2);
	const PhysF4 zero = pf4(0.0f);
	const PhysV4 none = { zero, zero, zero };
	const uint32_t points = phys_four_points(f);
	PhysV4 sum = none, turn_a = none, turn_b = none, ta, tb;
	PhysSide a, b;
	uint32_t k;

	phys_side_load(&a, f, 0, bodies);
	phys_side_load(&b, f, 1, bodies);
	for (k = 0; k < points; k++) {
		const PhysRowOfFour *r = &f->rows[k];
		const PhysV4 with_n = { n.x * r->impulse, n.y * r->impulse, n.z * r->impulse };
		const PhysV4 p = pv4_madd(t2, r->along[1], pv4_madd(t1, r->along[0], with_n));
		const PhysV4 pa = pv4_cross(pv4_load(r->ra), p), pb = pv4_cross(pv4_load(r->rb), p);

		sum = (PhysV4){ sum.x + p.x, sum.y + p.y, sum.z + p.z };
		turn_a = (PhysV4){ turn_a.x + pa.x, turn_a.y + pa.y, turn_a.z + pa.z };
		turn_b = (PhysV4){ turn_b.x + pb.x, turn_b.y + pb.y, turn_b.z + pb.z };
	}
	ta = phys_side_turn(&a, turn_a);
	tb = phys_side_turn(&b, turn_b);
	a.v = pv4_nmsub(sum, a.inv_mass, a.v);
	b.v = pv4_madd(sum, b.inv_mass, b.v);
	a.w = (PhysV4){ a.w.x - ta.x, a.w.y - ta.y, a.w.z - ta.z };
	b.w = (PhysV4){ b.w.x + tb.x, b.w.y + tb.y, b.w.z + tb.z };
	phys_side_store(&a);
	phys_side_store(&b);
}

/* phys_roll() for those of the four that have such friction; after the rest, on the bodies: few do,
 * and the others' loops keep theirs in registers */
static PHYS_APART void phys_roll_four(const PhysFour *f, PhysSolverBody *bodies)
{
	uint32_t i, k;

	for (i = 0; i < 4; i++) {
		const float rolling = f->rows[0].rolling[i];
		float sum = 0.0f;

		if (rolling <= 0.0f)
			continue;
		for (k = 0; k < (f->contact[i] & 7); k++)
			sum += f->rows[k].impulse[i];
		phys_roll(&bodies[f->body[i][0]], &bodies[f->body[i][1]], pf4(sum * rolling));
	}
}

/* as phys_solve() */
static inline void phys_solve_four(PhysFour *f, PhysSolverBody *bodies, float h, int push)
{
	const PhysF4 inv_h = pf4(1.0f / h), none = pf4(0.0f), one = pf4(1.0f), fastest = pf4(-PHYS_PUSH_SPEED);
	const PhysV4 n = pv4_load(f->n), t1 = pv4_load(f->t1), t2 = pv4_load(f->t2);
	const PhysF4 friction = f->friction, rate = push ? f->rate : none, scale = push ? f->scale : one, soft = push ? f->soft : none;
	const uint32_t points = phys_four_points(f);
	PhysV4 pa, qa, pb, qb;		/* moved and turned since the step began */
	PhysSide a, b;
	uint32_t k;

	phys_side_load(&a, f, 0, bodies);
	phys_side_load(&b, f, 1, bodies);
	pa = pv4_gather(a.body[0]->dp, a.body[1]->dp, a.body[2]->dp, a.body[3]->dp);
	qa = pv4_gather(a.body[0]->dr, a.body[1]->dr, a.body[2]->dr, a.body[3]->dr);
	pb = pv4_gather(b.body[0]->dp, b.body[1]->dp, b.body[2]->dp, b.body[3]->dp);
	qb = pv4_gather(b.body[0]->dr, b.body[1]->dr, b.body[2]->dr, b.body[3]->dr);

	/* friction first, the normal last: not to sink in matters more */
	for (k = 0; k < points; k++) {
		PhysRowOfFour *r = &f->rows[k];
		const PhysV4 ra = pv4_load(r->ra), rb = pv4_load(r->rb), dv = pv4_relative(a.v, a.w, b.v, b.w, ra, rb);
		const PhysF4 was1 = r->along[0], was2 = r->along[1], limit = friction * r->impulse;
		const PhysF4 to1 = pf4_nmsub(pv4_dot(dv, t1), r->tangent_mass, was1), to2 = pf4_nmsub(pv4_dot(dv, t2), r->tangent_mass, was2);
		const PhysF4 ll = pf4_madd(to1, to1, to2 * to2);
		const PhysF4 part = pf4_select(one, limit * pf4_rsqrt(pf4_max(ll, pf4(1e-30f))), pf4_above(ll, limit * limit));
		const PhysF4 now1 = to1 * part, now2 = to2 * part, d1 = now1 - was1, d2 = now2 - was2;

		r->along[0] = now1;
		r->along[1] = now2;
		phys_push_four(&a, &b, ra, rb, (PhysV4){ pf4_madd(t2.x, d2, t1.x * d1), pf4_madd(t2.y, d2, t1.y * d1), pf4_madd(t2.z, d2, t1.z * d1) });
	}
	for (k = 0; k < points; k++) {
		PhysRowOfFour *r = &f->rows[k];
		const PhysV4 ra = pv4_load(r->ra), rb = pv4_load(r->rb);
		/* the normal velocity, and where the point is now */
		const PhysF4 vn = pv4_dot(pv4_relative(a.v, a.w, b.v, b.w, ra, rb), n);
		const PhysF4 s = r->separation + pv4_dot(pv4_relative(pa, qa, pb, qb, ra, rb), n), was = r->impulse;
		const PhysI4 open = pf4_above(s, none);
		/* it may close a gap, no more */
		const PhysF4 bias = pf4_select(pf4_max(rate * s, fastest), s * inv_h, open);
		const PhysF4 change = pf4_madd(r->mass * pf4_select(scale, one, open), vn + bias, pf4_select(soft, none, open) * was);
		const PhysF4 now = pf4_max(was - change, none), d = now - was;

		r->impulse = now;
		r->most = pf4_max(r->most, now);
		phys_push_four(&a, &b, ra, rb, (PhysV4){ n.x * d, n.y * d, n.z * d });
	}
	phys_side_store(&a);
	phys_side_store(&b);
	if (push && __builtin_expect(phys_bits(pf4_above(f->rows[0].rolling, none)) != 0, 0))
		phys_roll_four(f, bodies);
}

/* as phys_bounce() */
static PHYS_APART void phys_bounce_four(PhysFour *f, PhysSolverBody *bodies)
{
	const PhysF4 none = pf4(0.0f);
	const PhysI4 bounces = pf4_above(f->restitution, none);
	const PhysV4 n = pv4_load(f->n);
	const uint32_t points = phys_four_points(f);
	PhysSide a, b;
	uint32_t k;

	if (!phys_bits(bounces))
		return;
	phys_side_load(&a, f, 0, bodies);
	phys_side_load(&b, f, 1, bodies);
	for (k = 0; k < points; k++) {
		PhysRowOfFour *r = &f->rows[k];
		const PhysV4 ra = pv4_load(r->ra), rb = pv4_load(r->rb);
		const PhysI4 these = bounces & ~pf4_above(r->approach, pf4(-PHYS_BOUNCE_SPEED)) & pf4_above(r->most, none);
		const PhysF4 vn = pv4_dot(pv4_relative(a.v, a.w, b.v, b.w, ra, rb), n), was = r->impulse;
		const PhysF4 now = pf4_select(was, pf4_max(pf4_nmsub(r->mass, pf4_madd(f->restitution, r->approach, vn), was), none), these);
		const PhysF4 d = now - was;

		r->impulse = now;
		phys_push_four(&a, &b, ra, rb, (PhysV4){ n.x * d, n.y * d, n.z * d });
	}
	phys_side_store(&a);
	phys_side_store(&b);
}

static inline void phys_warm_start_batches(const PhysBatch *b, uint32_t count, PhysSolverBody *bodies)
{
	for (; count; count--, b++) {
		if (phys_is_four(b))
			phys_warm_start_four(&b->four, bodies);
		else
			phys_warm_start(b->one, 4, bodies);
	}
}

static inline void phys_solve_batches(PhysBatch *b, uint32_t count, PhysSolverBody *bodies, float h, int push)
{
	for (; count; count--, b++) {
		if (phys_is_four(b))
			phys_solve_four(&b->four, bodies, h, push);
		else
			phys_solve(b->one, 4, bodies, h, push);
	}
}

static inline void phys_bounce_batches(PhysBatch *b, uint32_t count, PhysSolverBody *bodies)
{
	for (; count; count--, b++) {
		if (phys_is_four(b))
			phys_bounce_four(&b->four, bodies);
		else
			phys_bounce(b->one, 4, bodies);
	}
}

/* the numbers of points (float's bits), those found ahead that pushed told apart. most: their impulses */
static inline PhysF4 phys_reached(PhysF4 id, PhysF4 most)
{
	const PhysI4 ahead = { PHYS_ID_AHEAD, PHYS_ID_AHEAD, PHYS_ID_AHEAD, PHYS_ID_AHEAD };
	const PhysI4 reached = { PHYS_ID_REACHED, PHYS_ID_REACHED, PHYS_ID_REACHED, PHYS_ID_REACHED };

	return pf4_select(id, (PhysF4)reached, phys_same((PhysI4)id, ahead) & pf4_above(most, pf4(0.0f)));
}

/* after the last pass: a point's id and impulses together, as in PhysPoint */
static inline void phys_batch_finish(PhysBatch *b)
{
	uint32_t i, k;

	if (phys_is_four(b)) {
		const uint32_t points = phys_four_points(&b->four);

		for (k = 0; k < points; k++) {
			PhysRowOfFour *r = &b->four.rows[k];
			PhysF4 t[4];

			r->id = phys_reached(r->id, r->most);
			pf4_transpose4(r->id, r->impulse, r->along[0], r->along[1], t);
			r->tangent_mass = t[0];
			r->approach = t[1];
			r->most = t[2];
			r->impulse = t[3];
		}
	} else {
		for (i = 0; i < 4; i++)
			for (k = 0; k < phys_points(&b->one[i]); k++) {
				PhysRow *r = &b->one[i].rows[k];

				const PhysF4 id = phys_reached(pf4_lane(r->tangent, 2), pf4_lane(r->has, PHYS_ROW_MOST));

				r->has = pf4_shuffle(pf4_shuffle(id, r->has, 2, 7, 2, 7), r->tangent, 0, 1, 4, 5);
			}
	}
}

/* contact i of the four: its place and number of points, as PhysConstraint::contact; 0: none */
static inline uint32_t phys_batch_contact(const PhysBatch *b, uint32_t i)
{
	return phys_is_four(b) ? b->four.contact[i] & ~PHYS_FOUR : b->one[i].contact;
}

/* after phys_batch_finish(): what goes to PhysPoint::id and after it, 16 bytes */
static inline const PhysF4 *phys_batch_impulse(const PhysBatch *b, uint32_t i, uint32_t point)
{
	return phys_is_four(b) ? &b->four.rows[point].tangent_mass + i : &b->one[i].rows[point].has;
}

#endif
