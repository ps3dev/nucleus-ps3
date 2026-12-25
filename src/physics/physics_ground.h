#ifndef NUCLEUS_PHYSICS_GROUND_H
#define NUCLEUS_PHYSICS_GROUND_H

/*
 * Contacts with a landscape: a grid of heights, solid from there down (nucleus/height_field.hpp has
 * how its squares are split into triangles). Only the heights under a body are looked at.
 *
 * What may touch is found feature by feature: the body's corners on the triangles, the grid's
 * points in the body's faces, edges across edges; each with the normal it would have alone. A pair
 * has one normal, so theirs are mixed, the deeper the more: in a valley it points up between the
 * slopes. The points' separations are then taken along it.
 */

#include "physics_math.h"
#include "physics_pairs.h"
#include "physics_types.h"

/* heights along a side of what is looked at, at most: under larger bodies only some of the grid's */
#define PHYS_GROUND_SIDE	16

/* the heights under a body */
typedef struct PhysGround {
	const float *at;		/* point (i, k): at[k * pitch + i * stride] */
	uint32_t pitch, stride;
	uint32_t step;			/* from one to the next, in the field's points */
	uint32_t ix, iz;		/* the first point, in the field */
	int32_t nx, nz;			/* points, 2 to PHYS_GROUND_SIDE */
	float x, y, z;			/* where the first one is; the heights count from y */
	float spacing, inv;		/* between these points; 1 / spacing */
	float top;				/* the highest of them, once phys_ground_body() looked */
} PhysGround;

/* The part of field under the body, without at, pitch and stride: whoever has the heights at hand sets
 * them. 0: none of it is. */
static PHYS_APART int phys_ground_under(const PhysBody *field, const PhysBody *b, PhysGround *g)
{
	const float inv = 1.0f / field->size[0];
	const int32_t w = (int32_t)(field->points & 0xffff) - 1, d = (int32_t)(field->points >> 16) - 1;	/* squares */
	PhysBounds bounds;
	float x0, x1, z0, z1;
	int32_t ix, iz, ex, ez, step = 1;

	phys_bounds(b, &bounds);
	x0 = (bounds.min[0] - field->position[0]) * inv;
	x1 = (bounds.max[0] - field->position[0]) * inv;
	z0 = (bounds.min[2] - field->position[2]) * inv;
	z1 = (bounds.max[2] - field->position[2]) * inv;
	if (!(x1 >= 0.0f && z1 >= 0.0f && x0 <= (float)w && z0 <= (float)d))
		return 0;
	ix = (int32_t)pf_max(x0, 0.0f);
	iz = (int32_t)pf_max(z0, 0.0f);
	ex = (int32_t)pf_min(x1, (float)(w - 1)) + 1;
	ez = (int32_t)pf_min(z1, (float)(d - 1)) + 1;
	ix = ix < ex ? ix : ex - 1;
	iz = iz < ez ? iz : ez - 1;
	while ((ex - ix) / step >= PHYS_GROUND_SIDE || (ez - iz) / step >= PHYS_GROUND_SIDE)
		step *= 2;
	g->nx = (ex - ix) / step + 1;
	g->nz = (ez - iz) / step + 1;
	if (g->nx < 2 || g->nz < 2)		/* long and thin, and much larger than the squares */
		return 0;
	g->at = 0;
	g->pitch = g->stride = 0;
	g->step = (uint32_t)step;
	g->ix = (uint32_t)ix;
	g->iz = (uint32_t)iz;
	g->x = field->position[0] + (float)ix * field->size[0];
	g->y = field->position[1];
	g->z = field->position[2] + (float)iz * field->size[0];
	g->spacing = field->size[0] * (float)step;
	g->inv = 1.0f / g->spacing;
	return 1;
}

/* which of the two is the ground: 0: a, 1: b, -1: neither */
static inline int phys_ground_which(const PhysBody *a, const PhysBody *b)
{
	return a->shape == PHYS_GROUND ? 0 : b->shape == PHYS_GROUND ? 1 : -1;
}

/* where the field's heights can be read in place */
static inline const float *phys_ground_heights(const PhysBody *field)
{
	return (const float *)(uintptr_t)field->heights;
}

static inline int phys_ground_here(const PhysBody *field, const PhysBody *b, PhysGround *g)
{
	const uint32_t row = field->points & 0xffff;

	if (!phys_ground_under(field, b, g))
		return 0;
	g->at = phys_ground_heights(field) + g->iz * row + g->ix;
	g->pitch = row * g->step;
	g->stride = g->step;
	return 1;
}

static inline float phys_ground_at(const PhysGround *g, int32_t i, int32_t k)
{
	return g->y + g->at[(uint32_t)k * g->pitch + (uint32_t)i * g->stride];
}

static inline PhysV3 phys_ground_point(const PhysGround *g, int32_t i, int32_t k)
{
	return pv3(g->x + (float)i * g->spacing, phys_ground_at(g, i, k), g->z + (float)k * g->spacing);
}

/* the triangle of the square (i, k) that u, v (0 to 1 in the square) lies in: its unit normal, and
 * the ground's height there */
static PHYS_APART PhysV3 phys_ground_face(const PhysGround *g, int32_t i, int32_t k, int first, float u, float v, float *height)
{
	const float a = phys_ground_at(g, i, k), b = phys_ground_at(g, i + 1, k);
	const float c = phys_ground_at(g, i, k + 1), d = phys_ground_at(g, i + 1, k + 1);
	const float du = first ? b - a : d - c, dv = first ? c - a : d - b;
	const float x = -du * g->inv, z = -dv * g->inv, l = 1.0f / sqrtf(x * x + z * z + 1.0f);

	*height = first ? a + u * du + v * dv : d - (1.0f - u) * du - (1.0f - v) * dv;
	return pv3(x * l, l, z * l);
}

/* the square under x, z; 0: beside the ground */
static inline int phys_ground_square(const PhysGround *g, float x, float z, int32_t *i, int32_t *k, float *u, float *v)
{
	const float fx = (x - g->x) * g->inv, fz = (z - g->z) * g->inv;

	if (!(fx >= 0.0f && fz >= 0.0f && fx <= (float)(g->nx - 1) && fz <= (float)(g->nz - 1)))
		return 0;
	*i = (int32_t)fx;
	*k = (int32_t)fz;
	*i -= *i == g->nx - 1;
	*k -= *k == g->nz - 1;
	*u = fx - (float)*i;
	*v = fz - (float)*k;
	return 1;
}

/*---------------------------------------------------------------------------------------------*/

/* a place where the body may touch */
typedef struct PhysTouch {
	PhysV3 at;				/* on the body */
	float distance;			/* along normal */
	PhysV3 normal;			/* of this place alone, up from the ground */
	uint32_t id;
} PhysTouch;

#define PHYS_TOUCH_MAX	24

typedef struct PhysTouches {
	uint32_t count;
	PhysTouch t[PHYS_TOUCH_MAX];
} PhysTouches;

/* numbers of points: a corner's own, or these and where in the grid. The same place keeps its own
 * from step to step */
#define PHYS_ID_GRID	0x10000000u		/* a point of the grid */
#define PHYS_ID_EDGE	0x20000000u		/* a body's edge across one of the grid's */

/* full: the least deep makes room */
static PHYS_APART void phys_touch(PhysTouches *all, PhysV3 at, float distance, PhysV3 normal, uint32_t id)
{
	uint32_t i, k = all->count;

	if (k == PHYS_TOUCH_MAX) {
		for (i = 0; i < PHYS_TOUCH_MAX; i++)		/* corners stay: there are few */
			if (all->t[i].id >= PHYS_ID_GRID && (k == PHYS_TOUCH_MAX || all->t[i].distance > all->t[k].distance))
				k = i;
		if (k == PHYS_TOUCH_MAX || all->t[k].distance <= distance)
			return;
	} else {
		all->count++;
	}
	all->t[k].at = at;
	all->t[k].distance = distance;
	all->t[k].normal = normal;
	all->t[k].id = id;
}

/* whether the grid's point i, k lies above p, looked at along n: then nothing comes to p that way */
static PHYS_APART int phys_ground_hidden(const PhysGround *g, PhysV3 p, PhysV3 n, int32_t i, int32_t k)
{
	if (i < 0 || k < 0 || i >= g->nx || k >= g->nz)
		return 0;
	return pv_dot(pv_sub(phys_ground_point(g, i, k), p), n) > 1e-3f * g->spacing;
}

/* the same for a point of the grid and all its neighbours */
static PHYS_APART int phys_ground_point_hidden(const PhysGround *g, PhysV3 p, PhysV3 n, int32_t i, int32_t k)
{
	return phys_ground_hidden(g, p, n, i - 1, k) || phys_ground_hidden(g, p, n, i + 1, k) || phys_ground_hidden(g, p, n, i, k - 1) ||
		   phys_ground_hidden(g, p, n, i, k + 1) || phys_ground_hidden(g, p, n, i + 1, k - 1) ||
		   phys_ground_hidden(g, p, n, i - 1, k + 1);
}

/* The grid's edges that the line from p to q (seen from above) crosses. A line's edge number k:
 * those along z at x = i, along x at z = i, and the diagonals at x + z = i. */
typedef struct PhysCrossing {
	float t;				/* on the line, 0 to 1 */
	int32_t i, k;			/* the edge's first point ... */
	int32_t di, dk;			/* ... and from there to the second */
	uint32_t id;
} PhysCrossing;

#define PHYS_CROSSINGS_MAX	(4 * PHYS_GROUND_SIDE)

static PHYS_APART uint32_t phys_ground_crossings(const PhysGround *g, PhysV3 p, PhysV3 q, PhysCrossing *out)
{
	const float px = (p.x - g->x) * g->inv, pz = (p.z - g->z) * g->inv, qx = (q.x - g->x) * g->inv, qz = (q.z - g->z) * g->inv;
	const float from[3] = { px, pz, px + pz }, to[3] = { qx, qz, qx + qz };
	const int32_t last[3] = { g->nx - 1, g->nz - 1, g->nx + g->nz - 2 };
	uint32_t n = 0;
	int kind;

	for (kind = 0; kind < 3; kind++) {
		const float lo = pf_min(from[kind], to[kind]), hi = pf_max(from[kind], to[kind]);
		float inv;
		int32_t i = lo > 0.0f ? (int32_t)lo + 1 : 0;

		if (hi - lo < 1e-5f || (float)i >= hi)
			continue;
		inv = 1.0f / (to[kind] - from[kind]);
		for (; i <= last[kind] && (float)i < hi && n < PHYS_CROSSINGS_MAX; i++) {
			PhysCrossing *c = &out[n];
			const float t = ((float)i - from[kind]) * inv, x = px + t * (qx - px), z = pz + t * (qz - pz);

			if (!(x >= 0.0f && z >= 0.0f && x <= (float)last[0] && z <= (float)last[1]))
				continue;
			c->t = t;
			c->i = kind == 0 ? i : (int32_t)x;
			c->k = kind == 1 ? i : (int32_t)z;
			if (kind == 0) {
				c->k -= c->k == last[1];
				c->di = 0;
				c->dk = 1;
			} else if (kind == 1) {
				c->i -= c->i == last[0];
				c->di = 1;
				c->dk = 0;
			} else {
				/* from (i + 1, k) to (i, k + 1) */
				c->i = i - 1 - c->k;
				if (c->i + 1 > last[0] || c->k + 1 > last[1] || c->i < 0) {
					if (c->k == 0)
						continue;
					c->k--;
					c->i++;
					if (c->i + 1 > last[0] || c->i < 0)
						continue;
				}
				c->i++;
				c->di = -1;
				c->dk = 1;
			}
			c->id = PHYS_ID_EDGE | (uint32_t)kind << 26 |
					((kind == 0 ? g->ix : kind == 1 ? g->iz : g->ix + g->iz) + (uint32_t)i * g->step);
			n++;
		}
	}
	return n;
}

/* The line from p to q, the middle of something with this radius (0: an edge), against the grid's
 * edges. f, h: the normals of a box's faces beside its edge, or 0. */
static PHYS_APART void phys_ground_line(const PhysGround *g, PhysV3 p, PhysV3 q, float radius, const PhysV3 *f, const PhysV3 *h,
									uint32_t number, PhysTouches *all)
{
	PhysCrossing c[PHYS_CROSSINGS_MAX];
	const PhysV3 along = pv_sub(q, p);
	uint32_t i, n;

	if (pf_min(p.y, q.y) - radius - PHYS_MARGIN > g->top)
		return;
	n = phys_ground_crossings(g, p, q, c);

	for (i = 0; i < n; i++) {
		const PhysV3 a = phys_ground_point(g, c[i].i, c[i].k), b = phys_ground_point(g, c[i].i + c[i].di, c[i].k + c[i].dk);
		const PhysV3 edge = pv_sub(b, a);
		PhysV3 at = pv_madd(p, along, c[i].t);
		const float s = c[i].di ? (at.x - a.x) / edge.x : (at.z - a.z) / edge.z;
		const float gap = at.y - (a.y + s * edge.y);
		PhysV3 m = pv_cross(edge, along);
		float l = pv_dot(m, m), distance, to, on;

		if (l < 1e-12f)
			continue;
		/* where the two are nearest: from here along the line, and on the grid's edge */
		{
			const float aa = pv_dot(along, along), ab = pv_dot(along, edge), bb = pv_dot(edge, edge);

			to = c[i].t + gap * (ab * edge.y - bb * along.y) / l;
			on = s + gap * (aa * edge.y - ab * along.y) / l;
			if (to < -1e-3f || to > 1.001f || on < -1e-3f || on > 1.001f)
				continue;
			at = pv_madd(p, along, to);
		}
		l = (m.y < 0.0f ? -1.0f : 1.0f) / sqrtf(l);
		m = pv_scale(m, l);
		distance = gap * m.y - radius;
		/* the second: under something steep, but not near it */
		if (m.y < 0.05f || distance > PHYS_MARGIN || gap > 4.0f * (radius + PHYS_MARGIN))
			continue;
		if (f && (pv_dot(m, *f) > 0.01f || pv_dot(m, *h) > 0.01f))
			continue;		/* it goes in through one of the faces */
		/* the corners across, on both sides: (i + 1, k) and (i - 1, k + 1) of an edge along z ... */
		if (c[i].di == 0) {
			if (phys_ground_hidden(g, a, m, c[i].i + 1, c[i].k) || phys_ground_hidden(g, a, m, c[i].i - 1, c[i].k + 1))
				continue;
		} else if (c[i].dk == 0) {
			if (phys_ground_hidden(g, a, m, c[i].i, c[i].k + 1) || phys_ground_hidden(g, a, m, c[i].i + 1, c[i].k - 1))
				continue;
		} else if (phys_ground_hidden(g, a, m, c[i].i - 1, c[i].k) || phys_ground_hidden(g, a, m, c[i].i, c[i].k + 1)) {
			continue;
		}
		phys_touch(all, pv_madd(at, m, -radius), distance, m, c[i].id | number << 20);
	}
}

/*---------------------------------------------------------------------------------------------*/

/* the normals of all touches, mixed. 0: nothing touches */
static PHYS_APART int phys_touches_mix(const PhysTouches *all, PhysV3 *normal)
{
	PhysV3 n = pv3(0.0f, 0.0f, 0.0f);
	uint32_t i;

	if (!all->count)
		return 0;
	for (i = 0; i < all->count; i++)
		n = pv_madd(n, all->t[i].normal, PHYS_MARGIN + 1e-4f - all->t[i].distance);
	*normal = pv_scale(n, 1.0f / sqrtf(pv_dot(n, n)));	/* all of them point up */
	return 1;
}

/* A ball on the ground: adds where it touches. It lies on faces, or else on what is nearest: an edge
 * or a point. */
static PHYS_APART void phys_ground_ball(const PhysGround *g, PhysV3 c, float radius, uint32_t id, PhysTouches *out)
{
	const float reach = radius + PHYS_MARGIN;
	const float x = (c.x - g->x) * g->inv, z = (c.z - g->z) * g->inv, r = reach * g->inv;
	const int32_t i0 = (int32_t)pf_max(x - r, 0.0f), k0 = (int32_t)pf_max(z - r, 0.0f);
	const int32_t i1 = (int32_t)pf_min(x + r, (float)(g->nx - 2)), k1 = (int32_t)pf_min(z + r, (float)(g->nz - 2));
	PhysTouches all;
	PhysV3 n = pv3(0.0f, 1.0f, 0.0f), near = c;
	float u, v, height, least = reach, square = reach * reach, alike = 1.0f;
	int32_t i, k;

	all.count = 0;
	if (x + r < 0.0f || z + r < 0.0f)
		return;
	if (phys_ground_square(g, c.x, c.z, &i, &k, &u, &v)) {
		n = phys_ground_face(g, i, k, u + v <= 1.0f, u, v, &height);
		if (c.y <= height) {		/* its middle is in the ground: out of the triangle above it */
			phys_touch(out, pv_madd(c, n, -radius), (c.y - height) * n.y - radius, n, id);
			return;
		}
	}
	for (k = k0; k <= k1; k++)
		for (i = i0; i <= i1; i++) {
			const float a = phys_ground_at(g, i, k), b = phys_ground_at(g, i + 1, k);
			const float e = phys_ground_at(g, i, k + 1), d = phys_ground_at(g, i + 1, k + 1);
			int first, edge;

			if (c.y - reach > pf_max(pf_max(a, b), pf_max(e, d)))
				continue;
			for (first = 0; first < 2; first++) {
				const PhysV3 m = phys_ground_face(g, i, k, first, x - (float)i, z - (float)k, &height);
				const float distance = (c.y - height) * m.y;
				const float fu = x - (float)i - m.x * distance * g->inv, fv = z - (float)k - m.z * distance * g->inv;

				if (distance < 0.0f || distance > reach ||
					!(first ? fu >= 0.0f && fv >= 0.0f && fu + fv <= 1.0f : fu <= 1.0f && fv <= 1.0f && fu + fv >= 1.0f))
					continue;
				least = pf_min(least, distance);
				phys_touch(&all, pv_madd(c, m, -radius), distance - radius, m, id + 4 * all.count);
			}
			/* the edges from its first corner, its diagonal, and at the end the last ones */
			for (edge = 0; edge < 5; edge++) {
				static const int8_t ends[5][4] = { { 0, 0, 1, 0 }, { 0, 0, 0, 1 }, { 1, 0, 0, 1 }, { 1, 0, 1, 1 }, { 0, 1, 1, 1 } };
				PhysV3 p, along, to;
				float t, dd;

				if ((edge == 3 && i != i1) || (edge == 4 && k != k1))
					continue;
				if (edge == 2 && a + d >= b + e)
					continue;		/* a hollow: never nearest */
				p = phys_ground_point(g, i + ends[edge][0], k + ends[edge][1]);
				along = pv_sub(phys_ground_point(g, i + ends[edge][2], k + ends[edge][3]), p);
				t = pf_clamp(pv_dot(pv_sub(c, p), along) / pv_dot(along, along), 0.0f, 1.0f);
				p = pv_madd(p, along, t);
				to = pv_sub(c, p);
				dd = pv_dot(to, to);
				if (dd < square) {
					square = dd;
					near = to;
				}
			}
		}
	if (square < reach * reach && square > 1e-10f) {
		const float distance = sqrtf(square);

		/* on a face the edges are farther, or as near when it is right over one. From the side,
		 * at the end of the ground, nothing is touched */
		if (distance < least - 1e-3f * radius && near.y > 0.05f * distance)
			phys_touch(&all, pv_madd(c, near, -radius / distance), distance - radius, pv_scale(near, 1.0f / distance),
					   id + 4 * all.count);
	}
	/* on a slight hollow: one point, so that it rolls on. Between slopes all of them hold it */
	if (!phys_touches_mix(&all, &n))
		return;
	for (i = 0, least = reach; i < (int32_t)all.count; i++) {
		const float same = pv_dot(n, all.t[i].normal);

		alike = pf_min(alike, same);
		least = pf_min(least, all.t[i].distance / pf_max(same, 0.25f));
	}
	if (alike > 0.97f) {
		phys_touch(out, pv_madd(c, n, -radius), least, n, id);
		return;
	}
	for (i = 0; i < (int32_t)all.count; i++)
		phys_touch(out, all.t[i].at, all.t[i].distance, all.t[i].normal, all.t[i].id);
}

static PHYS_APART void phys_put_touch(PhysManifold *m, const PhysTouch *t, PhysV3 n)
{
	PhysPoint *p = &m->points[m->count++];

	pv_store(p->position, pv_madd(t->at, n, -0.5f * t->distance));
	p->separation = t->distance;
	p->id = t->id;
	p->normal_impulse = 0.0f;
	p->tangent_impulse[0] = p->tangent_impulse[1] = 0.0f;
}

/* how much a place counts where four are picked: one in the air must not take the place of one that
 * carries */
static inline float phys_touch_weight(const PhysTouch *t)
{
	const float w = pf_clamp(1.0f - t->distance * (1.0f / PHYS_MARGIN), 0.0f, 1.0f);

	return w * w;
}

/* the contact: of the touches the deepest, the farthest from it, and the farthest on either side of
 * the line between these */
static PHYS_APART void phys_ground_contact(PhysTouches *all, PhysManifold *m)
{
	const uint32_t count = all->count;
	uint32_t i, pick[4] = { 0, 0, 0, 0 };
	float best = 1e30f, most = 1e-6f, left, right;
	PhysV3 n, from, side;

	if (!phys_touches_mix(all, &n))
		return;
	pv_store(m->normal, n);
	for (i = 0; i < count; i++)
		all->t[i].distance /= pf_max(pv_dot(n, all->t[i].normal), 0.25f);
	for (i = 0; i < count; i++) {
		/* corners first where it is all the same: they stay the same ones while the body slides */
		const float d = all->t[i].distance + (all->t[i].id >= PHYS_ID_GRID ? 0.0001f : 0.0f);

		if (d < best) {
			best = d;
			pick[0] = i;
		}
	}
	from = all->t[pick[0]].at;
	phys_put_touch(m, &all->t[pick[0]], n);
	for (i = 0; i < count; i++) {
		const PhysV3 d = pv_sub(all->t[i].at, from);
		const float dd = pv_dot(d, d) * phys_touch_weight(&all->t[i]);

		if (dd > most) {
			most = dd;
			pick[1] = i;
		}
	}
	if (pick[1] == pick[0])
		return;
	phys_put_touch(m, &all->t[pick[1]], n);
	side = pv_cross(n, pv_sub(all->t[pick[1]].at, from));
	left = right = 0.01f * pv_dot(side, side);		/* nearly on the line adds nothing */
	pick[2] = pick[3] = PHYS_TOUCH_MAX;
	for (i = 0; i < count; i++) {
		const float d = pv_dot(pv_sub(all->t[i].at, from), side) * phys_touch_weight(&all->t[i]);

		if (d > left) {
			left = d;
			pick[2] = i;
		}
		if (-d > right) {
			right = -d;
			pick[3] = i;
		}
	}
	for (i = 2; i < 4; i++)
		if (pick[i] != PHYS_TOUCH_MAX)
			phys_put_touch(m, &all->t[pick[i]], n);
}

static inline uint32_t phys_ground_id(const PhysGround *g, int32_t i, int32_t k)
{
	return PHYS_ID_GRID | (g->iz + (uint32_t)k * g->step) << 11 | (g->ix + (uint32_t)i * g->step);
}

static PHYS_APART void phys_ground_capsule(const PhysGround *g, const PhysBody *b, PhysManifold *m)
{
	const PhysV3 c = pv_load(b->position), half = phys_capsule_half(b), p = pv_sub(c, half), q = pv_add(c, half);
	const PhysV3 along = pv_sub(q, p);
	const float radius = b->size[0], reach = radius + PHYS_MARGIN, ll = pv_dot(along, along);
	PhysTouches all;
	int32_t i, k;

	all.count = 0;
	phys_ground_ball(g, p, radius, 1, &all);
	phys_ground_ball(g, q, radius, 2, &all);
	if (ll > 1e-6f) {
		phys_ground_line(g, p, q, radius, 0, 0, 0, &all);
		for (k = 0; k < g->nz; k++)
			for (i = 0; i < g->nx; i++) {
				const PhysV3 at = phys_ground_point(g, i, k);
				const float t = pv_dot(pv_sub(at, p), along) / ll;
				const PhysV3 to = pv_sub(pv_madd(p, along, t), at);
				const float dd = pv_dot(to, to);
				float distance;
				PhysV3 n;

				if (!(t > 0.0f && t < 1.0f) || dd > reach * reach || dd < 1e-10f)
					continue;
				distance = sqrtf(dd);
				n = pv_scale(to, 1.0f / distance);
				if (n.y < 0.05f || phys_ground_point_hidden(g, at, n, i, k))
					continue;
				phys_touch(&all, pv_madd(at, n, distance - radius), distance - radius, n, phys_ground_id(g, i, k));
			}
	}
	phys_ground_contact(&all, m);
}

static PHYS_APART void phys_ground_box(const PhysGround *g, const PhysBody *b, PhysManifold *m)
{
	const PhysM3 r = pm_from_quat(b->rotation);
	const PhysV3 c = pv_load(b->position), half[3] = { pv_scale(r.c[0], b->size[0]), pv_scale(r.c[1], b->size[1]),
													   pv_scale(r.c[2], b->size[2]) };
	const float up[3] = { r.c[0].y, r.c[1].y, r.c[2].y };
	PhysTouches all;
	PhysV3 corner[8];
	float u, v, height;
	int32_t i, k;
	int a, s;

	all.count = 0;
	for (s = 0; s < 8; s++) {
		corner[s] = pv_madd(pv_madd(pv_madd(c, half[0], s & 1 ? 1.0f : -1.0f), half[1], s & 2 ? 1.0f : -1.0f), half[2],
							s & 4 ? 1.0f : -1.0f);
		if (phys_ground_square(g, corner[s].x, corner[s].z, &i, &k, &u, &v)) {
			const PhysV3 n = phys_ground_face(g, i, k, u + v <= 1.0f, u, v, &height);
			const float distance = (corner[s].y - height) * n.y;

			if (distance <= PHYS_MARGIN)
				phys_touch(&all, corner[s], distance, n, (uint32_t)s);
		}
	}
	/* the grid's points: where straight up from there the box begins, and in which face */
	for (k = 0; k < g->nz; k++)
		for (i = 0; i < g->nx; i++) {
			const PhysV3 at = phys_ground_point(g, i, k), o = pm_tmul(&r, pv3(at.x - c.x, 0.0f, at.z - c.z));
			float in = -1e30f, out = 1e30f, gap, distance;
			int face = 0;
			PhysV3 n;

			for (a = 0; a < 3; a++) {
				const float f = pv_get(o, a), size = pf_abs(up[a]);

				if (size < 1e-6f) {
					if (pf_abs(f) > b->size[a])
						out = -1e30f;
				} else {
					const float mid = -f / up[a], wide = b->size[a] / size;

					if (mid - wide > in) {
						in = mid - wide;
						face = a;
					}
					out = pf_min(out, mid + wide);
				}
			}
			if (in > out)
				continue;
			gap = c.y + in - at.y;
			n = pv_scale(r.c[face], up[face] < 0.0f ? -1.0f : 1.0f);
			distance = gap * n.y;
			if (n.y < 0.05f || distance > PHYS_MARGIN || gap > 4.0f * PHYS_MARGIN || phys_ground_point_hidden(g, at, n, i, k))
				continue;
			phys_touch(&all, pv_madd(at, n, distance), distance, n, phys_ground_id(g, i, k));
		}
	/* its edges, but for those between two faces that look up */
	for (a = 0; a < 3; a++) {
		const int j = a == 2 ? 0 : a + 1, l = a == 0 ? 2 : a - 1;

		for (s = 0; s < 4; s++) {
			const int first = (s & 1) << j | (s >> 1) << l;
			const PhysV3 f = s & 1 ? r.c[j] : pv_neg(r.c[j]), h = s & 2 ? r.c[l] : pv_neg(r.c[l]);

			if (f.y < 0.0f || h.y < 0.0f)
				phys_ground_line(g, corner[first], corner[first | 1 << a], 0.0f, &f, &h, (uint32_t)(a * 4 + s), &all);
		}
	}
	phys_ground_contact(&all, m);
}

/* the contact of a body with the ground under it, the normal from the ground to the body */
static PHYS_APART void phys_ground_body(const PhysGround *ground, const PhysBody *b, PhysManifold *m)
{
	PhysGround here = *ground;
	const PhysGround *const g = &here;
	PhysTouches all;
	PhysBounds bounds;
	float top = -1e30f;
	int32_t i, k;

	phys_bounds(b, &bounds);
	for (k = 0; k < g->nz; k++)
		for (i = 0; i < g->nx; i++)
			top = pf_max(top, phys_ground_at(g, i, k));
	if (bounds.min[1] > top)
		return;
	here.top = top;
	if (b->shape == PHYS_BOX) {
		phys_ground_box(g, b, m);
	} else if (b->shape == PHYS_CAPSULE) {
		phys_ground_capsule(g, b, m);
	} else {
		all.count = 0;
		phys_ground_ball(g, pv_load(b->position), b->size[0], 0, &all);
		phys_ground_contact(&all, m);
	}
}

#endif
