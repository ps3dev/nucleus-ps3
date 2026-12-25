#ifndef NUCLEUS_PHYSICS_CONTACTS_H
#define NUCLEUS_PHYSICS_CONTACTS_H

/*
 * Phase 2: a pair's contact points. Box against box is a separating axis test over the 15 axes;
 * the axis they overlap least along gives either a face, against which the other box's nearest
 * face is clipped, or a pair of edges. At most 4 of a face's points are kept.
 *
 * A capsule is a line with a radius: its contact is at the line's point nearest to the other body,
 * and where it lies along that, at the two ends of the stretch they share.
 */

#include "physics_ground.h"
#include "physics_math.h"
#include "physics_types.h"
#include "physics_vec.h"

/* an edge pair or the second box's face must beat the face before by this much: resting boxes
 * keep to one choice */
#define PHYS_FACE_TOLERANCE	0.001f
#define PHYS_EDGE_TOLERANCE	0.005f

static inline void phys_point(PhysManifold *m, PhysV3 position, float separation, uint32_t id)
{
	PhysPoint *p = &m->points[m->count++];

	pv_store(p->position, position);
	p->separation = separation;
	p->id = id;
	p->normal_impulse = 0.0f;
	p->tangent_impulse[0] = p->tangent_impulse[1] = 0.0f;
}

static inline void phys_sphere_sphere(const PhysBody *a, const PhysBody *b, PhysManifold *m)
{
	const PhysV3 pa = pv_load(a->position), d = pv_sub(pv_load(b->position), pa);
	const float r = a->size[0] + b->size[0], reach = r + PHYS_MARGIN, dd = pv_dot(d, d);
	float dist;
	PhysV3 n;

	if (dd > reach * reach)
		return;
	dist = sqrtf(dd);
	n = dist > 1e-6f ? pv_scale(d, 1.0f / dist) : pv3(0.0f, 1.0f, 0.0f);
	pv_store(m->normal, n);
	phys_point(m, pv_madd(pa, n, a->size[0] + 0.5f * (dist - r)), dist - r, 0);
}

/* the normal from the box to the sphere */
static inline void phys_box_sphere(const PhysBody *box, const PhysBody *sphere, PhysManifold *m)
{
	const PhysM3 r = pm_from_quat(box->rotation);
	const PhysV3 c = pv_load(sphere->position);
	const PhysV3 l = pm_tmul(&r, pv_sub(c, pv_load(box->position)));
	const PhysV3 q = pv3(pf_clamp(l.x, -box->size[0], box->size[0]), pf_clamp(l.y, -box->size[1], box->size[1]),
						 pf_clamp(l.z, -box->size[2], box->size[2]));
	const PhysV3 d = pv_sub(l, q);
	const float radius = sphere->size[0], dd = pv_dot(d, d);
	float dist;
	PhysV3 n;

	if (dd > (radius + PHYS_MARGIN) * (radius + PHYS_MARGIN))
		return;
	if (dd > 1e-10f) {
		dist = sqrtf(dd);
		n = pm_mul(&r, pv_scale(d, 1.0f / dist));
	} else {
		/* the centre is inside: out through the nearest face */
		int i, axis = 0;

		dist = -1e30f;
		for (i = 0; i < 3; i++) {
			const float s = pf_abs(pv_get(l, i)) - box->size[i];
			if (s > dist) {
				dist = s;
				axis = i;
			}
		}
		n = pv_scale(r.c[axis], pv_get(l, axis) < 0.0f ? -1.0f : 1.0f);
	}
	pv_store(m->normal, n);
	phys_point(m, pv_madd(c, n, -0.5f * (radius + dist)), dist - radius, 0);
}

static inline void phys_plane_sphere(const PhysBody *plane, const PhysBody *sphere, PhysManifold *m)
{
	const PhysV3 n = pv_load(plane->size), c = pv_load(sphere->position);
	const float s = pv_dot(n, c) - plane->size_w - sphere->size[0];

	if (s > PHYS_MARGIN)
		return;
	pv_store(m->normal, n);
	phys_point(m, pv_madd(c, n, -(sphere->size[0] + 0.5f * s)), s, 0);
}

/* the middle axis of a unit quaternion's rotation: a capsule's line */
static inline PhysF4 phys_axis_y(PhysF4 q)
{
	PhysF4 r[3];

	pf4_rotation(q, r);
	return pf4_xyz(r[1]);
}

/* A capsule's line (its middle c, unit vector u) against something along the normal n, from that to
 * the capsule: the points at the line's places lo and hi (each if it is near enough), and at best
 * unless one of these is as deep. at: the separation at the line's middle, slope: its change along
 * the line. Numbers are in all lanes. */
static inline void phys_capsule_points(PhysManifold *m, PhysF4 c, PhysF4 u, PhysF4 radius, PhysF4 n, PhysF4 at, PhysF4 slope,
									   PhysF4 lo, PhysF4 hi, PhysF4 best)
{
	const PhysF4 margin = pf4(PHYS_MARGIN), none = pf4(1e30f), half = pf4(0.5f);
	const PhysF4 s[3] = { lo, hi, best };
	const PhysF4 d0 = pf4_madd(slope, lo, at), d1 = pf4_madd(slope, hi, at), d2 = pf4_madd(slope, best, at);
	const PhysF4 d[3] = { d0, d1, d2 };
	const PhysI4 out0 = pf4_above(d0, margin), out1 = pf4_above(d1, margin) | pf4_above(pf4(1e-3f), hi - lo);
	const PhysF4 deepest = pf4_min(pf4_select(d0, none, out0), pf4_select(d1, none, out1));
	const PhysI4 out[3] = { out0, out1, pf4_above(d2, pf4_min(margin, deepest - pf4(0.001f))) };
	uint32_t i, k = 0;

	pf4_store(m->normal, n);
	for (i = 0; i < 3; i++) {	/* written in any case, and over if it was none: no branches */
		const PhysI4 id = { (int32_t)i + 1, 0, 0, 0 };

		pf4_store(m->points[k].position, pf4_with(pf4_nmsub(n, pf4_madd(half, d[i], radius), pf4_madd(u, s[i], c)), d[i]));
		pf4_store((float *)&m->points[k].id, (PhysF4)id);
		k += ~phys_bits(out[i]) & 1;
	}
	m->count = k;
}

static inline void phys_plane_capsule(const PhysBody *plane, const PhysBody *capsule, PhysManifold *m)
{
	const PhysF4 plane_at = pf4_load(plane->size), n = pf4_xyz(plane_at), size = pf4_load(capsule->size);
	const PhysF4 c = pf4_load(capsule->position), u = phys_axis_y(pf4_load(capsule->rotation));
	const PhysF4 slope = pf4_dot(n, u), radius = pf4_lane(size, 0), h = pf4_lane(size, 1), low = pf4(0.0f) - h;

	phys_capsule_points(m, c, u, radius, n, pf4_dot(n, c) - pf4_lane(plane_at, 3) - radius, slope, low, h,
						pf4_select(h, low, pf4_above(slope, pf4(0.0f))));
}

static inline void phys_capsule_sphere(const PhysBody *capsule, const PhysBody *sphere, PhysManifold *m)
{
	const PhysV3 c = pv_load(capsule->position), u = pm_from_quat(capsule->rotation).c[1], b = pv_load(sphere->position);
	const PhysV3 a = pv_madd(c, u, pf_clamp(pv_dot(pv_sub(b, c), u), -capsule->size[1], capsule->size[1])), d = pv_sub(b, a);
	const float r = capsule->size[0] + sphere->size[0], dist = sqrtf(pv_dot(d, d));
	PhysV3 n, t;

	if (dist > r + PHYS_MARGIN)
		return;
	if (dist > 1e-6f)
		n = pv_scale(d, 1.0f / dist);
	else
		pv_basis(u, &n, &t);
	pv_store(m->normal, n);
	phys_point(m, pv_madd(a, n, capsule->size[0] + 0.5f * (dist - r)), dist - r, 0);
}

/* the normal where a's line and b's meet: square to both */
static PHYS_APART PhysF4 phys_lines_meet(PhysF4 u, PhysF4 v, PhysF4 d, PhysF4 apart)
{
	const PhysF4 zero = pf4(0.0f);
	PhysF4 n, x;

	if (phys_bits(pf4_above(apart, pf4(1e-6f)))) {
		n = pf4_cross(u, v) * pf4_rsqrt(apart);
		return pf4_xyz(pf4_select(n, zero - n, pf4_above(pf4_dot(n, d), zero)));
	}
	pf4_basis(u, &n, &x);
	return n;
}

static inline void phys_capsule_capsule(const PhysBody *a, const PhysBody *b, PhysManifold *m)
{
	const PhysF4 zero = pf4(0.0f), one = pf4(1.0f), tiny = pf4(1e-6f);
	const PhysF4 ca = pf4_load(a->position), cb = pf4_load(b->position), d = ca - cb;
	const PhysF4 u = phys_axis_y(pf4_load(a->rotation)), v = phys_axis_y(pf4_load(b->rotation));
	const PhysF4 size_a = pf4_load(a->size), size_b = pf4_load(b->size), radius = pf4_lane(size_b, 0);
	const PhysF4 ha = pf4_lane(size_a, 1), hb = pf4_lane(size_b, 1), r = pf4_lane(size_a, 0) + radius, reach = r + pf4(PHYS_MARGIN);
	const PhysF4 dots = pf4_sums4(u * v, d * u, d * v, zero);
	const PhysF4 uv = pf4_lane(dots, 0), du = pf4_lane(dots, 1), dv = pf4_lane(dots, 2), apart = pf4_nmsub(uv, uv, one);
	PhysF4 s, t, e, ee, inv, n, dist, lo, hi, along;
	PhysI4 beside;

	/* the lines' places nearest to each other: s on b's, t on a's */
	s = pf4_nmsub(uv, du, dv) * pf4_rcp(pf4_max(apart, tiny));
	s = pf4_select(zero, pf4_max(pf4_min(s, hb), zero - hb), pf4_above(apart, tiny));
	t = pf4_max(pf4_min(pf4_madd(uv, s, zero - du), ha), zero - ha);
	s = pf4_max(pf4_min(pf4_madd(uv, t, dv), hb), zero - hb);
	e = pf4_madd(v, s, cb) - pf4_madd(u, t, ca);
	ee = pf4_dot(e, e);
	if (phys_bits(pf4_above(ee, reach * reach)))
		return;
	inv = pf4_rsqrt(pf4_max(ee, pf4(1e-12f)));
	dist = ee * inv;
	n = pf4_xyz(e * inv);
	if (__builtin_expect(phys_bits(pf4_above(tiny, dist)), 0))
		n = phys_lines_meet(u, v, d, apart);
	/* side by side: the stretch of b's line beside a's, and the separation along n there */
	lo = pf4_max(dv - ha, zero - hb);
	hi = pf4_min(dv + ha, hb);
	beside = pf4_above(pf4(0.002f), apart) & pf4_above(hi, lo);
	along = pf4_sums4(n * u, n * v, n * d, zero);
	phys_capsule_points(m, cb, v, radius, n, pf4_select(dist, pf4_madd(du, pf4_lane(along, 0), zero - pf4_lane(along, 2)), beside) - r,
						pf4_select(zero, pf4_nmsub(uv, pf4_lane(along, 0), pf4_lane(along, 1)), beside), pf4_select(s, lo, beside),
						pf4_select(s, hi, beside), s);
}

/* The line c + s u, s from -h to h, runs through the box: the normal out the shortest way, through a
 * face or over an edge; there best becomes the line's place nearest to that edge. */
static PHYS_APART PhysF4 phys_line_out(PhysF4 centre, PhysF4 axis, PhysF4 box, float h, PhysF4 *best)
{
	const float *c = (const float *)&centre, *u = (const float *)&axis, *half = (const float *)&box;
	PhysF4 out = pf4(0.0f);
	float *n = (float *)&out, most = -1e30f;
	int i;

	for (i = 0; i < 3; i++) {
		const float s = pf_abs(c[i]) - half[i] - h * pf_abs(u[i]);

		if (s > most) {
			most = s;
			n[0] = n[1] = n[2] = 0.0f;
			n[i] = c[i] < 0.0f ? -1.0f : 1.0f;
		}
	}
	for (i = 0; i < 3; i++) {
		const int j = i == 2 ? 0 : i + 1, k = i == 0 ? 2 : i - 1;
		const float ll = u[j] * u[j] + u[k] * u[k];

		if (ll > 1e-3f) {
			/* the line x the box's axis i */
			const float inv = 1.0f / sqrtf(ll), nj = u[k] * inv, nk = -u[j] * inv, d = c[j] * nj + c[k] * nk;
			const float s = pf_abs(d) - half[j] * pf_abs(nj) - half[k] * pf_abs(nk);

			if (s > most + PHYS_EDGE_TOLERANCE) {
				most = s;
				n[i] = 0.0f;
				n[j] = d < 0.0f ? -nj : nj;
				n[k] = d < 0.0f ? -nk : nk;
				/* the line's place nearest to that edge, along i */
				*best = pf4(pf_clamp(((n[j] < 0.0f ? -half[j] : half[j]) - c[j]) * u[j] / ll +
										 ((n[k] < 0.0f ? -half[k] : half[k]) - c[k]) * u[k] / ll, -h, h));
			}
		}
	}
	return out;
}

static inline void phys_box_capsule(const PhysBody *box, const PhysBody *capsule, PhysManifold *m)
{
	const PhysF4 zero = pf4(0.0f), one = pf4(1.0f), tiny = pf4(1e-6f), far = pf4(1e30f), low = zero - far;
	const PhysF4 centre = pf4_load(capsule->position), axis = phys_axis_y(pf4_load(capsule->rotation));
	const PhysF4 size = pf4_load(capsule->size), half = pf4_load(box->size);
	const PhysF4 radius = pf4_lane(size, 0), h = pf4_lane(size, 1), reach = radius + pf4(PHYS_MARGIN);
	PhysF4 r[3], rows[3], c, u, size_u, inv, s[2], g[2], n, most, dist, dd, best, lo, hi, below, above, ends[2], sums, at, slope;
	PhysF4 face, face_at, face_slope, face_lo, face_hi, face_low;
	PhysI4 flat, is_face, along, on, some;
	uint32_t i;

	/* the line in the box's axes */
	pf4_rotation(pf4_load(box->rotation), r);
	pf4_transpose3(r, rows);
	c = pf4_mul(rows, centre - pf4_load(box->position));
	u = pf4_mul(rows, axis);
	size_u = pf4_abs(u);

	/* The line's place nearest to the box. g: half the change of the distance's square along the line;
	 * it only grows, and is straight between the box's planes. So it is taken at all of these
	 * (s: x y z) and at the line's ends (the fourth lane), and 0 lies between the last place where it
	 * is below and the first where it is above. */
	flat = pf4_above(tiny, size_u);
	inv = pf4_rcp(pf4_select(u, tiny, flat));
	s[0] = (zero - half - c) * inv;
	s[1] = (half - c) * inv;
	ends[0] = pf4_min(s[0], s[1]);
	ends[1] = pf4_max(s[0], s[1]);
	below = pf4_with(s[0], zero - h);
	above = pf4_with(s[1], h);
	s[0] = pf4_max(pf4_min(below, h), zero - h);
	s[1] = pf4_max(pf4_min(above, h), zero - h);
	{
		const PhysF4 cx = pf4_lane(c, 0), cy = pf4_lane(c, 1), cz = pf4_lane(c, 2);
		const PhysF4 ux = pf4_lane(u, 0), uy = pf4_lane(u, 1), uz = pf4_lane(u, 2);
		const PhysF4 hx = pf4_lane(half, 0), hy = pf4_lane(half, 1), hz = pf4_lane(half, 2);

		for (i = 0; i < 2; i++) {
			const PhysF4 x = pf4_madd(s[i], ux, cx), y = pf4_madd(s[i], uy, cy), z = pf4_madd(s[i], uz, cz);

			g[i] = pf4_madd(ux, x - pf4_max(pf4_min(x, hx), zero - hx),
							pf4_madd(uy, y - pf4_max(pf4_min(y, hy), zero - hy), uz * (z - pf4_max(pf4_min(z, hz), zero - hz))));
		}
	}
	{
		/* where it is 0 counts as both: in the box, or as near all along */
		const PhysI4 b0 = ~pf4_above(g[0], zero), b1 = ~pf4_above(g[1], zero), a0 = ~pf4_above(zero, g[0]), a1 = ~pf4_above(zero, g[1]);
		const PhysF4 none = pf4(-1e30f);
		/* the greatest of: the places below, minus those above, g below, minus g above */
		const PhysF4 sb = pf4_max(pf4_select(none, s[0], b0), pf4_select(none, s[1], b1));
		const PhysF4 sa = pf4_max(pf4_select(none, zero - s[0], a0), pf4_select(none, zero - s[1], a1));
		const PhysF4 gb = pf4_max(pf4_select(none, g[0], b0), pf4_select(none, g[1], b1));
		const PhysF4 ga = pf4_max(pf4_select(none, zero - g[0], a0), pf4_select(none, zero - g[1], a1));
		PhysF4 t[4], v, no_b, no_a;

		pf4_transpose4(sb, sa, gb, ga, t);
		v = pf4_max(pf4_max(t[0], t[1]), pf4_max(t[2], t[3]));
		no_b = pf4_lane(v, 2);
		no_a = zero - pf4_lane(v, 3);
		/* none below: g only rises from the line's start; none above: it is nearest at its end */
		below = pf4_max(pf4_lane(v, 0), zero - h);
		above = pf4_min(zero - pf4_lane(v, 1), h);
		no_b = pf4_select(no_b, zero, pf4_above(pf4(-1e29f), no_b));
		no_a = pf4_select(no_a, zero, pf4_above(no_a, pf4(1e29f)));
		/* both 0: the middle of where it is */
		some = pf4_above(no_a - no_b, pf4(1e-20f));
		best = pf4_select(pf4(0.5f) * (below + above),
						  pf4_nmsub((above - below) * no_b, pf4_rcp(pf4_select(one, no_a - no_b, some)), below), some);
	}

	n = pf4_madd(best, u, c);
	n = n - pf4_max(pf4_min(n, half), zero - half);
	dd = pf4_dot(n, n);
	if (phys_bits(pf4_above(dd, reach * reach)))
		return;
	if (__builtin_expect(phys_bits(pf4_above(dd, pf4(1e-10f))), 1)) {
		const PhysF4 over = pf4_rsqrt(dd);

		dist = dd * over;
		n = n * over;
	} else {
		dist = far;
		n = phys_line_out(c, u, half, capsule->size[1], &best);
	}
	most = pf4_most3(pf4_abs(n));

	/* (nearly) square to a face: the stretch of the line over it, unless what is nearest lies beside it */
	is_face = ~pf4_above(most, pf4_abs(n));
	face = pf4_select(zero, pf4_select(one, pf4(-1.0f), pf4_above(zero, n)), is_face);
	ends[0] = pf4_select(ends[0], pf4_select(low, far, pf4_above(pf4_abs(c), half)), flat);
	ends[1] = pf4_select(ends[1], far, flat);
	face_lo = pf4_max(pf4_most3(pf4_select(ends[0], low, is_face)), zero - h);
	face_hi = pf4_min(zero - pf4_most3(pf4_select(zero - ends[1], low, is_face)), h);
	sums = pf4_sums4(face * c, face * u, pf4_abs(face) * half, zero);
	face_at = pf4_lane(sums, 0) - pf4_lane(sums, 2);
	face_slope = pf4_lane(sums, 1);
	face_low = pf4_select(face_hi, face_lo, pf4_above(face_slope, zero));
	on = pf4_above(most, pf4(0.996f)) & ~pf4_above(face_lo, face_hi) &
		 pf4_above(dist + pf4(0.002f), pf4_madd(face_low, face_slope, face_at));

	/* else over an edge: the stretch along it, if the line goes the same way; or a point */
	along = pf4_above(pf4(1e-3f), pf4_abs(n)) & pf4_above(size_u, pf4(0.999f));
	lo = pf4_most3(pf4_select(low, zero - pf4_madd(c, u, half), along));
	hi = zero - pf4_most3(pf4_select(low, pf4_madd(c, u, zero - half), along));
	some = pf4_above(lo, pf4(-1e29f));
	lo = pf4_max(lo, zero - h);
	hi = pf4_min(hi, h);
	some = some & ~pf4_above(lo, hi);
	sums = pf4_sums4(n * c, n * u, pf4_abs(n) * half, zero);
	at = pf4_select(pf4_lane(sums, 0) - pf4_lane(sums, 2), face_at, on);
	slope = pf4_select(pf4_lane(sums, 1), face_slope, on);
	lo = pf4_select(pf4_select(best, lo, some), face_lo, on);
	hi = pf4_select(pf4_select(best, hi, some), face_hi, on);
	n = pf4_select(n, face, on);
	phys_capsule_points(m, centre, axis, radius, pf4_xyz(pf4_mul(r, n)), at - radius, slope, lo, hi, pf4_select(best, face_low, on));
}

/* up to 12 points of a face, some of them not there, in the face's axes */
typedef struct PhysFacePoints {
	PhysF4 u[3], v[3];
	PhysF4 separation[3];
	PhysI4 id[3];
	PhysI4 there[3];
} PhysFacePoints;

/* where v is most, which is their greatest: the first such place */
static inline uint32_t phys_first_most(const PhysF4 *v, PhysF4 most)
{
	const uint32_t below = phys_bits(pf4_above(most, v[0])) << 8 | phys_bits(pf4_above(most, v[1])) << 4 |
						   phys_bits(pf4_above(most, v[2]));

	return (uint32_t)__builtin_clz((~below & 0xfff) | 1) - 20;
}

static inline PhysF4 phys_most12(const PhysF4 *v)
{
	return pf4_most(pf4_max(pf4_max(v[0], v[1]), v[2]));
}

/* The 4 points that hold the pair best: the deepest, the farthest from it, and the farthest on
 * either side of the line between them. Returns how many, and which in at */
static inline uint32_t phys_best_points(const PhysFacePoints *p, uint32_t *at)
{
	const PhysF4 none = pf4(-1e30f), zero = pf4(0.0f);
	PhysF4 f[3], g[3], u[3], v[3], most, less;
	PhysF4 u1, v1;
	uint32_t i, i0, i1, k = 0;

	for (i = 0; i < 3; i++)
		f[i] = pf4_select(none, zero - p->separation[i], p->there[i]);
	i0 = phys_first_most(f, phys_most12(f));
	u1 = pf4(((const float *)p->u)[i0]);
	v1 = pf4(((const float *)p->v)[i0]);
	for (i = 0; i < 3; i++) {
		u[i] = p->u[i] - u1;
		v[i] = p->v[i] - v1;
		f[i] = pf4_select(none, pf4_madd(u[i], u[i], v[i] * v[i]), p->there[i]);
	}
	i1 = phys_first_most(f, phys_most12(f));
	u1 = pf4(((const float *)u)[i1]);
	v1 = pf4(((const float *)v)[i1]);
	for (i = 0; i < 3; i++) {
		f[i] = pf4_select(zero, pf4_nmsub(v1, u[i], u1 * v[i]), p->there[i]);
		g[i] = zero - f[i];
	}
	most = phys_most12(f);
	less = phys_most12(g);
	at[k++] = i0;
	if (i1 != i0)
		at[k++] = i1;
	if (phys_bits(pf4_above(most, zero)))
		at[k++] = phys_first_most(f, most);
	if (phys_bits(pf4_above(less, zero)))
		at[k++] = phys_first_most(g, less);
	return k;
}

/* fills in the contact from the points p: at base + u, v along u and v, halfway along n. code is
 * added to their numbers */
static inline void phys_face_contact(const PhysFacePoints *p, PhysF4 base, PhysF4 u, PhysF4 v, PhysF4 n, uint32_t code,
									 PhysManifold *m)
{
	uint32_t left = phys_bits(p->there[0]) << 8 | phys_bits(p->there[1]) << 4 | phys_bits(p->there[2]);	/* 0x800: the first */
	uint32_t at[PHYS_POINTS_MAX] = { 0, 0, 0, 0 }, i, k = (uint32_t)__builtin_popcount(left);

	if (k > PHYS_POINTS_MAX) {
		k = phys_best_points(p, at);
	} else {
		for (i = 0; i < PHYS_POINTS_MAX; i++) {
			at[i] = (uint32_t)__builtin_clz(left | 1) - 20;
			left &= ~(0x800u >> at[i]);
		}
	}
	for (i = 0; i < PHYS_POINTS_MAX; i++) {		/* all 4 places, used or not: no branches */
		const PhysF4 s = pf4(((const float *)p->separation)[at[i]]);
		const PhysF4 w = pf4_madd(u, pf4(((const float *)p->u)[at[i]]), pf4_madd(v, pf4(((const float *)p->v)[at[i]]), base));
		const PhysI4 id = { (int32_t)(((const uint32_t *)p->id)[at[i]] | code), 0, 0, 0 };

		pf4_store(m->points[i].position, pf4_with(pf4_madd(n, pf4(0.5f) * s, w), s));
		pf4_store((float *)&m->points[i].id, (PhysF4)id);
	}
	m->count = k;
}

static inline void phys_plane_box(const PhysBody *plane, const PhysBody *box, PhysManifold *m)
{
	const PhysF4 x = { -1.0f, 1.0f, -1.0f, 1.0f }, y = { -1.0f, -1.0f, 1.0f, 1.0f };
	const PhysF4 size = pf4_load(plane->size), n = pf4_xyz(size), c = pf4_load(box->position), h = pf4_load(box->size);
	const PhysF4 up = pf4_dot(n, c) - pf4_lane(size, 3), margin = pf4(PHYS_MARGIN);
	PhysF4 r[3], rows[3], t1, t2, e, s, high;
	PhysFacePoints p;

	pf4_rotation(pf4_load(box->rotation), r);
	pf4_transpose3(r, rows);
	e = pf4_mul(rows, n) * h;
	s = pf4_madd(x, pf4_lane(e, 0), pf4_madd(y, pf4_lane(e, 1), up));
	high = pf4_lane(e, 2);
	p.separation[0] = s - high;
	p.separation[1] = s + high;
	p.there[0] = ~pf4_above(p.separation[0], margin);
	p.there[1] = ~pf4_above(p.separation[1], margin);
	if (!phys_bits(p.there[0] | p.there[1]))
		return;
	p.separation[2] = margin;
	p.there[2] = pf4_above(margin, margin);		/* none */
	pf4_basis(n, &t1, &t2);
	e = pf4_mul(rows, t1) * h;
	s = pf4_madd(x, pf4_lane(e, 0), y * pf4_lane(e, 1));
	high = pf4_lane(e, 2);
	p.u[0] = s - high;
	p.u[1] = s + high;
	e = pf4_mul(rows, t2) * h;
	s = pf4_madd(x, pf4_lane(e, 0), y * pf4_lane(e, 1));
	high = pf4_lane(e, 2);
	p.v[0] = s - high;
	p.v[1] = s + high;
	p.u[2] = p.v[2] = pf4(0.0f);
	p.id[0] = (PhysI4){ 0, 1, 2, 3 };
	p.id[1] = (PhysI4){ 4, 5, 6, 7 };
	p.id[2] = p.id[0];
	pf4_store(m->normal, n);
	phys_face_contact(&p, pf4_nmsub(n, up, c), t1, t2, n, 0, m);
}

/* how far over a face's edge a point still counts as on it: boxes that lie flush keep to their corners */
#define PHYS_FACE_SLOP	0.0005f

/*
 * Box ref's face along its axis (sign, in all lanes: which one) against the face of inc turned to
 * it. In ref's axes, numbered from axis on: along are the dot products of its three with inc's
 * three, d the way from ref's centre to inc's.
 *
 * inc's face is a parallelogram there. The part over ref's face has for corners the ends of what
 * the rectangle leaves of its four edges, and those of the rectangle's corners that lie in it.
 */
static inline void phys_box_face(const PhysF4 *rr, PhysF4 rc, PhysF4 rh, PhysF4 ih, const PhysF4 *along, PhysF4 d,
								 uint32_t axis, PhysF4 sign, uint32_t code, PhysManifold *m)
{
	const PhysF4 x = { -1.0f, 1.0f, 1.0f, -1.0f }, y = { -1.0f, -1.0f, 1.0f, 1.0f };	/* around a face */
	const PhysF4 zero = pf4(0.0f), one = pf4(1.0f), margin = pf4(PHYS_MARGIN);
	const uint32_t ju = axis == 2 ? 0 : axis + 1, jv = axis == 0 ? 2 : axis - 1;
	const PhysF4 h = pf4_turn(rh, axis), at = pf4_turn(d, axis), n = rr[axis] * sign;
	const PhysF4 hn = pf4_lane(h, 0), hu = pf4_lane(h, 1), hv = pf4_lane(h, 2);
	const PhysF4 cn = along[axis] * sign, size = pf4_abs(cn);
	const uint32_t face = pf4_where3(size, pf4_most3(size));
	const PhysF4 en = pf4_turn(cn * ih, face), eu = pf4_turn(along[ju] * ih, face), ev = pf4_turn(along[jv] * ih, face);
	/* the way to inc's face: against n */
	const PhysI4 away = pf4_above(pf4_lane(en, 0), zero);
	const PhysF4 side = pf4_select(one, pf4(-1.0f), away);
	/* its middle, and half its edges */
	const PhysF4 mn = pf4_madd(pf4_lane(at, 0), sign, pf4_madd(pf4_lane(en, 0), side, zero - hn));
	const PhysF4 mu = pf4_madd(pf4_lane(eu, 0), side, pf4_lane(at, 1)), mv = pf4_madd(pf4_lane(ev, 0), side, pf4_lane(at, 2));
	const PhysF4 an = pf4_lane(en, 1), au = pf4_lane(eu, 1), av = pf4_lane(ev, 1);
	const PhysF4 bn = pf4_lane(en, 2), bu = pf4_lane(eu, 2), bv = pf4_lane(ev, 2);
	/* its corners, and the edges from each to the next */
	const PhysF4 pn = pf4_madd(an, x, pf4_madd(bn, y, mn));
	const PhysF4 pu = pf4_madd(au, x, pf4_madd(bu, y, mu)), pv = pf4_madd(av, x, pf4_madd(bv, y, mv));
	const PhysF4 dn = pf4_shuffle(pn, pn, 1, 2, 3, 0) - pn;
	const PhysF4 du = pf4_shuffle(pu, pu, 1, 2, 3, 0) - pu, dv = pf4_shuffle(pv, pv, 1, 2, 3, 0) - pv;
	/* where they cross the rectangle's sides; one along a side does far off */
	const PhysF4 wu = hu + pf4(PHYS_FACE_SLOP), wv = hv + pf4(PHYS_FACE_SLOP), tiny = pf4(1e-6f);
	const PhysF4 iu = pf4_rcp(pf4_select(du, tiny, pf4_above(tiny, pf4_abs(du))));
	const PhysF4 iv = pf4_rcp(pf4_select(dv, tiny, pf4_above(tiny, pf4_abs(dv))));
	const PhysF4 u0 = (zero - wu - pu) * iu, u1 = (wu - pu) * iu, v0 = (zero - wv - pv) * iv, v1 = (wv - pv) * iv;
	const PhysF4 in_u = pf4_min(u0, u1), in_v = pf4_min(v0, v1), out_u = pf4_max(u0, u1), out_v = pf4_max(v0, v1);
	const PhysF4 in = pf4_max(in_u, in_v), from = pf4_max(in, zero), out = pf4_min(out_u, out_v), to = pf4_min(out, one);
	const PhysI4 gone = pf4_above(from, to);
	/* the rectangle's corners, in the parallelogram's edges */
	const PhysF4 ru = pf4_madd(wu, x, zero - mu), rv = pf4_madd(wv, y, zero - mv);
	const PhysF4 inv = pf4_rcp(pf4_nmsub(bu, av, au * bv));
	const PhysF4 ra = pf4_nmsub(rv, bu, ru * bv) * inv, rb = pf4_nmsub(ru, av, rv * au) * inv;
	const PhysI4 inside = pf4_above(one, pf4_max(pf4_abs(ra), pf4_abs(rb)));
	const PhysI4 corner = { 1, 2, 3, 4 }, enter = { 16, 18, 20, 22 }, leave = { 32, 34, 36, 38 }, own = { 8, 9, 10, 11 };
	const PhysI4 v_side = { 1, 1, 1, 1 };
	PhysFacePoints p;

	p.u[0] = pf4_madd(du, from, pu);
	p.v[0] = pf4_madd(dv, from, pv);
	p.separation[0] = pf4_madd(dn, from, pn);
	p.u[1] = pf4_madd(du, to, pu);
	p.v[1] = pf4_madd(dv, to, pv);
	p.separation[1] = pf4_madd(dn, to, pn);
	p.u[2] = wu * x;
	p.v[2] = wv * y;
	p.separation[2] = pf4_madd(an, ra, pf4_madd(bn, rb, mn));
	/* the features that meet there */
	p.id[0] = (PhysI4)pf4_select((PhysF4)corner, (PhysF4)(enter | (pf4_above(in_v, in_u) & v_side)), pf4_above(in, zero));
	p.id[1] = leave | (pf4_above(out_u, out_v) & v_side);
	p.id[2] = own;
	p.there[0] = ~(gone | pf4_above(p.separation[0], margin));
	p.there[1] = pf4_above(one, out) & ~(gone | pf4_above(p.separation[1], margin));
	p.there[2] = inside & ~pf4_above(p.separation[2], margin);
	pf4_store(m->normal, pf4_xyz(n));
	phys_face_contact(&p, pf4_madd(n, hn, rc), rr[ju], rr[jv], n, code | face << 25 | (phys_bits(away) & 1) << 24, m);
}

/* the two boxes' edges i and j that touch along the unit vector n, from a to b */
static inline void phys_box_edges(const PhysF4 *ra, const PhysF4 *rb, const PhysF4 *ta, const PhysF4 *tb, PhysF4 ca, PhysF4 cb,
								  PhysF4 ha, PhysF4 hb, uint32_t i, uint32_t j, PhysF4 cc, PhysF4 n, PhysF4 separation,
								  PhysManifold *m)
{
	static const PhysI4 others[3] = { { 0, -1, -1, 0 }, { -1, 0, -1, 0 }, { -1, -1, 0, 0 } };
	const PhysF4 zero = pf4(0.0f);
	/* the edges' middles: those nearest to the other box */
	const PhysI4 up_a = pf4_above(pf4_mul(ta, n), zero) & others[i], up_b = pf4_above(zero, pf4_mul(tb, n)) & others[j];
	const PhysF4 pa = ca + pf4_mul(ra, (PhysF4)((PhysI4)pf4_select(zero - ha, ha, up_a) & others[i]));
	const PhysF4 pb = cb + pf4_mul(rb, (PhysF4)((PhysI4)pf4_select(zero - hb, hb, up_b) & others[j]));
	/* and the points of their lines nearest to each other */
	const PhysF4 w = pb - pa, wa = pf4_dot(w, ra[i]), wb = pf4_dot(w, rb[j]), inv = pf4_rcp(pf4_nmsub(cc, cc, pf4(1.0f)));
	const PhysF4 la = pf4_lane(pf4_turn(ha, i), 0), lb = pf4_lane(pf4_turn(hb, j), 0);
	const PhysF4 s = pf4_max(pf4_min(pf4_nmsub(cc, wb, wa) * inv, la), zero - la);
	const PhysF4 t = pf4_max(pf4_min((cc * wa - wb) * inv, lb), zero - lb);
	const PhysF4 at = (pf4_madd(ra[i], s, pa) + pf4_madd(rb[j], t, pb)) * pf4(0.5f);
	PhysPoint *p = &m->points[0];

	pf4_store(m->normal, pf4_xyz(n));
	pf4_store(p->position, pf4_with(at, separation));
	p->id = 0x80000000u | (i * 3 + j) << 8 | phys_bits(up_a) << 4 | phys_bits(up_b);
	p->normal_impulse = 0.0f;
	p->tangent_impulse[0] = p->tangent_impulse[1] = 0.0f;
	m->count = 1;
}

static inline void phys_box_box(const PhysBody *a, const PhysBody *b, PhysManifold *m)
{
	const PhysF4 ca = pf4_load(a->position), cb = pf4_load(b->position), d = cb - ca;
	const PhysF4 ha = pf4_load(a->size), hb = pf4_load(b->size), margin = pf4(PHYS_MARGIN), one = pf4(1.0f);
	const PhysF4 least = pf4(1e-3f), never = pf4(-1e30f), zero = pf4(0.0f);
	PhysF4 ra[3], rb[3], ta[3], tb[3];	/* the axes, and their x, y and z */
	PhysF4 c[3], t[3], ac[3], at[3];	/* c[i]: a's axis i . b's axes; t: the other way round; both without sign */
	PhysF4 along[3], s[3], inv[3];
	PhysF4 da, db, sa, sb, most_a, most_b, most_e, hb1, hb2;
	uint32_t i;

	pf4_rotation(pf4_load(a->rotation), ra);
	pf4_rotation(pf4_load(b->rotation), rb);
	pf4_transpose3(ra, ta);
	pf4_transpose3(rb, tb);
	da = pf4_mul(ta, d);
	db = pf4_mul(tb, d);
	for (i = 0; i < 3; i++) {
		c[i] = pf4_mul(tb, ra[i]);
		ac[i] = pf4_abs(c[i]);
	}
	pf4_transpose3(c, t);
	for (i = 0; i < 3; i++)
		at[i] = pf4_abs(t[i]);
	sa = pf4_abs(da) - ha - pf4_mul(at, hb);
	sb = pf4_abs(db) - hb - pf4_mul(ac, ha);
	if (phys_bits(pf4_above(pf4_max(sa, sb), margin)) & 14)
		return;

	/* the edges: a's axis i x each of b's */
	hb1 = pf4_shuffle(hb, hb, 1, 2, 0, 3);
	hb2 = pf4_shuffle(hb, hb, 2, 0, 1, 3);
	for (i = 0; i < 3; i++) {
		const uint32_t i1 = i == 2 ? 0 : i + 1, i2 = i == 0 ? 2 : i - 1;
		const PhysF4 ll = pf4_nmsub(c[i], c[i], one);
		const PhysF4 d1 = i == 0 ? pf4_lane(da, 1) : i == 1 ? pf4_lane(da, 2) : pf4_lane(da, 0);
		const PhysF4 d2 = i == 0 ? pf4_lane(da, 2) : i == 1 ? pf4_lane(da, 0) : pf4_lane(da, 1);
		const PhysF4 h1 = i == 0 ? pf4_lane(ha, 1) : i == 1 ? pf4_lane(ha, 2) : pf4_lane(ha, 0);
		const PhysF4 h2 = i == 0 ? pf4_lane(ha, 2) : i == 1 ? pf4_lane(ha, 0) : pf4_lane(ha, 1);
		PhysF4 reach = pf4_madd(h1, ac[i2], h2 * ac[i1]);

		reach = pf4_madd(hb1, pf4_shuffle(ac[i], ac[i], 2, 0, 1, 3), reach);
		reach = pf4_madd(hb2, pf4_shuffle(ac[i], ac[i], 1, 2, 0, 3), reach);
		inv[i] = pf4_rsqrt(pf4_max(ll, least));
		along[i] = pf4_nmsub(d1, c[i2], d2 * c[i1]);
		/* parallel edges: a face's axis covers them */
		s[i] = pf4_select((pf4_abs(along[i]) - reach) * inv[i], never, pf4_above(least, ll));
	}
	most_e = pf4_max(pf4_max(s[0], s[1]), s[2]);
	if (phys_bits(pf4_above(most_e, margin)) & 14)
		return;

	most_a = pf4_most3(sa);
	most_b = pf4_most3(sb);
	most_e = pf4_most3(most_e);
	if (phys_bits(pf4_above(most_e, pf4_max(most_a, most_b) + pf4(PHYS_EDGE_TOLERANCE)))) {
		uint32_t j;
		PhysF4 cc, n;

		for (i = 0; i < 2 && !(~phys_bits(pf4_above(most_e, s[i])) & 14); i++)
			;
		j = pf4_where3(s[i], most_e);
		cc = pf4_lane(pf4_turn(c[i], j), 0);
		n = pf4_cross(ra[i], rb[j]) * pf4_lane(pf4_turn(inv[i], j), 0);
		n = pf4_select(n, zero - n, pf4_above(zero, pf4_lane(pf4_turn(along[i], j), 0)));
		phys_box_edges(ra, rb, ta, tb, ca, cb, ha, hb, i, j, cc, n, most_e, m);
	} else if (phys_bits(pf4_above(most_b, most_a + pf4(PHYS_FACE_TOLERANCE)))) {
		/* b's face turned to a */
		i = pf4_where3(sb, most_b);
		phys_box_face(rb, cb, hb, ha, t, zero - db, i,
					  pf4_select(one, pf4(-1.0f), pf4_above(pf4_lane(pf4_turn(db, i), 0), zero)), 0x40000000u | i << 28, m);
		pf4_store(m->normal, zero - pf4_load(m->normal));
	} else {
		i = pf4_where3(sa, most_a);
		phys_box_face(ra, ca, ha, hb, c, da, i,
					  pf4_select(one, pf4(-1.0f), pf4_above(zero, pf4_lane(pf4_turn(da, i), 0))), i << 28, m);
	}
}

/* two 16 bit numbers next to each other in memory */
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
#define PHYS_TWO(a, b)	((int32_t)((uint32_t)(a) << 16 | (b)))
#else
#define PHYS_TWO(a, b)	((int32_t)((uint32_t)(b) << 16 | (a)))
#endif

/* what a contact holds besides its points and normal, which are there (flip: from b to a) */
static inline void phys_finish_contact(const PhysBody *a, const PhysBody *b, uint16_t ia, uint16_t ib, int flip,
									   const PhysManifold *old, PhysManifold *m)
{
	const PhysF4 zero = pf4(0.0f), va = pf4_load(a->angular), vb = pf4_load(b->angular);	/* and the restitution */
	const PhysF4 friction = pf4_load(&a->linear_damping) * pf4_load(&b->linear_damping);	/* the fourth lane */
	const PhysF4 rub = friction * pf4_rsqrt(pf4_max(friction, pf4(1e-12f)));
	const PhysI4 head = { PHYS_TWO(ia, ib), (int32_t)m->count, 0, 0 };
	PhysF4 n = pf4_load(m->normal);

	pf4_store((float *)m, pf4_shuffle((PhysF4)head, pf4_shuffle(rub, pf4_max(va, vb), 3, 7, 3, 7), 0, 1, 4, 5));
	if (flip)
		n = zero - n;
	if (!old || !old->count) {
		const PhysF4 at = pf4_load(m->points[0].position);
		const PhysF4 fast = pf4_load(a->velocity) + pf4_cross(va, at - pf4_load(a->position)) - pf4_load(b->velocity) -
							pf4_cross(vb, at - pf4_load(b->position));

		pf4_store(m->normal, pf4_with(n, pf4_max(pf4_dot(fast, n), zero)));
	} else {
		/* the numbers of the old points, and what follows each: its impulses */
		const PhysI4 held = { (int32_t)old->count, (int32_t)old->count, (int32_t)old->count, (int32_t)old->count };
		const PhysI4 none = { -1, -1, -1, -1 }, places = { 0, 1, 2, 3 };
		const PhysF4 p0 = pf4_load((const float *)&old->points[0].id), p1 = pf4_load((const float *)&old->points[1].id);
		const PhysF4 p2 = pf4_load((const float *)&old->points[2].id), p3 = pf4_load((const float *)&old->points[3].id);
		const PhysI4 ids = (PhysI4)pf4_select((PhysF4)none,
											  pf4_shuffle(pf4_shuffle(p0, p1, 0, 4, 0, 4), pf4_shuffle(p2, p3, 0, 4, 0, 4), 0, 1, 4, 5),
											  phys_above_int(held, places));
		uint32_t i;

		pf4_store(m->normal, pf4_xyz(n));
		for (i = 0; i < PHYS_POINTS_MAX; i++) {		/* there are 4 places, used or not */
			float *to = (float *)&m->points[i].id;
			const PhysF4 now = pf4_load(to), same = (PhysF4)phys_same(ids, (PhysI4)pf4_lane(now, 0));
			PhysF4 v = pf4_select(now, p0, (PhysI4)pf4_lane(same, 0));

			v = pf4_select(v, p1, (PhysI4)pf4_lane(same, 1));
			v = pf4_select(v, p2, (PhysI4)pf4_lane(same, 2));
			pf4_store(to, pf4_select(v, p3, (PhysI4)pf4_lane(same, 3)));
		}
	}
}

/*
 * The contact of bodies ia and ib (a, b): fills in m, whose count is 0 when they do not touch.
 * old: the pair's contact of the last step, or 0: its impulses start the solver near the answer.
 * ground: when one is a PHYS_GROUND, the part of it under the other (0: none is).
 */
static inline void phys_collide(const PhysBody *a, const PhysBody *b, uint16_t ia, uint16_t ib, const PhysManifold *old,
								const PhysGround *ground, PhysManifold *m)
{
	const PhysBody *p = a, *q = b;
	int flip = 0;

	m->count = 0;

	/* the higher shape number first */
	if (a->shape < b->shape) {
		p = b;
		q = a;
		flip = 1;
	}
	if (p->shape == PHYS_GROUND) {
		if (ground && q->shape < PHYS_PLANE)
			phys_ground_body(ground, q, m);
	} else if (p->shape == PHYS_PLANE) {
		if (q->shape == PHYS_SPHERE)
			phys_plane_sphere(p, q, m);
		else if (q->shape == PHYS_BOX)
			phys_plane_box(p, q, m);
		else if (q->shape == PHYS_CAPSULE)
			phys_plane_capsule(p, q, m);
	} else if (p->shape == PHYS_BOX) {
		if (q->shape == PHYS_SPHERE)
			phys_box_sphere(p, q, m);
		else if (q->shape == PHYS_CAPSULE)
			phys_box_capsule(p, q, m);
		else
			phys_box_box(p, q, m);
	} else if (p->shape == PHYS_CAPSULE) {
		if (q->shape == PHYS_SPHERE)
			phys_capsule_sphere(p, q, m);
		else
			phys_capsule_capsule(p, q, m);
	} else {
		phys_sphere_sphere(p, q, m);
	}
	if (!m->count)
		return;
	phys_finish_contact(a, b, ia, ib, flip, old, m);
}

#endif
