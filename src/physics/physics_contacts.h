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

#include "physics_math.h"
#include "physics_types.h"

/* a point of the incident face, in the reference face's axes */
typedef struct PhysClip {
	float u, v;
	float separation;
	uint32_t id;
} PhysClip;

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

/* A capsule's line against something along the normal n, from that to the capsule: the points at
 * the line's places lo and hi (each if it is near enough), and at best unless one of these is as
 * deep. at: the separation at the line's middle, slope: its change along the line. */
static inline void phys_capsule_points(PhysManifold *m, PhysV3 c, PhysV3 u, float radius, PhysV3 n, float at, float slope, float lo,
									   float hi, float best)
{
	const float s[3] = { lo, hi, best };
	float deepest = 1e30f;
	uint32_t i;

	pv_store(m->normal, n);
	for (i = 0; i < 3; i++) {
		const float d = at + slope * s[i];

		if (d > PHYS_MARGIN || (i == 1 && hi - lo < 1e-3f) || (i == 2 && d > deepest - 0.001f))
			continue;
		deepest = pf_min(deepest, d);
		phys_point(m, pv_madd(pv_madd(c, u, s[i]), n, -(radius + 0.5f * d)), d, i + 1);
	}
}

static inline void phys_plane_capsule(const PhysBody *plane, const PhysBody *capsule, PhysManifold *m)
{
	const PhysV3 n = pv_load(plane->size), c = pv_load(capsule->position), u = pm_from_quat(capsule->rotation).c[1];
	const float slope = pv_dot(n, u), h = capsule->size[1];

	phys_capsule_points(m, c, u, capsule->size[0], n, pv_dot(n, c) - plane->size_w - capsule->size[0], slope, -h, h,
						slope > 0.0f ? -h : h);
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

static inline void phys_capsule_capsule(const PhysBody *a, const PhysBody *b, PhysManifold *m)
{
	const PhysV3 ca = pv_load(a->position), cb = pv_load(b->position), d = pv_sub(ca, cb);
	const PhysV3 u = pm_from_quat(a->rotation).c[1], v = pm_from_quat(b->rotation).c[1];
	const float ha = a->size[1], hb = b->size[1], r = a->size[0] + b->size[0];
	const float uv = pv_dot(u, v), du = pv_dot(d, u), dv = pv_dot(d, v), apart = 1.0f - uv * uv;
	float s, t, dist, lo, hi;
	PhysV3 e, n, x;

	/* the lines' places nearest to each other: s on b's, t on a's */
	s = apart > 1e-6f ? pf_clamp((dv - uv * du) / apart, -hb, hb) : 0.0f;
	t = pf_clamp(uv * s - du, -ha, ha);
	s = pf_clamp(uv * t + dv, -hb, hb);
	e = pv_sub(pv_madd(cb, v, s), pv_madd(ca, u, t));
	dist = sqrtf(pv_dot(e, e));
	if (dist > r + PHYS_MARGIN)
		return;
	if (dist > 1e-6f) {
		n = pv_scale(e, 1.0f / dist);
	} else if (apart > 1e-6f) {	/* the lines cross */
		n = pv_scale(pv_cross(u, v), 1.0f / sqrtf(apart));
		if (pv_dot(n, d) > 0.0f)
			n = pv_neg(n);
	} else {
		pv_basis(u, &n, &x);
	}
	/* side by side: the stretch of b's line beside a's */
	lo = hi = s;
	if (apart < 0.002f) {
		lo = pf_max(dv - ha, -hb);
		hi = pf_min(dv + ha, hb);
		if (lo > hi)
			lo = hi = s;
	}
	if (lo == hi)
		phys_capsule_points(m, cb, v, b->size[0], n, dist - r, 0.0f, s, s, s);
	else	/* the separation along n of the points side by side */
		phys_capsule_points(m, cb, v, b->size[0], n, du * pv_dot(n, u) - pv_dot(n, d) - r, pv_dot(n, v) - uv * pv_dot(n, u), lo, hi, s);
}

/* how fast the distance from a box to a line's place s changes there, times that distance */
static inline float phys_line_box_slope(const float *c, const float *u, const float *half, float s)
{
	float sum = 0.0f;
	int i;

	for (i = 0; i < 3; i++) {
		const float p = c[i] + s * u[i];

		sum += u[i] * (p - pf_clamp(p, -half[i], half[i]));
	}
	return sum;
}

static inline void phys_box_capsule(const PhysBody *box, const PhysBody *capsule, PhysManifold *m)
{
	const PhysM3 r = pm_from_quat(box->rotation);
	const PhysV3 centre = pv_load(capsule->position), axis = pm_from_quat(capsule->rotation).c[1];
	const PhysV3 cl = pm_tmul(&r, pv_sub(centre, pv_load(box->position))), ul = pm_tmul(&r, axis);
	const float c[3] = { cl.x, cl.y, cl.z }, u[3] = { ul.x, ul.y, ul.z };
	const float *half = box->size;
	const float radius = capsule->size[0], h = capsule->size[1];
	float n[3], lo = -h, hi = h, glo, ghi, best, dd = 0.0f, dist = 1e30f, at, slope;
	int i, face = 0, along = -1;

	/* The line's place nearest to the box: the distance only falls, then only rises along the line,
	 * and between the box's planes its square is a parabola. */
	for (i = 0; i < 6; i++) {
		const float d = u[i >> 1];

		if (pf_abs(d) > 1e-6f) {
			const float s = ((i & 1 ? half[i >> 1] : -half[i >> 1]) - c[i >> 1]) / d;

			if (s > lo && s < hi) {
				const float g = phys_line_box_slope(c, u, half, s);

				if (g < 0.0f)
					lo = s;
				else if (g > 0.0f)
					hi = s;
				else
					lo = hi = s;
			}
		}
	}
	glo = phys_line_box_slope(c, u, half, lo);
	ghi = phys_line_box_slope(c, u, half, hi);
	if (glo >= 0.0f && ghi <= 0.0f)
		best = 0.5f * (lo + hi);	/* as near everywhere between */
	else
		best = glo >= 0.0f ? lo : ghi <= 0.0f ? hi : lo - (hi - lo) * glo / (ghi - glo);

	for (i = 0; i < 3; i++) {
		const float p = c[i] + best * u[i];

		n[i] = p - pf_clamp(p, -half[i], half[i]);
		dd += n[i] * n[i];
	}
	if (dd > (radius + PHYS_MARGIN) * (radius + PHYS_MARGIN))
		return;
	if (dd > 1e-10f) {
		dist = sqrtf(dd);
		for (i = 0; i < 3; i++)
			n[i] /= dist;
	} else {
		/* the line runs through the box: out the shortest way, through a face or over an edge */
		float most = -1e30f;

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
					best = pf_clamp(((n[j] < 0.0f ? -half[j] : half[j]) - c[j]) * u[j] / ll +
										((n[k] < 0.0f ? -half[k] : half[k]) - c[k]) * u[k] / ll, -h, h);
				}
			}
		}
	}

	for (i = 1; i < 3; i++)
		if (pf_abs(n[i]) > pf_abs(n[face]))
			face = i;
	lo = -h;
	hi = h;
	if (pf_abs(n[face]) > 0.996f) {
		/* (nearly) square to a face: the stretch of the line over it */
		for (i = 0; i < 3; i++) {
			if (i == face)
				continue;
			if (pf_abs(u[i]) > 1e-6f) {
				const float s = c[i] / u[i], w = half[i] / pf_abs(u[i]);

				lo = pf_max(lo, -s - w);
				hi = pf_min(hi, -s + w);
			} else if (pf_abs(c[i]) > half[i]) {
				hi = lo - 1.0f;
			}
		}
		if (lo <= hi) {
			const float side = n[face] < 0.0f ? -1.0f : 1.0f, low = side * u[face] > 0.0f ? lo : hi;

			/* not when what is nearest lies beside the face */
			if (side * (c[face] + low * u[face]) - half[face] < dist + 0.002f) {
				n[face] = side;
				n[face == 2 ? 0 : face + 1] = n[face == 0 ? 2 : face - 1] = 0.0f;
				best = low;
				along = face;
			}
		}
	}
	if (along < 0) {
		/* over an edge: the stretch along it, if the line goes the same way; else a point */
		for (i = 0; i < 3; i++)
			if (pf_abs(n[i]) < 1e-3f && pf_abs(u[i]) > 0.999f) {
				along = i;
				lo = pf_max(-h, -c[i] * u[i] - half[i]);
				hi = pf_min(h, -c[i] * u[i] + half[i]);
			}
		if (along < 0 || lo > hi)
			lo = hi = best;
	}
	at = n[0] * c[0] + n[1] * c[1] + n[2] * c[2] - radius -
		 (half[0] * pf_abs(n[0]) + half[1] * pf_abs(n[1]) + half[2] * pf_abs(n[2]));
	slope = n[0] * u[0] + n[1] * u[1] + n[2] * u[2];
	phys_capsule_points(m, centre, axis, radius, pm_mul(&r, pv3(n[0], n[1], n[2])), at, slope, lo, hi, best);
}

/* the 4 of n points that hold the pair best: the deepest, the farthest from it, and the farthest
 * on either side of the line between them. Returns how many are left, in p's first places */
static inline uint32_t phys_reduce(PhysClip *p, uint32_t n)
{
	PhysClip out[4];
	uint32_t i, i0 = 0, i1 = 0, i2 = 0, i3 = 0, k = 0;
	float best, hi = 0.0f, lo = 0.0f;

	if (n <= 4)
		return n;
	for (i = 1; i < n; i++)
		if (p[i].separation < p[i0].separation)
			i0 = i;
	best = -1.0f;
	for (i = 0; i < n; i++) {
		const float du = p[i].u - p[i0].u, dv = p[i].v - p[i0].v, d = du * du + dv * dv;
		if (d > best) {
			best = d;
			i1 = i;
		}
	}
	i2 = i3 = i0;
	for (i = 0; i < n; i++) {
		const float area = (p[i1].u - p[i0].u) * (p[i].v - p[i0].v) - (p[i1].v - p[i0].v) * (p[i].u - p[i0].u);
		if (area > hi) {
			hi = area;
			i2 = i;
		}
		if (area < lo) {
			lo = area;
			i3 = i;
		}
	}
	out[k++] = p[i0];
	if (i1 != i0)
		out[k++] = p[i1];
	if (i2 != i0)
		out[k++] = p[i2];
	if (i3 != i0)
		out[k++] = p[i3];
	for (i = 0; i < k; i++)
		p[i] = out[i];
	return k;
}

static inline void phys_plane_box(const PhysBody *plane, const PhysBody *box, PhysManifold *m)
{
	const PhysM3 r = pm_from_quat(box->rotation);
	const PhysV3 n = pv_load(plane->size), c = pv_load(box->position);
	PhysV3 t1, t2;
	PhysClip p[8];
	uint32_t i, k = 0;

	pv_basis(n, &t1, &t2);
	for (i = 0; i < 8; i++) {
		const PhysV3 v = pm_mul(&r, pv3(i & 1 ? box->size[0] : -box->size[0], i & 2 ? box->size[1] : -box->size[1],
										i & 4 ? box->size[2] : -box->size[2]));
		const float s = pv_dot(n, v) + pv_dot(n, c) - plane->size_w;

		if (s > PHYS_MARGIN)
			continue;
		p[k].u = pv_dot(t1, v);
		p[k].v = pv_dot(t2, v);
		p[k].separation = s;
		p[k++].id = i;
	}
	if (!k)
		return;
	k = phys_reduce(p, k);
	pv_store(m->normal, n);
	for (i = 0; i < k; i++) {
		const float up = plane->size_w - pv_dot(n, c) + 0.5f * p[i].separation;
		phys_point(m, pv_madd(pv_madd(pv_madd(c, t1, p[i].u), t2, p[i].v), n, up), p[i].separation, p[i].id);
	}
}

/* a quad clipped by 4 planes has 8 corners at most; room for more in case rounding adds some */
#define PHYS_CLIP_MAX	12

/* clips the polygon p of n points to s * coordinate <= limit; the coordinate is v, or u */
static inline uint32_t phys_clip(const PhysClip *p, uint32_t n, PhysClip *out, int along_v, float s, float limit,
								 uint32_t plane)
{
	uint32_t i, k = 0;

	for (i = 0; i < n && k + 2 <= PHYS_CLIP_MAX; i++) {
		const PhysClip *a = &p[i], *b = &p[i + 1 < n ? i + 1 : 0];
		const float da = s * (along_v ? a->v : a->u) - limit, db = s * (along_v ? b->v : b->u) - limit;

		if (da <= 0.0f)
			out[k++] = *a;
		if ((da < 0.0f && db > 0.0f) || (da > 0.0f && db < 0.0f)) {
			const float t = da / (da - db);

			out[k].u = a->u + t * (b->u - a->u);
			out[k].v = a->v + t * (b->v - a->v);
			out[k].separation = a->separation + t * (b->separation - a->separation);
			/* from the edge's two ends and the plane: the same crossing gets the same number */
			out[k++].id = ((a->id * 37u + b->id) * 5u + plane + 11u) & 0xffffffu;
		}
	}
	return k;
}

/* box ref's face along its axis (sign: which one) against the face of inc turned to it */
static inline void phys_box_face(const PhysM3 *rr, PhysV3 rc, const float *rh, const PhysM3 *ri, PhysV3 ic, const float *ih,
								 int axis, float sign, uint32_t code, PhysManifold *m)
{
	const int ju = axis == 2 ? 0 : axis + 1, jv = axis == 0 ? 2 : axis - 1;
	const PhysV3 n = pv_scale(rr->c[axis], sign), u = rr->c[ju], v = rr->c[jv];
	const PhysV3 d = pv_sub(ic, rc);
	PhysClip p[PHYS_CLIP_MAX], q[PHYS_CLIP_MAX];
	uint32_t i, k = 0, count;
	int face = 0, iu, iv;
	float most = -1.0f, side;
	PhysV3 fc, eu, ev;

	for (i = 0; i < 3; i++) {
		const float c = pf_abs(pv_dot(n, ri->c[i]));
		if (c > most) {
			most = c;
			face = (int)i;
		}
	}
	side = pv_dot(n, ri->c[face]) > 0.0f ? -1.0f : 1.0f;
	iu = face == 2 ? 0 : face + 1;
	iv = face == 0 ? 2 : face - 1;
	fc = pv_madd(d, ri->c[face], side * ih[face]);
	eu = pv_scale(ri->c[iu], ih[iu]);
	ev = pv_scale(ri->c[iv], ih[iv]);
	for (i = 0; i < 4; i++) {
		/* around the face: (-, -), (+, -), (+, +), (-, +) */
		const PhysV3 w = pv_madd(pv_madd(fc, eu, i == 1 || i == 2 ? 1.0f : -1.0f), ev, i >= 2 ? 1.0f : -1.0f);

		p[i].u = pv_dot(u, w);
		p[i].v = pv_dot(v, w);
		p[i].separation = pv_dot(n, w) - rh[axis];
		p[i].id = i + 1;
	}
	count = phys_clip(p, 4, q, 0, 1.0f, rh[ju], 0);
	count = phys_clip(q, count, p, 0, -1.0f, rh[ju], 1);
	count = phys_clip(p, count, q, 1, 1.0f, rh[jv], 2);
	count = phys_clip(q, count, p, 1, -1.0f, rh[jv], 3);
	for (i = 0; i < count; i++)
		if (p[i].separation <= PHYS_MARGIN)
			p[k++] = p[i];
	k = phys_reduce(p, k);
	for (i = 0; i < k; i++) {
		const PhysV3 w = pv_madd(pv_madd(pv_madd(rc, u, p[i].u), v, p[i].v), n, rh[axis] + 0.5f * p[i].separation);
		phys_point(m, w, p[i].separation, p[i].id | code | (uint32_t)(face * 2 + (side > 0.0f)) << 24);
	}
}

static inline void phys_box_box(const PhysBody *a, const PhysBody *b, PhysManifold *m)
{
	const PhysM3 ra = pm_from_quat(a->rotation), rb = pm_from_quat(b->rotation);
	const PhysV3 ca = pv_load(a->position), cb = pv_load(b->position), d = pv_sub(cb, ca);
	const float *ha = a->size, *hb = b->size;
	float c[3][3], ac[3][3], da[3], db[3];
	float sa = -1e30f, sb = -1e30f, se = -1e30f, sf;
	int i, j, ia = 0, ib = 0, ei = 0, ej = 0;
	PhysV3 en = { 0.0f, 0.0f, 0.0f };

	for (i = 0; i < 3; i++) {
		da[i] = pv_dot(d, ra.c[i]);
		db[i] = pv_dot(d, rb.c[i]);
		for (j = 0; j < 3; j++) {
			c[i][j] = pv_dot(ra.c[i], rb.c[j]);
			ac[i][j] = pf_abs(c[i][j]);
		}
	}
	for (i = 0; i < 3; i++) {
		const float s = pf_abs(da[i]) - ha[i] - (hb[0] * ac[i][0] + hb[1] * ac[i][1] + hb[2] * ac[i][2]);
		if (s > sa) {
			sa = s;
			ia = i;
		}
	}
	if (sa > PHYS_MARGIN)
		return;
	for (j = 0; j < 3; j++) {
		const float s = pf_abs(db[j]) - hb[j] - (ha[0] * ac[0][j] + ha[1] * ac[1][j] + ha[2] * ac[2][j]);
		if (s > sb) {
			sb = s;
			ib = j;
		}
	}
	if (sb > PHYS_MARGIN)
		return;
	for (i = 0; i < 3; i++) {
		const int i1 = i == 2 ? 0 : i + 1, i2 = i == 0 ? 2 : i - 1;

		for (j = 0; j < 3; j++) {
			const int j1 = j == 2 ? 0 : j + 1, j2 = j == 0 ? 2 : j - 1;
			const float ll = 1.0f - c[i][j] * c[i][j];
			float inv, along, s;

			if (ll < 1e-3f)
				continue;	/* parallel edges: a face's axis covers them */
			inv = 1.0f / sqrtf(ll);
			/* d . (Ai x Bj), Bj in a's axes */
			along = (da[i2] * c[i1][j] - da[i1] * c[i2][j]) * inv;
			s = pf_abs(along) - (ha[i1] * ac[i2][j] + ha[i2] * ac[i1][j] + hb[j1] * ac[i][j2] + hb[j2] * ac[i][j1]) * inv;
			if (s > PHYS_MARGIN)
				return;
			if (s > se) {
				se = s;
				ei = i;
				ej = j;
				en = pv_scale(pv_cross(ra.c[i], rb.c[j]), along < 0.0f ? -inv : inv);
			}
		}
	}

	sf = pf_max(sa, sb);
	if (se > sf + PHYS_EDGE_TOLERANCE) {
		/* the edges nearest to each other, and the points of their lines that are */
		PhysV3 pa = ca, pb = cb, w;
		const float cc = c[ei][ej];
		float ta, tb, wa, wb;
		uint32_t id = 0x80000000u | (uint32_t)(ei * 3 + ej) << 8;

		for (i = 0; i < 3; i++) {
			if (i != ei) {
				const int up = pv_dot(ra.c[i], en) > 0.0f;
				pa = pv_madd(pa, ra.c[i], up ? ha[i] : -ha[i]);
				id |= (uint32_t)up << i;
			}
			if (i != ej) {
				const int up = pv_dot(rb.c[i], en) < 0.0f;
				pb = pv_madd(pb, rb.c[i], up ? hb[i] : -hb[i]);
				id |= (uint32_t)up << (i + 3);
			}
		}
		w = pv_sub(pb, pa);
		wa = pv_dot(w, ra.c[ei]);
		wb = pv_dot(w, rb.c[ej]);
		ta = (wa - cc * wb) / (1.0f - cc * cc);
		tb = (cc * wa - wb) / (1.0f - cc * cc);
		pa = pv_madd(pa, ra.c[ei], pf_clamp(ta, -ha[ei], ha[ei]));
		pb = pv_madd(pb, rb.c[ej], pf_clamp(tb, -hb[ej], hb[ej]));
		pv_store(m->normal, en);
		phys_point(m, pv_scale(pv_add(pa, pb), 0.5f), se, id);
	} else if (sb > sa + PHYS_FACE_TOLERANCE) {
		const float sign = db[ib] > 0.0f ? -1.0f : 1.0f;	/* b's face turned to a */

		pv_store(m->normal, pv_scale(rb.c[ib], -sign));
		phys_box_face(&rb, cb, hb, &ra, ca, ha, ib, sign, 0x40000000u | (uint32_t)ib << 28, m);
	} else {
		const float sign = da[ia] < 0.0f ? -1.0f : 1.0f;

		pv_store(m->normal, pv_scale(ra.c[ia], sign));
		phys_box_face(&ra, ca, ha, &rb, cb, hb, ia, sign, (uint32_t)ia << 28, m);
	}
}

/*
 * The contact of bodies ia and ib (a, b): fills in m, whose count is 0 when they do not touch.
 * old: the pair's contact of the last step, or 0: its impulses start the solver near the answer.
 */
static inline void phys_collide(const PhysBody *a, const PhysBody *b, uint16_t ia, uint16_t ib, const PhysManifold *old,
								PhysManifold *m)
{
	const PhysBody *p = a, *q = b;
	int flip = 0;
	uint32_t i, j, used = 0;

	m->a = ia;
	m->b = ib;
	m->count = 0;
	m->friction = sqrtf(a->friction * b->friction);
	m->restitution = pf_max(a->restitution, b->restitution);
	m->normal[0] = m->normal[1] = m->normal[2] = 0.0f;
	m->hit = 0.0f;

	/* the higher shape number first */
	if (a->shape < b->shape) {
		p = b;
		q = a;
		flip = 1;
	}
	if (p->shape == PHYS_PLANE) {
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
	if (flip)
		pv_store(m->normal, pv_neg(pv_load(m->normal)));
	if ((!old || !old->count) && m->count) {
		const PhysV3 at = pv_load(m->points[0].position);
		const PhysV3 va = pv_add(pv_load(a->velocity), pv_cross(pv_load(a->angular), pv_sub(at, pv_load(a->position))));
		const PhysV3 vb = pv_add(pv_load(b->velocity), pv_cross(pv_load(b->angular), pv_sub(at, pv_load(b->position))));

		m->hit = pf_max(pv_dot(pv_sub(va, vb), pv_load(m->normal)), 0.0f);
	}
	if (!old)
		return;
	for (i = 0; i < m->count; i++) {
		for (j = 0; j < old->count; j++) {
			if (m->points[i].id != old->points[j].id || (used & (1u << j)))
				continue;
			m->points[i].normal_impulse = old->points[j].normal_impulse;
			m->points[i].tangent_impulse[0] = old->points[j].tangent_impulse[0];
			m->points[i].tangent_impulse[1] = old->points[j].tangent_impulse[1];
			used |= 1u << j;
			break;
		}
	}
}

#endif
