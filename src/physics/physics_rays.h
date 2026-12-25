#ifndef NUCLEUS_PHYSICS_RAYS_H
#define NUCLEUS_PHYSICS_RAYS_H

/*
 * What a line from one point to another hits first. Every body has a sphere around it, kept four
 * by four: the line is compared with these, and only with the few bodies whose sphere it touches
 * itself. A body the line starts in is not hit.
 *
 * A ball going along the line hits what the line would hit if every body were bigger by the ball's
 * radius all round.
 */

#include "physics_ground.h"
#include "physics_math.h"
#include "physics_pairs.h"
#include "physics_types.h"
#include "physics_vec.h"

/* the spheres around four bodies: 64 bytes */
typedef struct PhysSpheres4 {
	PhysF4 x, y, z;
	PhysF4 rr;				/* the radius squared; -1: no body */
} PhysSpheres4;

/* the points from + t * along, t 0 to 1 */
typedef struct PhysRay {
	PhysV3 from, along;
	float inv_square;		/* 1 / along's length squared */
} PhysRay;

/* 0: the two are the same point, or not numbers */
static inline int phys_ray(PhysRay *r, PhysV3 from, PhysV3 to)
{
	const PhysV3 along = pv_sub(to, from);
	const float square = pv_dot(along, along);

	r->from = from;
	r->along = along;
	r->inv_square = square > 0.0f ? 1.0f / square : 0.0f;
	return square > 0.0f && square < 1e30f;
}

/* the square of the radius around a body's centre, with some room for rounding */
static inline float phys_ray_reach(const PhysBody *b)
{
	float r;

	if (b->shape >= PHYS_PLANE)
		return 1e30f;
	if (b->shape == PHYS_SPHERE)
		r = b->size[0];
	else if (b->shape == PHYS_CAPSULE)
		r = b->size[0] + b->size[1];
	else
		r = sqrtf(b->size[0] * b->size[0] + b->size[1] * b->size[1] + b->size[2] * b->size[2]);
	r = 1.001f * r + 0.001f;
	return r * r;
}

/* those of the four bodies that the line may hit before t = most: a bit each, as phys_bits() has them */
static inline uint32_t phys_ray_near(const PhysSpheres4 *s, const PhysRay *r, float most)
{
	const PhysF4 dx = pf4(r->along.x), dy = pf4(r->along.y), dz = pf4(r->along.z), end = pf4(most);
	const PhysF4 x = s->x - pf4(r->from.x), y = s->y - pf4(r->from.y), z = s->z - pf4(r->from.z);
	/* the line's point nearest to the centre, and how far that is */
	const PhysF4 at = pf4_max((x * dx + y * dy + z * dz) * pf4(r->inv_square), pf4(0.0f));
	const PhysF4 t = pf4_select(at, end, pf4_above(at, end));
	const PhysF4 ex = x - dx * t, ey = y - dy * t, ez = z - dz * t;

	return phys_bits(pf4_above(s->rr, ex * ex + ey * ey + ez * ez));
}

/* the same for a ball going along the line */
static inline uint32_t phys_ball_near(const PhysSpheres4 *s, const PhysRay *r, float radius, float most)
{
	PhysSpheres4 bigger = *s;
	const PhysF4 no = pf4(-1.0f);

	/* (a + b)^2 is no more than 2 (a^2 + b^2) */
	bigger.rr = pf4_select(no, (s->rr + pf4(radius * radius)) * pf4(2.0f), pf4_above(s->rr, pf4(0.0f)));
	return phys_ray_near(&bigger, r, most);
}

static inline int phys_ray_sphere(const PhysRay *r, PhysV3 centre, float radius, float most, float *t, PhysV3 *normal)
{
	const PhysV3 from = pv_sub(r->from, centre);
	const float nearest = -pv_dot(from, r->along) * r->inv_square;
	const PhysV3 e = pv_madd(from, r->along, nearest);
	const float in = radius * radius - pv_dot(e, e);
	float at;

	if (in <= 0.0f || pv_dot(from, from) <= radius * radius)
		return 0;
	at = nearest - sqrtf(in * r->inv_square);
	if (at < 0.0f || at >= most)
		return 0;
	*t = at;
	*normal = pv_scale(pv_madd(from, r->along, at), 1.0f / radius);
	return 1;
}

static inline int phys_ray_capsule(const PhysRay *r, PhysV3 centre, PhysV3 axis, float radius, float half, float most, float *t,
								   PhysV3 *normal)
{
	const PhysV3 from = pv_sub(r->from, centre);
	const float f = pv_dot(from, axis), d = pv_dot(r->along, axis);
	/* its line's distance from the start; what of both lies across it */
	const PhysV3 off = pv_madd(from, axis, -pf_clamp(f, -half, half));
	const PhysV3 across = pv_madd(from, axis, -f), going = pv_madd(r->along, axis, -d);
	const float square = pv_dot(going, going);
	int hit;

	if (pv_dot(off, off) <= radius * radius)
		return 0;
	if (square * r->inv_square > 1e-8f) {
		const float nearest = -pv_dot(across, going) / square;
		const PhysV3 e = pv_madd(across, going, nearest);
		const float in = radius * radius - pv_dot(e, e);

		if (in <= 0.0f)
			return 0;
		else {
			const float at = nearest - sqrtf(in / square);

			if (pf_abs(f + at * d) <= half) {
				if (at < 0.0f || at >= most)
					return 0;
				*t = at;
				*normal = pv_scale(pv_madd(across, going, at), 1.0f / radius);
				return 1;
			}
		}
	}
	/* not between the round ends: one of them, or nothing */
	hit = phys_ray_sphere(r, pv_madd(centre, axis, half), radius, most, t, normal);
	return phys_ray_sphere(r, pv_madd(centre, axis, -half), radius, hit ? *t : most, t, normal) || hit;
}

static inline int phys_ray_box(const PhysRay *r, PhysV3 centre, const PhysM3 *axes, const float *half, float most, float *t,
							   PhysV3 *normal)
{
	const PhysV3 from = pm_tmul(axes, pv_sub(r->from, centre)), along = pm_tmul(axes, r->along);
	float in = -1.0f, out = most, side = 1.0f;	/* into the last of the three slabs, out of the first */
	int i, axis = 0;

	for (i = 0; i < 3; i++) {
		const float f = pv_get(from, i), d = pv_get(along, i), h = half[i];
		float inv, a, b;

		if (pf_abs(d) < 1e-20f) {
			if (pf_abs(f) >= h)
				return 0;
			continue;
		}
		inv = 1.0f / d;
		a = ((d > 0.0f ? -h : h) - f) * inv;
		b = ((d > 0.0f ? h : -h) - f) * inv;
		if (a > in) {
			in = a;
			axis = i;
			side = d > 0.0f ? -1.0f : 1.0f;
		}
		out = pf_min(out, b);
	}
	if (in < 0.0f || in >= out)
		return 0;
	*t = in;
	*normal = pv_scale(axes->c[axis], side);
	return 1;
}

/* A ball at a box: the line at the box with round edges, radius bigger. */
static inline int phys_ball_box(const PhysRay *r, PhysV3 centre, const PhysM3 *axes, const float *half, float radius, float most,
								float *t, PhysV3 *normal)
{
	static const PhysV3 unit[3] = { { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } };
	const PhysV3 from = pm_tmul(axes, pv_sub(r->from, centre)), along = pm_tmul(axes, r->along);
	const PhysRay local = { from, along, r->inv_square };
	float in = 0.0f, out = most, side = 1.0f, square = 0.0f;
	int i, k, axis = -1, beside = 0, hit = 0;
	PhysV3 at;

	for (i = 0; i < 3; i++) {
		const float d = pf_abs(pv_get(from, i)) - half[i];

		square += d > 0.0f ? d * d : 0.0f;
	}
	if (square <= radius * radius)
		return 0;
	/* into the box that is bigger with sharp edges */
	for (i = 0; i < 3; i++) {
		const float f = pv_get(from, i), d = pv_get(along, i), h = half[i] + radius;
		float inv, a, b;

		if (pf_abs(d) < 1e-20f) {
			if (pf_abs(f) >= h)
				return 0;
			continue;
		}
		inv = 1.0f / d;
		a = ((d > 0.0f ? -h : h) - f) * inv;
		b = ((d > 0.0f ? h : -h) - f) * inv;
		if (a > in) {
			in = a;
			axis = i;
			side = d > 0.0f ? -1.0f : 1.0f;
		}
		out = pf_min(out, b);
	}
	if (in >= out)
		return 0;
	at = pv_madd(from, along, in);
	for (i = 0; i < 3; i++)
		beside += i != axis && pf_abs(pv_get(at, i)) > half[i];
	if (axis >= 0 && !beside) {		/* a face */
		*t = in;
		*normal = pv_scale(axes->c[axis], side);
		return 1;
	}
	/* not one of the faces, so an edge, or nothing */
	for (i = 0; i < 3; i++) {
		const int u = (i + 1) % 3, v = (i + 2) % 3;

		for (k = 0; k < 4; k++) {
			const PhysV3 edge = pv_madd(pv_scale(unit[u], k & 1 ? half[u] : -half[u]), unit[v], k & 2 ? half[v] : -half[v]);
			PhysV3 n;

			if (phys_ray_capsule(&local, edge, unit[i], radius, half[i], most, t, &n)) {
				most = *t;
				*normal = pm_mul(axes, n);
				hit = 1;
			}
		}
	}
	return hit;
}

static inline int phys_ray_plane(const PhysRay *r, PhysV3 n, float offset, float most, float *t)
{
	const float above = pv_dot(n, r->from) - offset, towards = -pv_dot(n, r->along);

	if (above <= 0.0f || towards <= 0.0f || above >= most * towards)
		return 0;
	*t = above / towards;
	return 1;
}

/* Along the line, from one edge of the grid to the next: the ground between two is straight, so the
 * line goes in where its height over the ground changes sign. */
static inline int phys_ray_ground(const PhysRay *r, const PhysBody *b, float most, float *t, PhysV3 *normal)
{
	const float *heights = phys_ground_heights(b), inv = 1.0f / b->size[0];
	const uint32_t row = b->points & 0xffff;
	const int32_t w = (int32_t)row - 1, d = (int32_t)(b->points >> 16) - 1;
	/* in the grid's squares; the third: along the diagonals' step */
	const float fx = (r->from.x - b->position[0]) * inv, fz = (r->from.z - b->position[2]) * inv;
	const float dx = r->along.x * inv, dz = r->along.z * inv, dy = r->along.y;
	const float top = b->size[1] - r->from.y + 0.01f * b->size[0];	/* a little over it */
	const float from[3] = { fx, fz, fx + fz }, along[3] = { dx, dz, dx + dz };
	const float side[2] = { (float)w, (float)d };
	float in = 0.0f, out = most, next[3], every[3], before = 0.0f;
	int i, started = 0;

	/* where it is over the ground, and not above all of it */
	for (i = 0; i < 2; i++) {
		if (pf_abs(along[i]) < 1e-12f) {
			if (from[i] < 0.0f || from[i] > side[i])
				return 0;
		} else {
			const float p = -from[i] / along[i], q = (side[i] - from[i]) / along[i];

			in = pf_max(in, pf_min(p, q));
			out = pf_min(out, pf_max(p, q));
		}
	}
	if (dy < 0.0f)
		in = pf_max(in, top / dy);
	else if (top < 0.0f)
		return 0;
	else if (dy > 0.0f)
		out = pf_min(out, top / dy);
	if (!(in < out))
		return 0;
	for (i = 0; i < 3; i++) {
		if (pf_abs(along[i]) < 1e-12f) {
			next[i] = every[i] = 1e30f;
		} else {
			const float at = from[i] + in * along[i], whole = along[i] > 0.0f ? floorf(at) + 1.0f : ceilf(at) - 1.0f;

			every[i] = 1.0f / pf_abs(along[i]);
			next[i] = (whole - from[i]) / along[i];
		}
	}
	while (in < out) {
		const float to = pf_max(in, pf_min(out, pf_min(next[0], pf_min(next[1], next[2])))), mid = 0.5f * (in + to);
		const float x = fx + mid * dx, z = fz + mid * dz;
		const int32_t ix = (int32_t)pf_clamp(x, 0.0f, (float)(w - 1)), iz = (int32_t)pf_clamp(z, 0.0f, (float)(d - 1));
		const float *h = heights + (uint32_t)iz * row + (uint32_t)ix;
		const int first = x - (float)ix + z - (float)iz <= 1.0f;
		const float gx = first ? h[1] - h[0] : h[row + 1] - h[row], gz = first ? h[row] - h[0] : h[row + 1] - h[1];
		const float base = first ? h[0] : h[row + 1] - gx - gz;		/* at the square's first corner */
		const float over = r->from.y - b->position[1] - base - (fx - (float)ix) * gx - (fz - (float)iz) * gz;
		const float rise = dy - dx * gx - dz * gz;
		const float a = over + in * rise, e = over + to * rise;

		if (!started && a <= 0.0f)
			return 0;		/* from within the ground */
		started = 1;
		if (e <= 0.0f || (a <= 0.0f && before > 0.0f)) {
			const float at = a > 0.0f && a > e ? in + (to - in) * a / (a - e) : in;

			if (at >= most)
				return 0;
			*t = at;
			*normal = pv3(-gx * inv, 1.0f, -gz * inv);
			*normal = pv_scale(*normal, 1.0f / sqrtf(pv_dot(*normal, *normal)));
			return 1;
		}
		before = e;
		for (i = 0; i < 3; i++)
			if (next[i] <= to)
				next[i] += every[i];
		in = to;
		if (to >= out)
			break;
	}
	return 0;
}

/* the body, at a place of its own: whether the line hits it before t = most; where, and the
 * surface's unit normal there */
static inline int phys_ray_body(const PhysRay *r, const PhysBody *b, const float *position, const float *rotation, float most,
								float *t, PhysV3 *normal)
{
	if (b->shape == PHYS_GROUND)
		return phys_ray_ground(r, b, most, t, normal);
	if (b->shape == PHYS_PLANE) {
		*normal = pv_load(b->size);
		return phys_ray_plane(r, *normal, b->size_w, most, t);
	}
	if (b->shape == PHYS_BOX) {
		const PhysM3 axes = pm_from_quat(rotation);

		return phys_ray_box(r, pv_load(position), &axes, b->size, most, t, normal);
	}
	if (b->shape == PHYS_CAPSULE)
		return phys_ray_capsule(r, pv_load(position), pm_from_quat(rotation).c[1], b->size[0], b->size[1], most, t, normal);
	return phys_ray_sphere(r, pv_load(position), b->size[0], most, t, normal);
}

/* the same for a ball going along the line; the ground stops its lowest point */
static inline int phys_ball_body(const PhysRay *r, float radius, const PhysBody *b, const float *position, const float *rotation,
								 float most, float *t, PhysV3 *normal)
{
	if (b->shape == PHYS_GROUND) {
		PhysRay lowest = *r;

		lowest.from.y -= radius;
		return phys_ray_ground(&lowest, b, most, t, normal);
	}
	if (b->shape == PHYS_PLANE) {
		*normal = pv_load(b->size);
		return phys_ray_plane(r, *normal, b->size_w + radius, most, t);
	}
	if (b->shape == PHYS_BOX) {
		const PhysM3 axes = pm_from_quat(rotation);

		return phys_ball_box(r, pv_load(position), &axes, b->size, radius, most, t, normal);
	}
	if (b->shape == PHYS_CAPSULE)
		return phys_ray_capsule(r, pv_load(position), pm_from_quat(rotation).c[1], b->size[0] + radius, b->size[1], most, t, normal);
	return phys_ray_sphere(r, pv_load(position), b->size[0] + radius, most, t, normal);
}

#endif
