#ifndef NUCLEUS_PHYSICS_MATH_H
#define NUCLEUS_PHYSICS_MATH_H

/* Small vector maths for the physics core: plain C, the same on the PPU, the SPU and the PC. */

#include <math.h>

typedef struct PhysV3 {
	float x, y, z;
} PhysV3;

/* columns: a rotation's columns are the body's axes in the world */
typedef struct PhysM3 {
	PhysV3 c[3];
} PhysM3;

static inline PhysV3 pv3(float x, float y, float z)
{
	PhysV3 r = { x, y, z };
	return r;
}

static inline PhysV3 pv_load(const float *p) { return pv3(p[0], p[1], p[2]); }

static inline void pv_store(float *p, PhysV3 v)
{
	p[0] = v.x;
	p[1] = v.y;
	p[2] = v.z;
}

static inline PhysV3 pv_add(PhysV3 a, PhysV3 b) { return pv3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline PhysV3 pv_sub(PhysV3 a, PhysV3 b) { return pv3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline PhysV3 pv_neg(PhysV3 a) { return pv3(-a.x, -a.y, -a.z); }
static inline PhysV3 pv_scale(PhysV3 a, float s) { return pv3(a.x * s, a.y * s, a.z * s); }
/* a + b * s */
static inline PhysV3 pv_madd(PhysV3 a, PhysV3 b, float s) { return pv3(a.x + b.x * s, a.y + b.y * s, a.z + b.z * s); }
static inline float pv_dot(PhysV3 a, PhysV3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

static inline PhysV3 pv_cross(PhysV3 a, PhysV3 b)
{
	return pv3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

static inline float pv_get(PhysV3 a, int i) { return i == 0 ? a.x : i == 1 ? a.y : a.z; }
static inline float pf_abs(float a) { return a < 0.0f ? -a : a; }
static inline float pf_min(float a, float b) { return a < b ? a : b; }
static inline float pf_max(float a, float b) { return a > b ? a : b; }
static inline float pf_clamp(float a, float lo, float hi) { return a < lo ? lo : a > hi ? hi : a; }

static inline PhysV3 pm_mul(const PhysM3 *m, PhysV3 v)
{
	return pv_madd(pv_madd(pv_scale(m->c[0], v.x), m->c[1], v.y), m->c[2], v.z);
}

/* the transpose times v: a world vector in the body's axes */
static inline PhysV3 pm_tmul(const PhysM3 *m, PhysV3 v)
{
	return pv3(pv_dot(m->c[0], v), pv_dot(m->c[1], v), pv_dot(m->c[2], v));
}

/* the rotation matrix of a unit quaternion (x y z w) */
static inline PhysM3 pm_from_quat(const float *q)
{
	const float x = q[0], y = q[1], z = q[2], w = q[3];
	PhysM3 m;

	m.c[0] = pv3(1.0f - 2.0f * (y * y + z * z), 2.0f * (x * y + w * z), 2.0f * (x * z - w * y));
	m.c[1] = pv3(2.0f * (x * y - w * z), 1.0f - 2.0f * (x * x + z * z), 2.0f * (y * z + w * x));
	m.c[2] = pv3(2.0f * (x * z + w * y), 2.0f * (y * z - w * x), 1.0f - 2.0f * (x * x + y * y));
	return m;
}

/* r * diag(d) * r^T: an inertia about the body's axes, in the world's */
static inline PhysM3 pm_rotate_diag(const PhysM3 *r, const float *d)
{
	const PhysV3 a = pv_scale(r->c[0], d[0]), b = pv_scale(r->c[1], d[1]), c = pv_scale(r->c[2], d[2]);
	PhysM3 m;

	m.c[0] = pv_madd(pv_madd(pv_scale(a, r->c[0].x), b, r->c[1].x), c, r->c[2].x);
	m.c[1] = pv_madd(pv_madd(pv_scale(a, r->c[0].y), b, r->c[1].y), c, r->c[2].y);
	m.c[2] = pv_madd(pv_madd(pv_scale(a, r->c[0].z), b, r->c[1].z), c, r->c[2].z);
	return m;
}

/* turns the unit quaternion q by the angular velocity w for h seconds */
static inline void pq_integrate(float *q, PhysV3 w, float h)
{
	const float x = q[0], y = q[1], z = q[2], s = q[3], k = 0.5f * h;
	const float nx = x + k * (w.x * s + w.y * z - w.z * y);
	const float ny = y + k * (w.y * s + w.z * x - w.x * z);
	const float nz = z + k * (w.z * s + w.x * y - w.y * x);
	const float ns = s - k * (w.x * x + w.y * y + w.z * z);
	const float inv = 1.0f / sqrtf(nx * nx + ny * ny + nz * nz + ns * ns);

	q[0] = nx * inv;
	q[1] = ny * inv;
	q[2] = nz * inv;
	q[3] = ns * inv;
}

/* two unit vectors square to the unit vector n and to each other: always the same for the same n */
static inline void pv_basis(PhysV3 n, PhysV3 *t1, PhysV3 *t2)
{
	const float s = n.z >= 0.0f ? 1.0f : -1.0f;
	const float a = -1.0f / (s + n.z), b = n.x * n.y * a;

	*t1 = pv3(1.0f + s * n.x * n.x * a, s * b, -s * n.x);
	*t2 = pv3(b, s + n.y * n.y * a, -n.y);
}

#endif
