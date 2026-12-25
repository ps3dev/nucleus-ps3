/* Tests of the physics core (../physics_*.h), run on the PC. Prints a line per test; exits with
 * the number that failed. --verbose adds the figures. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "physics_changes.h"
#include "physics_rays.h"
#include "physics_step.h"

#define MAX_BODIES	600
#define MAX_PAIRS	8192

static PhysBody bodies[MAX_BODIES];
static uint32_t body_count;
static PhysWork work;
static PhysStep step = { { 0.0f, -10.0f, 0.0f }, 1.0f / 60.0f, 0.0f, 0, 0, 0 };	/* nothing sleeps */
static int failures, checks, verbose;

#define CHECK(cond, ...) \
	do { \
		checks++; \
		if (!(cond)) { \
			failed = 1; \
			printf("  %s:%d: %s: ", __FILE__, __LINE__, #cond); \
			printf(__VA_ARGS__); \
			printf("\n"); \
		} \
	} while (0)
#define INFO(...) \
	do { \
		if (verbose) { \
			printf("  "); \
			printf(__VA_ARGS__); \
			printf("\n"); \
		} \
	} while (0)

static void *xcalloc(size_t n, size_t size)
{
	void *p = NULL;

	if (posix_memalign(&p, 128, n * size))
		abort();
	memset(p, 0, n * size);
	return p;
}

static void reset(void)
{
	memset(bodies, 0, sizeof(bodies));
	body_count = 0;
	if (!work.bounds) {
		work.bounds = xcalloc(PHYS_BOUNDS4(MAX_BODIES), sizeof(PhysBounds4));
		work.pairs = xcalloc(MAX_PAIRS, sizeof(PhysPair));
		work.manifolds = xcalloc(MAX_PAIRS, sizeof(PhysManifold));
		work.old = xcalloc(MAX_PAIRS, sizeof(PhysManifold));
		work.solver_bodies = xcalloc(MAX_BODIES, sizeof(PhysSolverBody));
		work.constraints = xcalloc(MAX_PAIRS, sizeof(PhysConstraint));
		work.open = xcalloc(PHYS_WINDOW + 1, sizeof(PhysBatch));
		work.in = xcalloc(MAX_BODIES, sizeof(uint16_t));
		work.groups.parent = xcalloc(MAX_BODIES, sizeof(uint16_t));
		work.groups.state = xcalloc(MAX_BODIES, 1);
		work.max_pairs = MAX_PAIRS;
	}
	work.manifold_count = 0;
	step.gravity[0] = step.gravity[2] = 0.0f;
	step.gravity[1] = -10.0f;
	step.still_speed = 0.0f;
	step.wake = step.touched = 0;
}

static PhysBody *add(uint32_t shape, PhysV3 at, PhysV3 size, float mass)
{
	PhysBody *b = &bodies[body_count++];

	pv_store(b->position, at);
	b->rotation[3] = 1.0f;
	pv_store(b->size, size);
	b->shape = shape;
	b->flags = PHYS_BODY_ACTIVE;
	b->friction = 0.5f;
	b->gravity_scale = 1.0f;
	if (mass > 0.0f) {
		b->inv_mass = 1.0f / mass;
		if (shape == PHYS_CAPSULE) {
			phys_capsule_inertia(b->inv_inertia, size.x, size.y, mass);
		} else if (shape == PHYS_SPHERE) {
			b->inv_inertia[0] = b->inv_inertia[1] = b->inv_inertia[2] = 2.5f / (mass * size.x * size.x);
		} else {
			b->inv_inertia[0] = 3.0f / (mass * (size.y * size.y + size.z * size.z));
			b->inv_inertia[1] = 3.0f / (mass * (size.x * size.x + size.z * size.z));
			b->inv_inertia[2] = 3.0f / (mass * (size.x * size.x + size.y * size.y));
		}
	}
	return b;
}

static PhysBody *add_box(PhysV3 at, PhysV3 half, float mass) { return add(PHYS_BOX, at, half, mass); }
static PhysBody *add_sphere(PhysV3 at, float r, float mass) { return add(PHYS_SPHERE, at, pv3(r, 0, 0), mass); }

static PhysBody *add_capsule(PhysV3 at, float r, float half, float mass) { return add(PHYS_CAPSULE, at, pv3(r, half, 0), mass); }

static PhysBody *add_plane(PhysV3 n, float offset)
{
	PhysBody *b = add(PHYS_PLANE, pv3(0, 0, 0), n, 0.0f);

	b->size_w = offset;
	return b;
}

static void turn(PhysBody *b, PhysV3 axis, float angle)
{
	const float s = sinf(0.5f * angle) / sqrtf(pv_dot(axis, axis));

	b->rotation[0] = axis.x * s;
	b->rotation[1] = axis.y * s;
	b->rotation[2] = axis.z * s;
	b->rotation[3] = cosf(0.5f * angle);
}

static void run(float seconds)
{
	int i, n = (int)(seconds * 60.0f + 0.5f);

	for (i = 0; i < n; i++)
		phys_step(bodies, body_count, &step, &work);
}

static float speed(const PhysBody *b)
{
	const PhysV3 v = pv_load(b->velocity), w = pv_load(b->angular);

	return sqrtf(pv_dot(v, v) + pv_dot(w, w));
}

static float kinetic(const PhysBody *b)
{
	const PhysM3 r = pm_from_quat(b->rotation);
	const PhysV3 v = pv_load(b->velocity), w = pm_tmul(&r, pv_load(b->angular));

	if (b->inv_mass <= 0.0f)
		return 0.0f;
	return 0.5f * (pv_dot(v, v) / b->inv_mass + w.x * w.x / b->inv_inertia[0] + w.y * w.y / b->inv_inertia[1] +
				   w.z * w.z / b->inv_inertia[2]);
}

/* kinetic, and potential above y = 0 */
static float energy(void)
{
	float e = 0.0f;
	uint32_t i;

	for (i = 0; i < body_count; i++)
		if (bodies[i].inv_mass > 0.0f)
			e += kinetic(&bodies[i]) - step.gravity[1] * bodies[i].position[1] / bodies[i].inv_mass;
	return e;
}

static float rnd(void) { return (float)rand() / (float)RAND_MAX; }
static float rnd2(void) { return 2.0f * rnd() - 1.0f; }

static void turn_random(PhysBody *b)
{
	turn(b, pv3(rnd2(), rnd2(), rnd2() + 1e-3f), 6.28f * rnd());
}

/* the lowest corner's height over y = 0 */
static float lowest(const PhysBody *b)
{
	PhysBounds bounds;

	phys_bounds(b, &bounds);
	return bounds.min[1] + PHYS_MARGIN;
}

/*---------------------------------------------------------------------------------------------*/

static int test_fall(void)
{
	int failed = 0;
	PhysBody *b;

	reset();
	b = add_sphere(pv3(1, 100, 2), 0.5f, 3.0f);
	run(2.0f);
	CHECK(fabsf(b->velocity[1] + 20.0f) < 0.01f, "%f", b->velocity[1]);
	CHECK(fabsf(b->position[1] - 80.0f) < 0.15f, "%f", b->position[1]);
	CHECK(b->position[0] == 1.0f && b->position[2] == 2.0f, "drifted");
	return failed;
}

/* a ball dropped from 5 m comes back to e^2 times the height */
static int test_bounce(void)
{
	static const float e[3] = { 0.0f, 0.5f, 0.9f };
	int failed = 0, k, i;

	for (k = 0; k < 3; k++) {
		PhysBody *b;
		float top = 0.0f;
		const float want = 5.0f * e[k] * e[k];

		reset();
		add_plane(pv3(0, 1, 0), 0);
		b = add_sphere(pv3(0, 5.5f, 0), 0.5f, 1.0f);
		b->restitution = e[k];
		run(1.05f);
		for (i = 0; i < 90; i++) {
			phys_step(bodies, body_count, &step, &work);
			top = pf_max(top, b->position[1] - 0.5f);
		}
		INFO("restitution %.1f: back to %.3f m, ideal %.3f", e[k], top, want);
		CHECK(fabsf(top - want) < 0.05f + 0.06f * want, "restitution %f: %f, not %f", e[k], top, want);
	}
	return failed;
}

/* bouncing without loss for 20 s must not gain energy */
static int test_energy(void)
{
	int failed = 0, i;
	float e0, most = 0.0f;
	PhysBody *b;

	reset();
	add_plane(pv3(0, 1, 0), 0);
	add_plane(pv3(1, 0, 0), -3);
	add_plane(pv3(-1, 0, 0), -3);
	for (i = 0; i < 5; i++) {
		b = add_sphere(pv3(-2.0f + (float)i, 2.0f + 0.7f * (float)i, 0), 0.3f, 1.0f + (float)i);
		b->restitution = 1.0f;
		b->friction = 0.0f;
		b->velocity[0] = 1.0f - 0.7f * (float)i;
	}
	for (i = 1; i < 4; i++)
		bodies[i - 1].restitution = 1.0f;
	e0 = energy();
	for (i = 0; i < 1200; i++) {
		phys_step(bodies, body_count, &step, &work);
		most = pf_max(most, energy());
	}
	INFO("energy %.1f J at first, at most %.1f, %.1f after 20 s", e0, most, energy());
	CHECK(most < 1.03f * e0, "grew from %f to %f", e0, most);
	return failed;
}

/* sliding from 5 m/s: v^2 / (2 mu g), whatever the direction */
static int test_slide(void)
{
	int failed = 0, k;

	for (k = 0; k < 8; k++) {
		const float angle = 0.4f * (float)k;
		const PhysV3 d = pv3(cosf(angle), 0, sinf(angle));
		PhysBody *b;
		float along;
		PhysV3 off;

		reset();
		add_plane(pv3(0, 1, 0), 0);
		b = add_box(pv3(0, 0.2f, 0), pv3(0.8f, 0.2f, 0.4f), 2.0f);
		turn(b, pv3(0, 1, 0), 0.3f);
		pv_store(b->velocity, pv_scale(d, 5.0f));
		run(3.0f);
		off = pv3(b->position[0], 0, b->position[2]);
		along = pv_dot(off, d);
		off = pv_madd(off, d, -along);
		INFO("direction %.1f: slid %.3f m, ideal 2.5; %.4f aside", angle, along, sqrtf(pv_dot(off, off)));
		CHECK(fabsf(along - 2.5f) < 0.1f, "slid %f", along);
		CHECK(speed(b) < 0.001f, "still moves at %f", speed(b));
		CHECK(sqrtf(pv_dot(off, off)) < 0.05f, "veered %f", sqrtf(pv_dot(off, off)));
	}
	return failed;
}

/* a slope of 20 degrees holds a box with friction 0.5 (up to 26.6), one of 35 does not */
static int test_slope(void)
{
	int failed = 0, k;

	for (k = 0; k < 2; k++) {
		const float angle = (k ? 35.0f : 20.0f) * 0.0174532925f;
		const float along = 10.0f * (sinf(angle) - 0.5f * cosf(angle));	/* its acceleration */
		PhysBody *b;
		PhysV3 at, d;
		float moved;

		reset();
		add_plane(pv3(sinf(angle), cosf(angle), 0), 0);
		at = pv3(0.5f * sinf(angle), 0.5f * cosf(angle), 0);
		b = add_box(at, pv3(0.5f, 0.5f, 0.5f), 1.0f);
		turn(b, pv3(0, 0, 1), -angle);
		run(2.0f);
		d = pv_sub(pv_load(b->position), at);
		moved = sqrtf(pv_dot(d, d));
		INFO("%s slope: moved %.4f m, ideal %.4f", k ? "steep" : "gentle", moved, k ? 2.0f * along : 0.0f);
		if (k)
			CHECK(fabsf(moved - 2.0f * along) < 0.1f, "slid %f, not %f", moved, 2.0f * along);
		else
			CHECK(moved < 0.005f, "crept %f", moved);
	}
	return failed;
}

/* boxes stacked with sides of 1 m stay where they are */
static int test_stack(void)
{
	int failed = 0, i;
	float drift = 0.0f, sink = 0.0f, fastest = 0.0f;

	reset();
	add_plane(pv3(0, 1, 0), 0);
	for (i = 0; i < 10; i++)
		add_box(pv3(0, 0.5f + (float)i, 0), pv3(0.5f, 0.5f, 0.5f), 1.0f);
	run(20.0f);
	for (i = 0; i < 10; i++) {
		const PhysBody *b = &bodies[1 + i];

		drift = pf_max(drift, sqrtf(b->position[0] * b->position[0] + b->position[2] * b->position[2]));
		sink = pf_max(sink, fabsf(b->position[1] - 0.5f - (float)i));
		fastest = pf_max(fastest, speed(b));
	}
	INFO("after 20 s: drift %.5f m, sunk %.4f m, fastest %.5f", drift, sink, fastest);
	CHECK(drift < 0.01f, "drifted %f", drift);
	CHECK(sink < 0.03f, "sank %f", sink);
	CHECK(fastest < 0.01f, "still moves at %f", fastest);
	return failed;
}

/* a box ten times as heavy on top of a light one */
static int test_heavy_on_light(void)
{
	int failed = 0;

	reset();
	add_plane(pv3(0, 1, 0), 0);
	add_box(pv3(0, 0.5f, 0), pv3(0.5f, 0.5f, 0.5f), 1.0f);
	add_box(pv3(0, 1.5f, 0), pv3(0.5f, 0.5f, 0.5f), 10.0f);
	run(10.0f);
	INFO("light box sunk %.4f, heavy %.4f", 0.5f - bodies[1].position[1], 1.5f - bodies[2].position[1]);
	CHECK(fabsf(bodies[2].position[1] - 1.5f) < 0.05f, "at %f", bodies[2].position[1]);
	CHECK(speed(&bodies[2]) < 0.01f, "still moves at %f", speed(&bodies[2]));
	return failed;
}

static int test_pyramid(void)
{
	int failed = 0, row, i;
	float moved = 0.0f, fastest = 0.0f;
	static PhysV3 start[64];

	reset();
	add_plane(pv3(0, 1, 0), 0);
	for (row = 0; row < 10; row++)
		for (i = 0; i < 10 - row; i++) {
			start[body_count] = pv3(1.1f * ((float)i + 0.5f * (float)row), 0.5f + (float)row, 0);
			add_box(start[body_count], pv3(0.5f, 0.5f, 0.5f), 1.0f);
		}
	run(20.0f);
	for (i = 1; i < (int)body_count; i++) {
		const PhysV3 d = pv_sub(pv_load(bodies[i].position), start[i]);

		moved = pf_max(moved, sqrtf(pv_dot(d, d)));
		fastest = pf_max(fastest, speed(&bodies[i]));
	}
	INFO("after 20 s: moved %.4f m, fastest %.5f", moved, fastest);
	CHECK(moved < 0.05f, "moved %f", moved);
	CHECK(fastest < 0.01f, "still moves at %f", fastest);
	return failed;
}

/* boxes dropped in any position end up at rest on a face */
static int test_settle(void)
{
	int failed = 0, i, tilted = 0;
	float fastest = 0.0f, deepest = 0.0f;

	reset();
	srand(5);
	add_plane(pv3(0, 1, 0), 0);
	for (i = 0; i < 64; i++) {
		PhysBody *b = add_box(pv3(4.0f * (float)(i % 8), 2.0f, 4.0f * (float)(i / 8)), pv3(0.5f, 0.3f, 0.7f), 1.0f);
		turn_random(b);
	}
	run(10.0f);
	for (i = 1; i <= 64; i++) {
		const PhysM3 r = pm_from_quat(bodies[i].rotation);
		const float up = pf_max(pf_abs(r.c[0].y), pf_max(pf_abs(r.c[1].y), pf_abs(r.c[2].y)));

		tilted += up < 0.9999f;
		fastest = pf_max(fastest, speed(&bodies[i]));
		deepest = pf_max(deepest, -lowest(&bodies[i]));
	}
	INFO("tilted %d of 64, fastest %.5f, deepest %.4f", tilted, fastest, deepest);
	CHECK(tilted == 0, "%d not on a face", tilted);
	CHECK(fastest < 0.01f, "still moves at %f", fastest);
	CHECK(deepest < 0.01f, "%f into the floor", deepest);
	return failed;
}

/* momentum and angular momentum stay the same through a collision in free space */
static int test_momentum(void)
{
	int failed = 0, n, i;

	srand(9);
	for (n = 0; n < 200; n++) {
		PhysV3 p0 = { 0, 0, 0 }, l0 = p0, p1 = p0, l1 = p0;
		int k, touched = 0;

		reset();
		step.gravity[1] = 0.0f;
		add_box(pv3(-1.2f, 0.3f * rnd2(), 0.3f * rnd2()), pv3(0.5f, 0.4f, 0.6f), 1.0f + rnd());
		add_box(pv3(1.2f, 0.3f * rnd2(), 0.3f * rnd2()), pv3(0.4f, 0.7f, 0.5f), 1.0f + 3.0f * rnd());
		for (i = 0; i < 2; i++) {
			turn_random(&bodies[i]);
			bodies[i].velocity[0] = i ? -3.0f : 3.0f;
			bodies[i].restitution = 0.5f;
		}
		for (k = 0; k < 2; k++) {
			for (i = 0; i < 2; i++) {
				const PhysBody *b = &bodies[i];
				const PhysM3 r = pm_from_quat(b->rotation);
				const PhysV3 p = pv_scale(pv_load(b->velocity), 1.0f / b->inv_mass);
				const PhysV3 w = pm_tmul(&r, pv_load(b->angular));
				const PhysV3 l = pv_add(pv_cross(pv_load(b->position), p),
										pm_mul(&r, pv3(w.x / b->inv_inertia[0], w.y / b->inv_inertia[1],
													   w.z / b->inv_inertia[2])));
				if (k) {
					p1 = pv_add(p1, p);
					l1 = pv_add(l1, l);
				} else {
					p0 = pv_add(p0, p);
					l0 = pv_add(l0, l);
				}
			}
			if (!k)
				for (i = 0; i < 25 && !touched; i++) {
					phys_step(bodies, body_count, &step, &work);
					touched = speed(&bodies[0]) != 3.0f && pv_dot(pv_load(bodies[0].angular), pv_load(bodies[0].angular)) > 0.0f;
				}
		}
		p1 = pv_sub(p1, p0);
		l1 = pv_sub(l1, l0);
		CHECK(sqrtf(pv_dot(p1, p1)) < 0.001f, "case %d: momentum off by %f", n, sqrtf(pv_dot(p1, p1)));
		CHECK(sqrtf(pv_dot(l1, l1)) < 0.12f, "case %d: angular momentum off by %f", n, sqrtf(pv_dot(l1, l1)));
	}
	return failed;
}

/* how far p is outside box b (inside: negative, to the nearest face) */
static float outside(const PhysBody *b, PhysV3 p)
{
	const PhysM3 r = pm_from_quat(b->rotation);
	const PhysV3 l = pm_tmul(&r, pv_sub(p, pv_load(b->position)));

	return pf_max(pf_abs(l.x) - b->size[0], pf_max(pf_abs(l.y) - b->size[1], pf_abs(l.z) - b->size[2]));
}

/* how far apart the boxes are along n, from a to b */
static float gap(const PhysBody *a, const PhysBody *b, PhysV3 n)
{
	const PhysM3 ra = pm_from_quat(a->rotation), rb = pm_from_quat(b->rotation);
	float s = pv_dot(n, pv_sub(pv_load(b->position), pv_load(a->position)));
	int i;

	for (i = 0; i < 3; i++)
		s -= a->size[i] * pf_abs(pv_dot(n, ra.c[i])) + b->size[i] * pf_abs(pv_dot(n, rb.c[i]));
	return s;
}

/* the widest gap along any axis (negative: the least overlap): the best of random axes, then
 * climbing from it. Knows nothing of the 15 axes the core tries */
static float widest_gap(const PhysBody *a, const PhysBody *b)
{
	float best = -1e30f;
	int start, i;

	for (start = 0; start < 6; start++) {
		PhysV3 n = pv3(0, 1, 0);
		float g = -1e30f, reach = 0.5f;

		for (i = 0; i < 30; i++) {
			PhysV3 d = pv3(rnd2(), rnd2(), rnd2());
			const float l = sqrtf(pv_dot(d, d));

			if (l > 0.1f && gap(a, b, pv_scale(d, 1.0f / l)) > g) {
				n = pv_scale(d, 1.0f / l);
				g = gap(a, b, n);
			}
		}
		for (i = 0; i < 160; i++) {
			PhysV3 d = pv_madd(n, pv3(rnd2(), rnd2(), rnd2()), reach);

			d = pv_scale(d, 1.0f / sqrtf(pv_dot(d, d)));
			if (gap(a, b, d) > g) {
				n = d;
				g = gap(a, b, d);
			} else {
				reach *= 0.95f;
			}
		}
		best = pf_max(best, g);
	}
	return best;
}

/* two random boxes: they touch when no axis separates them, the contact's axis is the best there
 * is, the points lie on both boxes, and swapping the boxes turns the normal round */
static int test_box_box(void)
{
	int failed = 0, n, i, touching = 0, edges = 0;

	srand(1);
	for (n = 0; n < 10000; n++) {
		PhysBody *a, *b;
		PhysManifold m, w;
		float best, s;
		PhysV3 nm;

		reset();
		a = add_box(pv3(0, 0, 0), pv3(0.2f + rnd(), 0.2f + rnd(), 0.2f + rnd()), 1.0f);
		b = add_box(pv3(1.6f * rnd2(), 1.6f * rnd2(), 1.6f * rnd2()), pv3(0.2f + rnd(), 0.2f + rnd(), 0.2f + rnd()), 1.0f);
		if (n % 4) {
			turn_random(a);
			turn_random(b);
		} else if (n % 8) {
			turn(b, pv3(0, 1, 0), 6.28f * rnd());	/* lying on each other */
		}
		phys_collide(a, b, 0, 1, 0, 0, &m);
		best = widest_gap(a, b);
		if (!m.count) {
			CHECK(best > 0.0f, "case %d: no contact, but they overlap by %f", n, -best);
			continue;
		}
		touching++;
		edges += m.points[0].id >> 31;
		nm = pv_load(m.normal);
		s = gap(a, b, nm);
		CHECK(fabsf(pv_dot(nm, nm) - 1.0f) < 1e-3f, "case %d: normal's length %f", n, pv_dot(nm, nm));
		CHECK(s <= PHYS_MARGIN + 1e-3f && s > best - 0.01f, "case %d: gap %f, but %f along another axis", n, s, best);
		for (i = 0; i < (int)m.count; i++) {
			const PhysV3 p = pv_load(m.points[i].position);
			const float half = 0.5f * m.points[i].separation;

			CHECK(m.points[i].separation > s - 2e-3f, "case %d: point deeper (%f) than the boxes (%f)", n,
				  m.points[i].separation, s);
			CHECK(outside(a, pv_madd(p, nm, -half)) < 2e-3f && outside(b, pv_madd(p, nm, half)) < 2e-3f,
				  "case %d: point off a box: %f %f", n, outside(a, pv_madd(p, nm, -half)), outside(b, pv_madd(p, nm, half)));
		}
		phys_collide(b, a, 0, 1, 0, 0, &w);
		CHECK(w.count > 0 && (pv_dot(nm, pv_load(w.normal)) < -0.99f || fabsf(gap(b, a, pv_load(w.normal)) - s) < 0.01f),
			  "case %d: swapped: %u points, normals' cosine %f", n, w.count, pv_dot(nm, pv_load(w.normal)));
	}
	INFO("%d of %d touch, %d by edges", touching, n, edges);
	CHECK(edges > 100 && touching - edges > 100, "only %d edge contacts of %d", edges, touching);
	return failed;
}

/* spheres against a turned box, at every side of it */
static int test_box_sphere(void)
{
	int failed = 0, n;

	srand(3);
	for (n = 0; n < 5000; n++) {
		PhysBody *a, *b;
		PhysManifold m;
		PhysV3 nm, p;

		reset();
		a = add_box(pv3(0, 0, 0), pv3(0.5f, 0.8f, 0.3f), 1.0f);
		turn_random(a);
		b = add_sphere(pv3(1.2f * rnd2(), 1.2f * rnd2(), 1.2f * rnd2()), 0.1f + 0.4f * rnd(), 1.0f);
		phys_collide(a, b, 0, 1, 0, 0, &m);
		if (!m.count) {
			const PhysM3 r = pm_from_quat(a->rotation);
			const PhysV3 l = pm_tmul(&r, pv_load(b->position));
			const PhysV3 d = pv3(pf_max(pf_abs(l.x) - a->size[0], 0), pf_max(pf_abs(l.y) - a->size[1], 0),
								 pf_max(pf_abs(l.z) - a->size[2], 0));

			CHECK(sqrtf(pv_dot(d, d)) > b->size[0], "case %d: missed at %f, radius %f", n, sqrtf(pv_dot(d, d)), b->size[0]);
			continue;
		}
		nm = pv_load(m.normal);
		p = pv_load(m.points[0].position);
		CHECK(fabsf(pv_dot(nm, nm) - 1.0f) < 1e-3f, "case %d: normal's length %f", n, pv_dot(nm, nm));
		CHECK(fabsf(outside(a, pv_madd(p, nm, -0.5f * m.points[0].separation))) < 1e-3f, "case %d: not on the box", n);
		CHECK(outside(a, pv_madd(p, nm, 0.02f - 0.5f * m.points[0].separation)) > 0.005f, "case %d: normal points in", n);
	}
	return failed;
}

/* ranges of rows, as jobs take them, find the same pairs in the same order */
static int test_pair_ranges(void)
{
	int failed = 0, i;
	static PhysPair part[MAX_PAIRS];
	static PhysBounds each[MAX_BODIES];
	int k, m = 0, ignored = 0;
	uint32_t all, n = 0, first;

	reset();
	srand(7);
	add_plane(pv3(0, 1, 0), 0);
	add_box(pv3(0, 1, 0), pv3(3, 1, 3), 0.0f);
	add_box(pv3(0, 2, 0), pv3(3, 1, 3), 0.0f);
	for (i = 0; i < 400; i++)
		add_sphere(pv3(6 * rnd2(), 3 * rnd(), 6 * rnd2()), 0.4f, 1.0f);
	bodies[50].flags = 0;
	bodies[60].inv_mass = 0.0f;
	for (i = 100; i < (int)body_count; i++)		/* some in one or two groups, some ignoring one or two */
		bodies[i].flags |= PHYS_BODY_FILTER(i % 2 ? 0 : 1 << i / 2 % 8 | 128 >> i / 16 % 8, i % 3 ? 0 : 1 << i / 3 % 8 | 1 << i / 24 % 8);
	memset(work.bounds, 0x7f, PHYS_BOUNDS4(MAX_BODIES) * sizeof(PhysBounds4));	/* what was there does not matter */
	for (i = 0; i < (int)body_count; i++) {
		phys_bounds(&bodies[i], &each[i]);
		phys_bounds_put(work.bounds, i, &each[i]);
	}
	all = phys_find_pairs(work.bounds, body_count, 0, body_count, work.pairs, MAX_PAIRS);
	for (first = 0; first < body_count; first += 37)
		n += phys_find_pairs(work.bounds, body_count, first, 37, part + n, MAX_PAIRS - n);
	INFO("%u pairs", all);
	/* one by one: the same */
	for (i = 0; i < (int)body_count; i++)
		for (k = i + 1; k < (int)body_count; k++) {
			const PhysBounds *a = &each[i], *b = &each[k];
			const uint32_t fa = bodies[i].flags >> 16, fb = bodies[k].flags >> 16;
			int j, apart = !(bodies[i].flags & 1) || !(bodies[k].flags & 1) || bodies[i].inv_mass + bodies[k].inv_mass <= 0.0f;

			for (j = 0; j < 3; j++)
				apart |= a->min[j] > b->max[j] || b->min[j] > a->max[j];
			if (apart)
				continue;
			if ((fa & 255 & fb >> 8) || (fb & 255 & fa >> 8)) {
				ignored++;
				continue;
			}
			CHECK(m < (int)all && work.pairs[m].a == i && work.pairs[m].b == k, "%d %d is not pair %d", i, k, m);
			m++;
		}
	INFO("%d ignored", ignored);
	CHECK(m == (int)all && all > 400 && ignored > 20, "%d and %u, %d ignored", m, all, ignored);
	CHECK(all == n && !memcmp(part, work.pairs, n * sizeof(PhysPair)), "%u and %u", all, n);
	for (i = 0; i < (int)n; i++)
		CHECK(part[i].a != 50 && part[i].b != 50 && !(part[i].a == 1 && part[i].b == 2) && part[i].a < part[i].b,
			  "pair %u %u", part[i].a, part[i].b);
	CHECK(phys_find_pairs(work.bounds, body_count, 0, body_count, part, 10) == all, "the count stops at the room");
	return failed;
}

/* A fast body flies at another through empty space, all of it turned any way. aside: past it. Kinds of
 * targets: a thin wall, a crate, a plank, a ball, a capsule; of what flies: ball, crate, capsule */
static PhysBody *fly(int target, int what, float speed, int aside)
{
	static const PhysV3 sizes[3] = { { 0.05f, 1.5f, 1.5f }, { 0.4f, 0.4f, 0.4f }, { 0.03f, 0.8f, 0.8f } };
	PhysBody turned;
	PhysBody *t, *b;
	PhysM3 r;
	PhysV3 from;
	float reach = 0.25f;
	int i;

	reset();
	step.gravity[1] = 0.0f;
	if (target < 3) {
		t = add_box(pv3(0, 0, 0), sizes[target], target ? 12.0f : 0.0f);
		reach = sizes[target].y;
	} else {
		t = target == 3 ? add_sphere(pv3(0, 0, 0), 0.25f, 12.0f) : add_capsule(pv3(0, 0, 0), 0.25f, 0.6f, 12.0f);
	}
	/* aside: beyond what both could reach however they were turned, and PHYS_MARGIN */
	from = aside ? pv3(-6.0f - 2.0f * rnd(), (target == 4 ? 0.85f : reach * 1.4143f) + 0.38f + 0.2f * rnd(), 0)
				 : pv3(-6.0f - 2.0f * rnd(), 0.6f * reach * rnd2(), 0.6f * pf_min(reach, 0.25f) * rnd2());
	if (what == 0) {
		b = add_sphere(from, 0.2f, 2.0f);
	} else if (what == 1) {
		b = add_box(from, pv3(0.2f, 0.2f, 0.2f), 2.0f);
		turn_random(b);
	} else {
		b = add_capsule(from, 0.15f, 0.2f, 2.0f);
		turn_random(b);
	}
	b->velocity[0] = speed;
	memset(&turned, 0, sizeof(turned));
	turn_random(&turned);
	r = pm_from_quat(turned.rotation);
	for (i = 0; i < 2; i++) {
		const PhysF4 q = pf4_load(turned.rotation), p = pf4_load(bodies[i].rotation);
		PhysF4 both = q * pf4_lane(p, 3) + p * pf4_lane(q, 3) + pf4_cross(q, p);
		PhysBody *x = &bodies[i];

		both = pf4_with(both, pf4(q[3] * p[3] - q[0] * p[0] - q[1] * p[1] - q[2] * p[2]));
		pf4_store(x->rotation, both);
		pv_store(x->position, pm_mul(&r, pv_load(x->position)));
		pv_store(x->velocity, pm_mul(&r, pv_load(x->velocity)));
	}
	(void)t;
	return b;
}

/* no fast body passes through another, and none is turned aside by what it passes */
static int test_fast(void)
{
	static const float speeds[] = { 5.0f, 15.0f, 27.0f, 60.0f, 120.0f };
	int failed = 0, target, what, i, k, n, found = 0;

	srand(31);
	for (target = 0; target < 5; target++)
		for (what = 0; what < 3; what++)
			for (k = 0; k < 5; k++)
				for (i = 0; i < 80; i++) {
					const int aside = i % 2;
					const PhysBody *b = fly(target, what, speeds[k], aside);
					const PhysV3 v = pv_load(b->velocity);
					PhysV3 d;
					float change;

					for (n = 0; n < (int)(60.0f * 12.0f / speeds[k]) + 3; n++) {
						phys_step(bodies, body_count, &step, &work);
						if (work.manifold_count && work.manifolds[0].points[0].id == PHYS_ID_REACHED)
							found++;
					}
					d = pv_sub(pv_load(b->velocity), v);
					change = sqrtf(pv_dot(d, d)) / speeds[k];
					CHECK(aside ? change < 1e-5f : change > 0.05f, "%d at %d, %.0f m/s, %s: changed by %f", what, target, speeds[k],
						  aside ? "past" : "at it", change);
				}
	INFO("%d found ahead", found);
	CHECK(found > 1000, "%d: the way is not followed", found);
	return failed;
}

/* what a fast ball would have met behind a wall is no hit, and does not move; and a wall it is thrown
 * at bounces it the way a slow one is */
static int test_fast_hits(void)
{
	int failed = 0, k;

	for (k = 0; k < 3; k++) {
		const float speed = k == 0 ? 20.0f : k == 1 ? 60.0f : 110.0f;
		PhysBody *ball, *behind;
		int i, hits = 0;

		reset();
		step.gravity[1] = 0.0f;
		add_box(pv3(0, 0, 0), pv3(0.05f, 2, 2), 0.0f);
		behind = add_box(pv3(0.5f, 0, 0), pv3(0.3f, 0.3f, 0.3f), 5.0f);
		ball = add_sphere(pv3(-3.1f, 0.1f, 0), 0.2f, 1.0f);
		ball->velocity[0] = speed;
		ball->restitution = 0.5f;
		for (i = 0; i < 20; i++) {
			PhysHit hit;
			uint32_t j;

			phys_step(bodies, body_count, &step, &work);
			for (j = 0; j < work.manifold_count; j++)
				if (phys_hit(&work.manifolds[j], 0.5f, &hit)) {
					hits++;
					CHECK(hit.a == 0 && hit.b == 2 && pf_abs(hit.speed - speed) < 0.01f * speed, "%d and %d at %f", hit.a, hit.b, hit.speed);
					CHECK(pf_abs(hit.position[0] + 0.05f) < 0.05f && pf_abs(hit.position[1] - 0.1f) < 0.02f, "at %f %f", hit.position[0], hit.position[1]);
				}
		}
		CHECK(hits == 1, "%.0f m/s: %d hits", speed, hits);
		CHECK(pf_abs(ball->velocity[0] + 0.5f * speed) < 0.02f * speed, "%.0f m/s: back at %f", speed, ball->velocity[0]);
		CHECK(behind->position[0] == 0.5f && behind->velocity[0] == 0.0f, "it moved: %f", behind->position[0]);
	}
	return failed;
}

static PhysBody *add_ground(float spacing);
static void tilt_field(PhysV3 n, float spacing);

/* friction against rolling: a ball slows by 5/7 of it times gravity and stops, stays on a slope less
 * steep than it and rolls down a steeper one, and stops spinning; a capsule likewise */
static int test_rolling(void)
{
	static const float much[] = { 0.02f, 0.1f, 0.4f };
	int failed = 0, k, ground;

	for (ground = 0; ground < 2; ground++)
		for (k = 0; k < 3; k++) {
			const float c = much[k], slows = 5.0f / 7.0f * 10.0f * c;
			PhysBody *ball, *free, *lying;
			float v;

			reset();
			if (ground) {
				tilt_field(pv3(0, 1, 0), 1.0f);
				add_ground(1.0f);
			} else {
				add_plane(pv3(0, 1, 0), 0);
			}
			ball = add_sphere(pv3(-8, 0.3f, 0.3f), 0.3f, 5.0f);
			free = add_sphere(pv3(-8, 0.3f, 3.3f), 0.3f, 5.0f);
			lying = add_capsule(pv3(-8, 0.2f, -3.3f), 0.2f, 0.5f, 5.0f);
			turn(lying, pv3(1, 0, 0), 1.57079633f);
			ball->rolling = c * 0.3f;
			lying->rolling = c * 0.2f;
			ball->velocity[0] = free->velocity[0] = lying->velocity[0] = 3.0f;
			ball->angular[2] = free->angular[2] = -10.0f;
			lying->angular[2] = -15.0f;
			run(0.5f);
			v = 3.0f - 0.5f * slows;
			INFO("%s, %.2f: ball %.3f (%.3f), capsule %.3f, without %.3f", ground ? "ground" : "plane", c, ball->velocity[0], v, lying->velocity[0], free->velocity[0]);
			CHECK(pf_abs(ball->velocity[0] - v) < 0.03f * 0.5f * slows + 0.01f, "%f, not %f", ball->velocity[0], v);
			CHECK(pf_abs(ball->angular[2] * 0.3f + ball->velocity[0]) < 0.03f, "it slides: %f and %f", ball->angular[2] * 0.3f, ball->velocity[0]);
			CHECK(lying->velocity[0] < 3.0f - 0.4f * slows && lying->velocity[0] > 3.0f - 0.55f * slows, "capsule %f", lying->velocity[0]);
			CHECK(pf_abs(free->velocity[0] - 3.0f) < 0.01f, "without: %f", free->velocity[0]);
			if (k == 0)
				continue;
			run(4.5f);
			CHECK(speed(ball) < 1e-3f && speed(lying) < 1e-3f, "not at rest: %f %f", speed(ball), speed(lying));
			ball->angular[1] = 20.0f;		/* on the spot */
			run(4.0f);
			CHECK(speed(ball) < 1e-3f, "spins: %f", ball->angular[1]);
		}
	for (k = 0; k < 6; k++) {
		const float c = 0.1f, a = atanf(c * (k % 3 == 0 ? 0.5f : k % 3 == 1 ? 0.9f : 1.5f)), g = 10.0f;
		const float want = k % 3 == 2 ? 5.0f / 7.0f * g * (sinf(a) - c * cosf(a)) : 0.0f;
		PhysBody *b;

		reset();
		add_plane(pv3(sinf(a), cosf(a), 0), 0);
		b = k < 3 ? add_sphere(pv3(0.3f * sinf(a), 0.3f * cosf(a), 0), 0.3f, 5.0f) : add_capsule(pv3(0.3f * sinf(a), 0.3f * cosf(a), 0), 0.3f, 0.6f, 5.0f);
		if (k >= 3)
			turn(b, pv3(1, 0, 0), 1.57079633f);
		b->rolling = c * 0.3f;
		step.still_speed = 0.1f;		/* it creeps by millimetres a second, until it sleeps */
		run(1.0f);
		INFO("slope %.3f: %.3f m/s (%.3f)", tanf(a), speed(b), want);
		if (k % 3 == 2)
			CHECK(b->velocity[0] > 0.85f * want && b->velocity[0] < 1.05f * want, "%f, not %f", b->velocity[0], want);
		else
			CHECK(b->flags & PHYS_BODY_ASLEEP && pf_abs(b->position[0] - 0.3f * sinf(a)) < 6e-3f, "%f m/s, at %f", b->velocity[0], b->position[0]);
	}
	return failed;
}

static void pile(void)
{
	int i;

	reset();
	srand(11);
	add_plane(pv3(0, 1, 0), 0);
	add_plane(pv3(1, 0, 0), -6);
	add_plane(pv3(-1, 0, 0), -6);
	add_plane(pv3(0, 0, 1), -6);
	add_plane(pv3(0, 0, -1), -6);
	for (i = 0; i < 512; i++) {
		const PhysV3 at = pv3(-5.0f + 1.4f * (float)(i % 8), 1.0f + 1.4f * (float)(i / 64), -5.0f + 1.4f * (float)(i / 8 % 8));
		PhysBody *b = i % 4 ? add_box(at, pv3(0.3f + 0.2f * rnd(), 0.3f + 0.2f * rnd(), 0.3f + 0.2f * rnd()), 1.0f)
							: add_sphere(at, 0.3f + 0.2f * rnd(), 1.0f);

		turn_random(b);
		b->linear_damping = b->angular_damping = 0.05f;
	}
}

/* 512 boxes and balls fall into a pit: none leaves it or sinks in, and they calm down; and a
 * second run gives the same to the last bit */
static int test_pile(void)
{
	static PhysBody first[MAX_BODIES];
	int failed = 0, i, k, lost = 0;
	uint32_t most_pairs = 0, most_contacts = 0, dropped = 0;
	float deepest = 0.0f, mean = 0.0f, overlap = 0.0f;

	for (k = 0; k < 2; k++) {
		pile();
		for (i = 0; i < 900; i++) {
			phys_step(bodies, body_count, &step, &work);
			most_pairs = work.pair_count > most_pairs ? work.pair_count : most_pairs;
			most_contacts = work.manifold_count > most_contacts ? work.manifold_count : most_contacts;
			dropped += work.dropped;
		}
		if (!k)
			memcpy(first, bodies, sizeof(first));
	}
	for (i = 5; i < (int)body_count; i++) {
		const PhysBody *b = &bodies[i];

		if (!(fabsf(b->position[0]) < 6.0f && fabsf(b->position[2]) < 6.0f && b->position[1] > 0.0f && b->position[1] < 12.0f))
			lost++;
		deepest = pf_max(deepest, -lowest(b));
		mean += speed(b) / 512.0f;
	}
	for (i = 0; i < (int)work.manifold_count; i++)
		for (k = 0; k < (int)work.manifolds[i].count; k++)
			overlap = pf_max(overlap, -work.manifolds[i].points[k].separation);
	INFO("after 15 s: %u pairs and %u contacts at most, deepest %.4f m into the floor, %.4f into another, mean speed %.4f",
		 most_pairs, most_contacts, deepest, overlap, mean);
	CHECK(lost == 0, "%d left the pit", lost);
	CHECK(deepest < 0.05f && overlap < 0.1f, "%f into the floor, %f into another", deepest, overlap);
	CHECK(mean < 0.05f, "mean speed %f", mean);
	CHECK(dropped == 0, "%u pairs dropped", dropped);
	CHECK(!memcmp(first, bodies, sizeof(first)), "the second run differs");
	return failed;
}

/* 512 bodies come to rest, all but a few asleep, none of them in the air; and they are not moved */
static int test_pile_asleep(void)
{
	static PhysBody before[MAX_BODIES];
	int failed = 0, i, k, asleep = 0, held = 0, moved = 0;

	pile();
	step.still_speed = 0.1f;
	for (i = 0; i < 900; i++) {
		memcpy(before, bodies, sizeof(before));
		phys_step(bodies, body_count, &step, &work);
		for (k = 0; k < (int)body_count; k++)
			moved += (bodies[k].flags & PHYS_BODY_ASLEEP) && memcmp(bodies[k].position, before[k].position, 12) != 0;
	}
	for (i = 0; i < (int)body_count; i++) {
		int touching = 0;

		if (!(bodies[i].flags & PHYS_BODY_ASLEEP))
			continue;
		asleep++;
		for (k = 0; k < (int)work.manifold_count; k++)
			touching |= work.manifolds[k].a == i || work.manifolds[k].b == i;
		held += touching;
	}
	INFO("%d asleep after 15 s", asleep);
	/* by chance: 425 to 512 in 48 piles with other numbers; balls roll on for long */
	CHECK(asleep > 400, "%d asleep", asleep);
	CHECK(held == asleep, "%d of %d touch something", held, asleep);
	CHECK(moved == 0, "%d times one moved asleep", moved);
	return failed;
}

/* a wall of bricks, asleep or not when the ball comes, gives way the same */
static int test_hit_asleep(void)
{
	float ball[2] = { 0, 0 }, wall[2] = { 0, 0 }, top[2] = { 0, 0 };
	int failed = 0, i, k;

	for (k = 0; k < 2; k++) {
		PhysBody *b;
		uint32_t asleep = 0;

		reset();
		step.still_speed = k ? 0.1f : 0.0f;
		add_plane(pv3(0, 1, 0), 0);
		for (i = 0; i < 25; i++)
			add_box(pv3(1.02f * (float)(i % 5) - 2.04f, 0.25f + 0.5f * (float)(i / 5), 0), pv3(0.5f, 0.25f, 0.25f), 1.0f);
		run(3.0f);
		for (i = 1; i < 26; i++)
			asleep += (bodies[i].flags & PHYS_BODY_ASLEEP) != 0;
		CHECK(asleep == (k ? 25u : 0u), "%u asleep", asleep);
		b = add_sphere(pv3(0, 1.25f, 5), 0.4f, 5.0f);
		pv_store(b->velocity, pv3(0, 1, -15));
		run(0.5f);
		ball[k] = b->velocity[2];
		for (i = 1; i < 26; i++) {
			wall[k] += bodies[i].velocity[2];
			top[k] = pf_max(top[k], -bodies[i].velocity[2]);
		}
	}
	INFO("ball %.2f and %.2f m/s, momentum of the wall %.2f and %.2f, fastest %.2f and %.2f", ball[0], ball[1], wall[0], wall[1],
		 top[0], top[1]);
	CHECK(fabsf(ball[0] - ball[1]) < 1.0f && fabsf(wall[0] - wall[1]) < 0.15f * fabsf(wall[0]), "%f %f, %f %f", ball[0], ball[1],
		  wall[0], wall[1]);
	return failed;
}

/* how far a point is outside a body; inside: negative */
static float beyond(const PhysBody *b, PhysV3 p)
{
	const PhysV3 d = pv_sub(p, pv_load(b->position));
	PhysM3 r;
	PhysV3 q;
	float most = -1e30f, out = 0.0f;
	int i;

	if (b->shape == PHYS_PLANE)
		return pv_dot(p, pv_load(b->size)) - b->size_w;
	if (b->shape == PHYS_SPHERE)
		return sqrtf(pv_dot(d, d)) - b->size[0];
	if (b->shape == PHYS_CAPSULE) {
		r = pm_from_quat(b->rotation);
		q = pv_madd(d, r.c[1], -pf_clamp(pv_dot(d, r.c[1]), -b->size[1], b->size[1]));
		return sqrtf(pv_dot(q, q)) - b->size[0];
	}
	r = pm_from_quat(b->rotation);
	q = pm_tmul(&r, d);
	for (i = 0; i < 3; i++) {
		const float s = pf_abs(pv_get(q, i)) - b->size[i];

		most = pf_max(most, s);
		out += s > 0.0f ? s * s : 0.0f;
	}
	return most > 0.0f ? sqrtf(out) : most;
}

/* the first body a line hits, the way the world does it: its number, or -1 */
static int cast(PhysV3 from, PhysV3 to, float *t, PhysV3 *n)
{
	PhysSpheres4 s[(64 + 3) / 4];
	PhysRay ray;
	uint32_t i;
	int hit = -1;

	*t = 1.0f;
	if (!phys_ray(&ray, from, to))
		return -1;
	for (i = 0; i < 64; i++) {
		s[i / 4].x[i % 4] = i < body_count ? bodies[i].position[0] : 0.0f;
		s[i / 4].y[i % 4] = i < body_count ? bodies[i].position[1] : 0.0f;
		s[i / 4].z[i % 4] = i < body_count ? bodies[i].position[2] : 0.0f;
		s[i / 4].rr[i % 4] = i < body_count ? phys_ray_reach(&bodies[i]) : -1.0f;
	}
	for (i = 0; i < body_count; i++) {
		float at;
		PhysV3 m;

		if ((phys_ray_near(&s[i / 4], &ray, *t) & 8u >> i % 4) &&
			phys_ray_body(&ray, &bodies[i], bodies[i].position, bodies[i].rotation, *t, &at, &m)) {
			hit = (int)i;
			*t = at;
			*n = m;
		}
	}
	return hit;
}

/* lines at one body each, whose answers are known */
static int test_ray_known(void)
{
	int failed = 0;
	PhysV3 n;
	float t;

	reset();
	add_sphere(pv3(0, 0, 0), 1.0f, 1.0f);
	CHECK(cast(pv3(-3, 0, 0), pv3(1, 0, 0), &t, &n) == 0 && fabsf(t - 0.5f) < 1e-6f && n.x < -0.999f, "%f", t);
	CHECK(cast(pv3(-3, 0, 0), pv3(-1.01f, 0, 0), &t, &n) == -1, "ends before it");
	CHECK(cast(pv3(3, 0, 0), pv3(5, 0, 0), &t, &n) == -1, "behind it");
	CHECK(cast(pv3(0.5f, 0, 0), pv3(5, 0, 0), &t, &n) == -1, "starts inside");
	CHECK(cast(pv3(-3, 1.01f, 0), pv3(3, 1.01f, 0), &t, &n) == -1, "past it");
	CHECK(cast(pv3(-3, 0, 0), pv3(-3, 0, 0), &t, &n) == -1, "no line");
	CHECK(cast(pv3(-1000, 0.5f, 0), pv3(1000, 0.5f, 0), &t, &n) == 0 &&
			  fabsf(-1000.0f + 2000.0f * t + sqrtf(0.75f)) < 1e-3f && fabsf(n.y - 0.5f) < 1e-3f, "from far: %f, %f", t, n.y);
	reset();
	turn(add_box(pv3(0, 0, 0), pv3(1, 2, 3), 1.0f), pv3(0, 0, 1), 1.57079633f);	/* 2 along x now */
	CHECK(cast(pv3(-4, 0, 0), pv3(4, 0, 0), &t, &n) == 0 && fabsf(t - 0.25f) < 1e-5f && n.x < -0.999f, "%f", t);
	CHECK(cast(pv3(0, 5, 0), pv3(0, -5, 0), &t, &n) == 0 && fabsf(t - 0.4f) < 1e-5f && n.y > 0.999f, "%f", t);
	CHECK(cast(pv3(0, 0, 0), pv3(0, -5, 0), &t, &n) == -1, "starts inside");
	CHECK(cast(pv3(-4, 1.01f, 0), pv3(4, 1.01f, 0), &t, &n) == -1, "along its side");
	reset();
	turn(add_capsule(pv3(0, 0, 0), 0.5f, 1.5f, 1.0f), pv3(0, 0, 1), 1.57079633f);	/* along x */
	CHECK(cast(pv3(-4, 0, 0), pv3(4, 0, 0), &t, &n) == 0 && fabsf(t - 0.25f) < 1e-5f && n.x < -0.999f, "along its axis: %f", t);
	CHECK(cast(pv3(1, 2, 0), pv3(1, -2, 0), &t, &n) == 0 && fabsf(t - 0.375f) < 1e-5f && n.y > 0.999f, "%f", t);
	CHECK(cast(pv3(1.4f, 0, 0), pv3(1.4f, 5, 0), &t, &n) == -1, "starts inside");
	CHECK(cast(pv3(1.95f, 1, 0.4f), pv3(1.95f, -1, 0.4f), &t, &n) == -1, "past its end");
	reset();
	add_plane(pv3(0, 1, 0), 1.0f);
	CHECK(cast(pv3(7, 5, 0), pv3(9, -3, 0), &t, &n) == 0 && fabsf(t - 0.5f) < 1e-6f && n.y == 1.0f, "%f", t);
	CHECK(cast(pv3(0, 5, 0), pv3(0, 1.01f, 0), &t, &n) == -1, "ends above it");
	CHECK(cast(pv3(0, 0, 0), pv3(0, 5, 0), &t, &n) == -1, "from below");
	CHECK(cast(pv3(0, 5, 0), pv3(9, 5, 0), &t, &n) == -1, "along it");
	return failed;
}

/* a capsule against everything: its line's points tried one by one say how near the two are, the
 * points lie on both, and swapping them only turns the normal round */
static int test_capsule_contacts(void)
{
	static const char *const names[] = { "sphere", "capsule", "box", "plane" };
	int failed = 0, n, i, touching[4] = { 0 }, two[4] = { 0 }, through = 0;

	srand(31);
	for (n = 0; n < 24000; n++) {
		const int with = n % 4, flat = n % 8 >= 4;
		PhysBody *a, *b;
		PhysManifold m, w;
		PhysM3 r;
		PhysV3 nm, c;
		float nearest = 1e30f, least = 1e30f, after = 1e30f, off_a = 0.0f, off_b = 0.0f;

		reset();
		b = add_capsule(pv3(1.4f * rnd2(), 1.4f * rnd2(), 1.4f * rnd2()), 0.1f + 0.3f * rnd(), 0.8f * rnd(), 1.0f);
		if (with == 0)
			a = add_sphere(pv3(0, 0, 0), 0.1f + 0.5f * rnd(), 1.0f);
		else if (with == 1)
			a = add_capsule(pv3(0, 0, 0), 0.1f + 0.3f * rnd(), 0.8f * rnd(), 1.0f);
		else if (with == 2)
			a = add_box(pv3(0, 0, 0), pv3(0.2f + 0.6f * rnd(), 0.2f + 0.6f * rnd(), 0.2f + 0.6f * rnd()), 1.0f);
		else
			a = add_plane(pv3(0, 1, 0), 0.0f);
		if (flat) {	/* lying on each other, or nearly */
			turn(b, pv3(1, 0.02f * rnd2(), 0.02f * rnd2()), 1.5707963f + 0.02f * rnd2());
			if (with == 1)
				turn(a, pv3(1, 0, 0), 1.5707963f);
		} else {
			turn_random(b);
			if (with != 3)
				turn_random(a);
		}
		r = pm_from_quat(b->rotation);
		c = pv_load(b->position);
		for (i = 0; i <= 200; i++)
			nearest = pf_min(nearest, beyond(a, pv_madd(c, r.c[1], b->size[1] * (0.01f * (float)i - 1.0f))));
		nearest -= b->size[0];
		phys_collide(a, b, 0, 1, 0, 0, &m);
		if (!m.count) {
			CHECK(nearest > PHYS_MARGIN - 1e-3f, "%s %d: missed at %f", names[with], n, nearest);
			continue;
		}
		touching[with]++;
		two[with] += m.count == 2;
		nm = pv_load(m.normal);
		CHECK(fabsf(pv_dot(nm, nm) - 1.0f) < 1e-3f, "%s %d: normal's length %f", names[with], n, pv_dot(nm, nm));
		for (i = 0; i < (int)m.count; i++) {
			const PhysV3 p = pv_load(m.points[i].position);
			const float half = 0.5f * m.points[i].separation;
			const float on_a = beyond(a, pv_madd(p, nm, -half)), on_b = beyond(b, pv_madd(p, nm, half));

			/* the deepest exactly; the other end of a line not quite parallel may lie a little beside an edge,
			 * or inside the capsule. A deep one's points may lie inside */
			if (2.0f * half < least) {
				least = 2.0f * half;
				off_a = on_a;
				off_b = on_b;
			}
			CHECK(on_a < 0.04f && on_b < 4e-3f, "%s %d: point %d of %u at %f is off: %f %f (nearest %f)", names[with], n, i, m.count,
				  2.0f * half, on_a, on_b, nearest);
		}
		CHECK(off_a < 4e-3f && off_b < 4e-3f && (nearest < -0.05f || (off_a > -4e-3f && off_b > -4e-3f)),
			  "%s %d: deepest point at %f is off: %f %f (nearest %f)", names[with], n, least, off_a, off_b, nearest);
		if (with == 3 || nearest > 0.001f - b->size[0]) {
			CHECK(fabsf(least - nearest) < 4e-3f, "%s %d: %f deep, not %f", names[with], n, least, nearest);
		} else {
			/* the line runs through: moved apart as said, they only touch */
			through++;
			for (i = 0; i <= 200; i++)
				after = pf_min(after, beyond(a, pv_madd(pv_madd(c, nm, -least), r.c[1], b->size[1] * (0.01f * (float)i - 1.0f))));
			CHECK(fabsf(after - b->size[0]) < 0.02f, "%s %d: %f apart after moving out by %f", names[with], n, after - b->size[0], -least);
		}
		phys_collide(b, a, 0, 1, 0, 0, &w);
		if (with != 1)
			CHECK(w.count == m.count && pv_dot(nm, pv_load(w.normal)) < -0.999f, "%s %d: swapped", names[with], n);
	}
	for (i = 0; i < 4; i++) {
		INFO("%s: %d touch, %d at two points", names[i], touching[i], two[i]);
		CHECK(touching[i] > 500 && (i == 0 || two[i] > 100), "%s: %d touch, %d at two points", names[i], touching[i], two[i]);
	}
	CHECK(through > 100, "%d", through);
	return failed;
}

/* capsules come to rest lying, on their round end only while upright, and sleep */
static int test_capsule_rest(void)
{
	int failed = 0, i, k;
	PhysBody *b;
	PhysM3 r;

	reset();
	add_plane(pv3(0, 1, 0), 0);
	for (i = 0; i < 6; i++)
		turn(add_capsule(pv3(3.0f * (float)i, 2, 0), 0.3f, 0.5f, 2.0f), pv3(1, 0.3f * (float)i, 0.2f), 0.3f * (float)i + 0.1f);
	b = add_capsule(pv3(0, 2, 5), 0.3f, 0.5f, 2.0f);	/* upright */
	turn(b, pv3(0, 1, 0), 1.0f);
	b->inv_inertia[0] = b->inv_inertia[1] = b->inv_inertia[2] = 0.0f;
	step.still_speed = 0.1f;
	run(10.0f);
	for (i = 1; i < 7; i++) {
		r = pm_from_quat(bodies[i].rotation);
		CHECK(fabsf(r.c[1].y) < 0.03f && fabsf(bodies[i].position[1] - 0.3f) < 0.01f, "%d: height %f, axis' %f", i,
			  bodies[i].position[1], r.c[1].y);
		CHECK(bodies[i].flags & PHYS_BODY_ASLEEP, "%d: awake at speed %f", i, speed(&bodies[i]));
	}
	r = pm_from_quat(b->rotation);
	CHECK(r.c[1].y > 0.9999f && fabsf(b->position[1] - 0.8f) < 0.01f && (b->flags & PHYS_BODY_ASLEEP), "upright: height %f, axis' %f",
		  b->position[1], r.c[1].y);

	/* pushed, it slides and stands; friction stops it as it stops a box: v^2 / (2 mu g) */
	b->velocity[0] = 3.0f;
	b->still = 0.0f;
	b->flags &= ~PHYS_BODY_ASLEEP;
	run(3.0f);
	r = pm_from_quat(b->rotation);
	CHECK(r.c[1].y > 0.9999f && fabsf(b->position[0] - 9.0f / (2.0f * 0.5f * 10.0f)) < 0.05f, "slid %f, axis' height %f",
		  b->position[0], r.c[1].y);

	/* a board across two lying capsules, a box on it: they stay */
	reset();
	add_plane(pv3(0, 1, 0), 0);
	for (k = -1; k <= 1; k += 2)
		turn(add_capsule(pv3((float)k, 0.25f, 0), 0.25f, 0.5f, 5.0f), pv3(1, 0, 0), 1.5707963f);
	add_box(pv3(0, 0.6f, 0), pv3(1.5f, 0.1f, 0.5f), 5.0f);
	add_box(pv3(0, 0.95f, 0), pv3(0.25f, 0.25f, 0.25f), 5.0f);
	step.still_speed = 0.1f;
	run(8.0f);
	CHECK(fabsf(bodies[4].position[1] - 0.95f) < 0.02f && fabsf(bodies[4].position[0]) < 0.05f && fabsf(bodies[1].position[0] + 1.0f) < 0.05f,
		  "box at %f %f, capsule at %f", bodies[4].position[0], bodies[4].position[1], bodies[1].position[0]);
	CHECK(bodies[4].flags & PHYS_BODY_ASLEEP, "awake at speed %f", speed(&bodies[4]));
	return failed;
}

/* a heap of all shapes in a pit comes to rest, none gone through the floor or a wall */
static int test_capsule_pile(void)
{
	int failed = 0, i, asleep = 0;
	float deep = 0.0f;

	reset();
	srand(17);
	add_plane(pv3(0, 1, 0), 0);
	add_plane(pv3(1, 0, 0), -4);
	add_plane(pv3(-1, 0, 0), -4);
	add_plane(pv3(0, 0, 1), -4);
	add_plane(pv3(0, 0, -1), -4);
	for (i = 0; i < 300; i++) {
		const PhysV3 at = pv3(3.3f * rnd2(), 1.0f + 0.04f * (float)i, 3.3f * rnd2());
		PhysBody *b = i % 6 == 0 ? add_sphere(at, 0.25f, 1.0f) : i % 3 == 0 ? add_box(at, pv3(0.25f, 0.2f, 0.3f), 1.0f)
						: add_capsule(at, 0.15f + 0.1f * rnd(), 0.35f * rnd(), 1.0f);

		turn_random(b);
		b->angular_damping = 0.05f;
	}
	step.still_speed = 0.1f;
	run(20.0f);
	for (i = 5; i < (int)body_count; i++) {
		const PhysV3 y = bodies[i].shape == PHYS_CAPSULE ? phys_capsule_half(&bodies[i]) : pv3(0, 0, 0);

		asleep += (bodies[i].flags & PHYS_BODY_ASLEEP) != 0;
		if (bodies[i].shape != PHYS_BOX)
			deep = pf_max(deep, bodies[i].size[0] + pf_abs(y.y) - bodies[i].position[1]);
		CHECK(fabsf(bodies[i].position[0]) < 4.0f && fabsf(bodies[i].position[2]) < 4.0f && bodies[i].position[1] > 0.0f, "%d is out", i);
	}
	INFO("%d of 300 asleep, deepest in the floor %f", asleep, deep);
	CHECK(asleep > 270 && deep < 0.03f, "%d asleep, %f deep", asleep, deep);
	return failed;
}

/* random lines through random bodies: the hit is on the body's surface and faces the line, and no
 * point of the line before it is in any body, found by trying many */
static int test_ray_random(void)
{
	int failed = 0, set, i, k, hits = 0, lines = 0;

	srand(21);
	for (set = 0; set < 60; set++) {
		reset();
		if (set % 3 == 0)
			add_plane(pv3(0, 1, 0), -3.0f);
		while (body_count < 24) {
			const PhysV3 at = pv3(5.0f * rnd2(), 3.0f * rnd2(), 5.0f * rnd2());
			PhysBody *b;

			if (body_count % 3 == 0)
				b = add_sphere(at, 0.2f + rnd(), 1.0f);
			else if (body_count % 3 == 1)
				b = add_capsule(at, 0.1f + 0.5f * rnd(), 1.5f * rnd(), 1.0f);
			else
				b = add_box(at, pv3(0.1f + rnd(), 0.1f + rnd(), 0.1f + rnd()), 1.0f);
			turn(b, pv3(rnd2(), rnd2(), rnd2() + 1.5f), 6.0f * rnd());
		}
		for (i = 0; i < 100; i++, lines++) {
			const PhysV3 from = pv3(8.0f * rnd2(), 5.0f * rnd2(), 8.0f * rnd2()), to = pv3(8.0f * rnd2(), 5.0f * rnd2(), 8.0f * rnd2());
			const PhysV3 d = pv_sub(to, from);
			PhysV3 n = pv3(0, 0, 0);
			float t;
			const int hit = cast(from, to, &t, &n);

			if (hit >= 0) {
				const PhysV3 at = pv_madd(from, d, t);
				const float out = beyond(&bodies[hit], at), up = beyond(&bodies[hit], pv_madd(at, n, 0.01f));

				hits++;
				CHECK(fabsf(out) < 1e-4f && t >= 0.0f && t < 1.0f, "%f from the surface, t %f", out, t);
				CHECK(fabsf(up - 0.01f) < 2e-4f && pv_dot(n, d) < 0.0f && fabsf(pv_dot(n, n) - 1.0f) < 1e-4f, "normal: %f", up);
			}
			for (k = 0; k < (int)body_count; k++) {
				int j;

				if (beyond(&bodies[k], from) <= 0.0f) {
					CHECK(k != hit, "it starts inside");
					continue;
				}
				for (j = 0; j < 400 && (float)j / 400.0f < t; j++)
					if (beyond(&bodies[k], pv_madd(from, d, (float)j / 400.0f)) < -1e-4f)
						break;
				CHECK(j == 400 || (float)j / 400.0f >= t, "body %d is in the way at %f, hit %d at %f", k, (float)j / 400.0f, hit, t);
			}
		}
	}
	INFO("%d of %d lines hit", hits, lines);
	CHECK(hits > lines / 5 && hits < lines, "%d", hits);	/* neither all nor hardly any */
	return failed;
}

/* balls through the same kind of crowd: each stops where it touches, and nothing is in its way before */
static int test_ball_random(void)
{
	int failed = 0, set, i, k, hits = 0, edges = 0, balls = 0;

	srand(22);
	for (set = 0; set < 60; set++) {
		reset();
		if (set % 3 == 0)
			add_plane(pv3(0, 1, 0), -3.0f);
		while (body_count < 24) {
			const PhysV3 at = pv3(5.0f * rnd2(), 3.0f * rnd2(), 5.0f * rnd2());
			PhysBody *b;

			if (body_count % 4 == 0)
				b = add_sphere(at, 0.2f + rnd(), 1.0f);
			else if (body_count % 4 == 1)
				b = add_capsule(at, 0.1f + 0.5f * rnd(), 1.5f * rnd(), 1.0f);
			else
				b = add_box(at, pv3(0.05f + rnd(), 0.05f + rnd(), 0.05f + rnd()), 1.0f);
			turn(b, pv3(rnd2(), rnd2(), rnd2() + 1.5f), set % 2 ? 6.0f * rnd() : 0.0f);
		}
		for (i = 0; i < 100; i++, balls++) {
			const PhysV3 from = pv3(8.0f * rnd2(), 5.0f * rnd2(), 8.0f * rnd2()), to = pv3(8.0f * rnd2(), 5.0f * rnd2(), 8.0f * rnd2());
			const PhysV3 d = pv_sub(to, from);
			const float radius = 0.05f + 0.6f * rnd();
			float t = 1.0f;
			int hit = -1;
			PhysV3 n = pv3(0, 0, 0);
			PhysRay ray;

			phys_ray(&ray, from, to);
			for (k = 0; k < (int)body_count; k++) {
				const PhysBody *b = &bodies[k];
				PhysSpheres4 s = { pf4(b->position[0]), pf4(b->position[1]), pf4(b->position[2]), pf4(phys_ray_reach(b)) };
				const float limit = t;
				float at;
				PhysV3 m;

				if (!phys_ball_body(&ray, radius, b, b->position, b->rotation, limit, &at, &m))
					continue;
				CHECK(phys_ball_near(&s, &ray, radius, limit) == 15, "left out");
				s.rr = pf4(-1.0f);
				CHECK(phys_ball_near(&s, &ray, 3.0f, limit) == 0, "no body");
				hit = k;
				t = at;
				n = m;
			}
			if (hit >= 0) {
				const PhysV3 at = pv_madd(from, d, t);
				const float out = beyond(&bodies[hit], at), up = beyond(&bodies[hit], pv_madd(at, n, 0.01f));

				hits++;
				edges += bodies[hit].shape == PHYS_BOX && pf_max(pf_abs(n.x), pf_max(pf_abs(n.y), pf_abs(n.z))) < 0.999f && set % 2 == 0;
				CHECK(fabsf(out - radius) < 2e-4f && t >= 0.0f && t < 1.0f, "%f from the surface, radius %f, t %f", out, radius, t);
				CHECK(fabsf(up - radius - 0.01f) < 3e-4f && pv_dot(n, d) < 0.0f && fabsf(pv_dot(n, n) - 1.0f) < 1e-4f, "normal: %f", up);
			}
			for (k = 0; k < (int)body_count; k++) {
				int j;

				if (beyond(&bodies[k], from) <= radius) {
					CHECK(k != hit, "it starts inside");
					continue;
				}
				for (j = 0; j < 400 && (float)j / 400.0f < t; j++)
					if (beyond(&bodies[k], pv_madd(from, d, (float)j / 400.0f)) < radius - 2e-4f)
						break;
				CHECK(j == 400 || (float)j / 400.0f >= t, "body %d is in the way at %f, hit %d at %f", k, (float)j / 400.0f, hit, t);
			}
		}
	}
	INFO("%d of %d balls hit, %d of them an edge of a straight box", hits, balls, edges);
	CHECK(hits > balls / 5 && hits < balls && edges > 50, "%d, %d", hits, edges);
	return failed;
}

static float random_in(float lo, float hi)
{
	return lo + (hi - lo) * (float)rand() / (float)RAND_MAX;
}

static PhysF4 random_unit(void)
{
	const PhysF4 v = { random_in(-1, 1), random_in(-1, 1), random_in(0.1f, 1), 0.0f };

	return v * pf4_rsqrt(pf4_dot(v, v));
}

/* a contact's points of a finished batch: id and impulses */
static void impulses_of(const PhysBatch *b, uint32_t lane, PhysF4 *out)
{
	uint32_t k;

	for (k = 0; k < (phys_batch_contact(b, lane) & 7); k++)
		out[k] = *phys_batch_impulse(b, lane, k);
}

/* the groups of four: every contact once, none with a moving body of another's; and the solver's
 * loops for four give what those for one give */
static int test_groups(void)
{
	enum { BODIES = 200, CONTACTS = 1200 };
	static PhysSolverBody start[BODIES], one[BODIES], four[BODIES];
	static PhysConstraint before[CONTACTS];
	static uint8_t seen[CONTACTS];
	PhysBatch *batches = (PhysBatch *)work.constraints;
	PhysWindow window;
	uint32_t i, k, j, count = 0, grouped = 0;
	float worst = 0.0f;
	int failed = 0;

	srand(5);
	memset(seen, 0, sizeof(seen));
	for (i = 0; i < BODIES; i++) {
		PhysSolverBody *s = &start[i];
		const float mass = i % 7 ? random_in(0.2f, 2.0f) : 0.0f;		/* some do not move */

		memset(s, 0, sizeof(*s));
		for (k = 0; k < 3; k++) {
			s->v[k] = random_in(-2, 2);
			s->w[k] = random_in(-2, 2);
			s->dp[k] = random_in(-0.01f, 0.01f);
			s->dr[k] = random_in(-0.01f, 0.01f);
			s->inertia[k][k] = 5.0f * mass;
		}
		s->inertia[0][1] = s->inertia[1][0] = 0.5f * mass;
		s->inertia[1][2] = s->inertia[2][1] = -0.7f * mass;
		s->has[PHYS_HAS_INV_MASS] = mass;
	}
	for (i = 0; i < CONTACTS; i++) {
		PhysConstraint *c = &before[i];
		const uint32_t points = 1 + (uint32_t)rand() % PHYS_POINTS_MAX;

		memset(c, 0, sizeof(*c));
		do {
			c->a = (uint16_t)(rand() % BODIES);
			c->b = (uint16_t)(rand() % BODIES);
		} while (c->a == c->b || (c->a % 7 == 0 && c->b % 7 == 0));
		c->contact = i * 8 + points;
		c->friction = random_in(0, 1);
		c->restitution = rand() % 2 ? 0.5f : 0.0f;
		c->normal = random_unit();
		pf4_basis(c->normal, &c->t1, &c->t2);
		c->normal[3] = 30.0f;
		c->t1[3] = 0.9f;
		c->t2[3] = 0.1f;
		for (k = 0; k < points; k++) {
			PhysRow *r = &c->rows[k];
			const uint32_t id = i * 16 + k;

			r->ra = (PhysF4){ random_in(-0.5f, 0.5f), random_in(-0.5f, 0.5f), random_in(-0.5f, 0.5f), random_in(-0.02f, 0.02f) };
			r->rb = (PhysF4){ random_in(-0.5f, 0.5f), random_in(-0.5f, 0.5f), random_in(-0.5f, 0.5f), random_in(0.1f, 0.3f) };
			r->has = (PhysF4){ random_in(0.1f, 0.2f), random_in(-3, 0), 0.0f, random_in(0, 1) };
			r->tangent = (PhysF4){ random_in(-0.1f, 0.1f), random_in(-0.1f, 0.1f), 0.0f, 0.0f };
			memcpy((char *)&r->tangent + 8, &id, 4);
		}
	}
	memcpy(work.constraints, before, sizeof(before));
	phys_window_start(&window, work.open, work.in, BODIES);
	for (i = 0; i < CONTACTS; i++) {
		count += phys_window_add(&window, &work.constraints[i], start, &batches[count]);
		CHECK(count * 4 <= i + 1, "batch %u over contact %u", count, i);
	}
	while (phys_window_end(&window, &batches[count]))
		count++;
	CHECK(count == CONTACTS / 4, "%u batches", count);
	for (i = 0; i < BODIES; i++)
		CHECK(!work.in[i], "body %u still in a group", i);

	for (i = 0; i < count; i++) {
		PhysBatch *b = &batches[i];
		const int is_four = phys_is_four(b) != 0;
		PhysConstraint alone[4];
		uint32_t place[4];

		grouped += is_four ? 4 : 0;
		for (k = 0; k < 4; k++) {
			const uint32_t contact = phys_batch_contact(b, k);

			place[k] = contact >> 3;
			CHECK(contact && place[k] < CONTACTS && !seen[place[k]], "contact %u", place[k]);
			if (!contact || place[k] >= CONTACTS)
				return 1;
			seen[place[k]] = 1;
			alone[k] = before[place[k]];
			CHECK(contact == alone[k].contact, "contact %x, not %x", contact, alone[k].contact);
			for (j = 0; is_four && j < k; j++)
				CHECK((alone[j].a % 7 == 0 || (alone[j].a != alone[k].a && alone[j].a != alone[k].b)) &&
					  (alone[j].b % 7 == 0 || (alone[j].b != alone[k].a && alone[j].b != alone[k].b)),
					  "contacts %u and %u share a body", place[j], place[k]);
		}
		memcpy(one, start, sizeof(one));
		memcpy(four, start, sizeof(four));
		phys_warm_start(alone, 4, one);
		phys_solve(alone, 4, one, 1 / 240.0f, 1);
		phys_solve(alone, 4, one, 1 / 240.0f, 0);
		phys_bounce(alone, 4, one);
		phys_warm_start_batches(b, 1, four);
		phys_solve_batches(b, 1, four, 1 / 240.0f, 1);
		phys_solve_batches(b, 1, four, 1 / 240.0f, 0);
		phys_bounce_batches(b, 1, four);
		phys_batch_finish(b);
		for (k = 0; k < BODIES; k++)
			for (j = 0; j < 3; j++)
				worst = pf_max(worst, pf_max(fabsf(one[k].v[j] - four[k].v[j]), fabsf(one[k].w[j] - four[k].w[j])));
		for (k = 0; k < 4; k++) {
			PhysF4 got[PHYS_POINTS_MAX];

			impulses_of(b, k, got);
			for (j = 0; j < phys_points(&alone[k]); j++) {
				const PhysRow *r = &alone[k].rows[j];
				uint32_t id;

				memcpy(&id, &got[j], 4);
				CHECK(id == place[k] * 16 + j, "point %x of contact %u", id, place[k]);
				worst = pf_max(worst, fabsf(got[j][1] - r->has[PHYS_ROW_IMPULSE]));
				worst = pf_max(worst, pf_max(fabsf(got[j][2] - r->tangent[0]), fabsf(got[j][3] - r->tangent[1])));
			}
		}
	}
	INFO("%u of %u in groups, four and one differ by %g at most", grouped, CONTACTS, worst);
	CHECK(grouped > CONTACTS * 9 / 10, "%u in groups", grouped);
	CHECK(worst < 1e-3f, "four and one differ by %f", worst);
	return failed;
}

/* boxes on a loose slab: all contacts share it, so there are no groups, and they are solved one by one */
static int test_slab(void)
{
	int failed = 0, i, on = 0;
	uint32_t s, single = 0;

	reset();
	add_plane(pv3(0, 1, 0), 0.0f);
	add_box(pv3(0, 0.25f, 0), pv3(4, 0.25f, 4), 200.0f);
	for (i = 0; i < 100; i++)
		add_box(pv3((i % 10 - 4.5f) * 0.7f, 0.72f, (i / 10 - 4.5f) * 0.7f), pv3(0.2f, 0.2f, 0.2f), 1.0f);
	run(3.0f);
	for (s = 0; s < (work.manifold_count + 3) / 4; s++)
		single += !phys_is_four((const PhysBatch *)work.constraints + s);
	for (i = 2; i < (int)body_count; i++)
		on += fabsf(bodies[i].position[1] - 0.7f) < 0.01f && speed(&bodies[i]) < 0.02f;
	INFO("%u contacts, %u batches without groups, %d of 100 at rest", work.manifold_count, single, on);
	CHECK(work.manifold_count == 101, "%u contacts", work.manifold_count);
	CHECK(single > 20, "%u batches without groups", single);
	CHECK(on == 100, "%d of 100 at rest", on);
	CHECK(fabsf(bodies[1].position[1] - 0.25f) < 0.01f, "the slab at %f", bodies[1].position[1]);
	return failed;
}

/*---------------------------------------------------------------------------------------------*/

/* a landscape of 40 x 40 squares around the origin */
#define FIELD	41
static float field_heights[FIELD * FIELD];

static PhysBody *add_ground(float spacing)
{
	PhysBody *b = add(PHYS_GROUND, pv3(-20.0f * spacing, 0, -20.0f * spacing), pv3(spacing, 0, 0), 0.0f);
	float top = -1e30f;
	int i;

	for (i = 0; i < FIELD * FIELD; i++)
		top = pf_max(top, field_heights[i]);
	b->size[1] = top;
	b->points = FIELD | FIELD << 16;
	b->heights = (uint64_t)(uintptr_t)field_heights;
	return b;
}

/* heights that make the plane n . p = 0 */
static void tilt_field(PhysV3 n, float spacing)
{
	int i, k;

	for (k = 0; k < FIELD; k++)
		for (i = 0; i < FIELD; i++)
			field_heights[k * FIELD + i] = -((float)(i - 20) * n.x + (float)(k - 20) * n.z) * spacing / n.y;
}

static float field_height(const PhysBody *g, float x, float z)
{
	const float fx = pf_clamp((x - g->position[0]) / g->size[0], 0, FIELD - 1.001f);
	const float fz = pf_clamp((z - g->position[2]) / g->size[0], 0, FIELD - 1.001f);
	const int i = (int)fx, k = (int)fz;
	const float u = fx - (float)i, v = fz - (float)k, *h = &field_heights[k * FIELD + i];

	return u + v <= 1.0f ? h[0] + u * (h[1] - h[0]) + v * (h[FIELD] - h[0])
						 : h[FIELD + 1] - (1 - u) * (h[FIELD + 1] - h[FIELD]) - (1 - v) * (h[FIELD + 1] - h[1]);
}

/* hills, and some noise */
static void rough_field(float hills, float noise)
{
	int i, k;

	for (k = 0; k < FIELD; k++)
		for (i = 0; i < FIELD; i++)
			field_heights[k * FIELD + i] = hills * (sinf(0.35f * (float)i) + cosf(0.3f * (float)k)) + noise * rnd2();
}

static void collide_ground(const PhysBody *g, const PhysBody *b, PhysManifold *m)
{
	PhysGround under;

	phys_collide(g, b, 0, 1, 0, phys_ground_here(g, b, &under) ? &under : 0, m);
}

static PhysBody *add_any(int kind, PhysV3 at, float size, float mass)
{
	return kind == 0 ? add_sphere(at, size, mass)
		 : kind == 1 ? add_capsule(at, 0.5f * size, size * (0.2f + 1.3f * rnd()), mass)
					 : add_box(at, pv3(size * (0.4f + rnd()), size * (0.4f + rnd()), size * (0.4f + rnd())), mass);
}

/* a landscape that is a tilted plane touches as the plane does, whatever the size of its squares */
static int test_ground_plane(void)
{
	int failed = 0, k, touched[3] = { 0, 0, 0 };
	float worst = 0.0f, turned = 0.0f;

	srand(31);
	for (k = 0; k < 60000; k++) {
		const int kind = k % 3;
		const float spacing = 0.3f + 2.0f * rnd();
		PhysV3 n = pv3(rnd2(), 0.7f + rnd(), rnd2());
		PhysManifold m, p;
		PhysBody *ground, *plane, *b;
		float deep = 1e30f, deep_plane = 1e30f, most = 0.0f, most_plane = 0.0f;
		uint32_t i, j;

		n = pv_scale(n, 1.0f / sqrtf(pv_dot(n, n)));
		reset();
		tilt_field(n, spacing);
		ground = add_ground(spacing);
		plane = add_plane(n, 0.0f);
		b = add_any(kind, pv3(3.0f * rnd2(), 0, 3.0f * rnd2()), 0.2f + rnd(), 1.0f);
		turn_random(b);
		if (k % 5 == 0)		/* flat on it */
			turn(b, pv3(n.z, 0, -n.x + 1e-6f), acosf(n.y));
		b->position[1] = -(b->position[0] * n.x + b->position[2] * n.z) / n.y;
		phys_collide(plane, b, 0, 1, 0, 0, &p);
		/* until it just touches, more or less */
		for (i = 0; i < p.count; i++)
			deep_plane = pf_min(deep_plane, p.points[i].separation);
		pv_store(b->position, pv_madd(pv_load(b->position), n, -deep_plane - 0.03f + 0.06f * rnd()));
		phys_collide(plane, b, 0, 1, 0, 0, &p);
		collide_ground(ground, b, &m);
		for (i = 0, deep_plane = 1e30f; i < p.count; i++) {
			deep_plane = pf_min(deep_plane, p.points[i].separation);
			for (j = 0; j < i; j++) {
				const PhysV3 d = pv_sub(pv_load(p.points[i].position), pv_load(p.points[j].position));

				/* of those in the air the farthest need not be the same */
				if (pf_max(p.points[i].separation, p.points[j].separation) < 0.001f)
					most_plane = pf_max(most_plane, sqrtf(pv_dot(d, d)));
			}
		}
		for (i = 0; i < m.count; i++) {
			deep = pf_min(deep, m.points[i].separation);
			for (j = 0; j < i; j++) {
				const PhysV3 d = pv_sub(pv_load(m.points[i].position), pv_load(m.points[j].position));
				most = pf_max(most, sqrtf(pv_dot(d, d)));
			}
		}
		if (!p.count || !m.count) {
			CHECK(p.count == m.count || (p.count ? deep_plane : deep) > PHYS_MARGIN - 2e-4f, "%d: kind %d, %u and %u points, %f %f", k,
				  kind, m.count, p.count, deep, deep_plane);
			continue;
		}
		touched[kind]++;
		worst = pf_max(worst, pf_abs(deep - deep_plane));
		turned = pf_max(turned, 1.0f - pv_dot(pv_load(m.normal), n));
		CHECK(pf_abs(deep - deep_plane) < 3e-4f && 1.0f - pv_dot(pv_load(m.normal), n) < 1e-4f, "%d: kind %d, spacing %f: %f, plane %f; %f off",
			  k, kind, spacing, deep, deep_plane, 1.0f - pv_dot(pv_load(m.normal), n));
		CHECK(most > most_plane - 0.05f || most_plane < 0.1f, "%d: kind %d: %u points %f apart, the plane's %u: %f", k, kind, m.count,
			  most, p.count, most_plane);
		if (failed)
			break;
	}
	INFO("%d balls, %d capsules, %d boxes; at most %f m and %f of the normal off", touched[0], touched[1], touched[2], worst, turned);
	CHECK(touched[0] > 5000 && touched[1] > 5000 && touched[2] > 5000, "too few");
	return failed;
}

/* the least height of a body's points over the ground, straight up from it, by trying many */
static float gap_over(const PhysBody *g, const PhysBody *b)
{
	PhysBounds e;
	float least = 1e30f, x0, z0, wide, deep, at_x = 0, at_z = 0;
	int i, k, round;
	const int steps = 40;

	phys_bounds(b, &e);
	x0 = e.min[0];
	z0 = e.min[2];
	wide = e.max[0] - x0;
	deep = e.max[2] - z0;
	/* then closer around the least so far */
	for (round = 0; round < 4; round++, wide *= 0.15f, deep *= 0.15f, x0 = at_x - 0.5f * wide, z0 = at_z - 0.5f * deep)
	for (k = 0; k <= steps; k++)
		for (i = 0; i <= steps; i++) {
			const float x = x0 + wide * (float)i / (float)steps;
			const float z = z0 + deep * (float)k / (float)steps;
			PhysRay ray;
			PhysV3 n;
			float t, over;

			phys_ray(&ray, pv3(x, e.min[1] - 1.0f, z), pv3(x, e.max[1] + 1.0f, z));
			if (!phys_ray_body(&ray, b, b->position, b->rotation, 1.0f, &t, &n))
				continue;
			over = ray.from.y + t * ray.along.y - field_height(g, x, z);
			if (over < least) {
				least = over;
				at_x = x;
				at_z = z;
			}
		}
	return least;
}

/* on rough ground: whatever is in it has a contact, whatever is well above it has none */
static int test_ground_rough(void)
{
	int failed = 0, k, in = 0, over = 0, near = 0, points = 0;
	float deepest = 0.0f;

	srand(32);
	for (k = 0; k < 4000; k++) {
		PhysManifold m;
		PhysBody *ground, *b;
		float gap, least = 1e30f;
		uint32_t i;

		if (k % 50 == 0)
			rough_field(1.5f * rnd(), 0.6f * rnd());
		reset();
		ground = add_ground(0.5f + rnd());
		b = add_any(k % 3, pv3(6.0f * rnd2(), 0, 6.0f * rnd2()), 0.2f + rnd(), 1.0f);
		turn_random(b);
		b->position[1] = 10.0f;
		gap = gap_over(ground, b);
		b->position[1] += -gap - 0.1f + 0.2f * rnd();
		gap = gap_over(ground, b);
		collide_ground(ground, b, &m);
		for (i = 0; i < m.count; i++)
			least = pf_min(least, m.points[i].separation);
		points += (int)m.count;
		if (gap < -0.002f) {
			in++;
			CHECK(m.count && least < 0.0f, "%d: kind %d, %f in the ground: %u points, %f", k, k % 3, -gap, m.count, least);
			CHECK(!m.count || least > 1.5f * gap - 0.01f, "%d: kind %d, %f in the ground, not %f", k, k % 3, -gap, -least);
			deepest = pf_min(deepest, least);
		} else if (gap > 0.01f) {
			over++;
			CHECK(!m.count || least > -0.002f, "%d: kind %d, %f over the ground: %f", k, k % 3, gap, least);
		} else {
			near++;
			CHECK(m.count && least < PHYS_MARGIN, "%d: kind %d, %f over the ground: %u points", k, k % 3, gap, m.count);
		}
		CHECK(!m.count || m.normal[1] > 0.0f, "a normal down: %f", m.normal[1]);
		CHECK(!m.count || pf_abs(pv_dot(pv_load(m.normal), pv_load(m.normal)) - 1.0f) < 1e-4f, "not a unit normal");
	}
	INFO("%d in the ground, %d over it, %d near; %.1f points each", in, over, near, (double)points / k);
	return failed;
}

/* a slope as wide as the field: balls and capsules roll as on a plane, boxes rest or slide */
static int test_ground_slope(void)
{
	static const float angles[3] = { 0.2f, 0.4f, 0.6f };
	int failed = 0, k;

	for (k = 0; k < 3; k++) {
		const float a = angles[k], g = 10.0f * sinf(a);
		const PhysV3 n = pv3(sinf(a), cosf(a), 0);
		PhysBody *ball, *roller, *box;

		reset();
		tilt_field(n, 1.0f);
		add_ground(1.0f);
		ball = add_sphere(pv3(-10 + n.x * 0.5f, 0, 5.3f), 0.5f, 2.0f);
		ball->position[1] = (0.5f - n.x * ball->position[0]) / n.y;
		roller = add_capsule(pv3(-10, 0, 0.2f), 0.3f, 0.7f, 2.0f);
		roller->position[1] = (0.3f - n.x * roller->position[0]) / n.y;
		turn(roller, pv3(1, 0, 0), 1.57079633f);
		box = add_box(pv3(-10, 0, -5.4f), pv3(0.4f, 0.3f, 0.5f), 2.0f);
		box->position[1] = (0.3f - n.x * box->position[0]) / n.y;
		turn(box, pv3(0, 0, 1), -a);
		run(1.5f);
		{
			const float vb = ball->velocity[0] / cosf(a), vr = roller->velocity[0] / cosf(a), vs = box->velocity[0] / cosf(a);
			/* 5/7 for a ball; for this capsule somewhat less than a cylinder's 2/3 and a ball's */
			const float want = 1.5f * g * 5.0f / 7.0f, slide = 1.5f * pf_max(g - 0.5f * 10.0f * cosf(a), 0.0f);

			INFO("slope %.1f: ball %.3f (%.3f), capsule %.3f, box %.3f (%.3f)", a, vb, want, vr, vs, slide);
			CHECK(pf_abs(vb - want) < 0.03f * want, "ball: %f, not %f", vb, want);
			CHECK(vr > 0.9f * want && vr < 1.03f * want, "capsule: %f of %f", vr, want);
			CHECK(pf_abs(vs - slide) < 0.05f, "box: %f, not %f", vs, slide);
			CHECK(pf_abs(ball->position[2] - 5.3f) < 0.02f && pf_abs(roller->position[2] - 0.2f) < 0.02f &&
					  pf_abs(box->position[2] + 5.4f) < 0.02f, "off to the side: %f %f %f", ball->position[2], roller->position[2],
				  box->position[2]);
		}
	}
	return failed;
}

/* in a valley, on a ridge, over a cliff's edge: they come to rest, and stay */
static int test_ground_rest(void)
{
	int failed = 0, i, k, form;

	for (form = 0; form < 3; form++) {
		static const char *const names[3] = { "valley", "ridge", "cliff" };
		PhysV3 at[3];
		float before[3];

		reset();
		for (k = 0; k < FIELD; k++)
			for (i = 0; i < FIELD; i++) {
				const float x = (float)(i - 20);

				field_heights[k * FIELD + i] = form == 0 ? 0.6f * pf_abs(x) : form == 1 ? -0.3f * pf_abs(x) : x <= 0 ? 0.0f : -5.0f;
			}
		add_ground(1.0f);
		/* on the ridge only what does not roll; at the cliff their middle over firm ground */
		add_sphere(pv3(form == 0 ? 1.3f : -0.7f, 2.0f, 6.2f), 0.4f, 1.0f);
		add_box(pv3(form == 0 ? 0.8f : form == 1 ? 0.04f : -0.2f, form == 0 ? 1.5f : 0.45f, 0.3f), pv3(0.5f, 0.4f, 0.5f), 5.0f);
		turn(add_capsule(pv3(form == 0 ? 0.5f : form == 1 ? 0.02f : -0.25f, form == 0 ? 1.5f : 0.3f, -6.3f), 0.25f, 0.6f, 3.0f), pv3(0, 0, 1),
			 1.57079633f);
		if (form == 1)
			bodies[1].flags = 0;	/* the ball rolls off */
		run(6.0f);
		for (i = 0; i < 3; i++) {
			at[i] = pv_load(bodies[i + 1].position);
			before[i] = speed(&bodies[i + 1]);
		}
		run(4.0f);
		for (i = 0; i < 3; i++) {
			const PhysV3 d = pv_sub(pv_load(bodies[i + 1].position), at[i]);

			if (!(bodies[i + 1].flags & PHYS_BODY_ACTIVE))
				continue;
			INFO("%s %d: at %.3f %.3f %.3f, speed %.4f and %.4f, moved %.4f", names[form], i, at[i].x, at[i].y, at[i].z, before[i],
				 speed(&bodies[i + 1]), sqrtf(pv_dot(d, d)));
			CHECK(speed(&bodies[i + 1]) < 0.05f && pv_dot(d, d) < 0.02f * 0.02f, "%s: body %d does not rest: %f m/s, %f m", names[form], i,
				  speed(&bodies[i + 1]), sqrtf(pv_dot(d, d)));
			CHECK(at[i].y > -1.0f && at[i].y < 2.0f, "%s: body %d is at %f", names[form], i, at[i].y);
		}
	}
	return failed;
}

/* 300 of all kinds rain on rough hills: none falls through, and in the end nearly all sleep */
static int test_ground_rain(void)
{
	int failed = 0, k, asleep = 0, slow = 0, off = 0;
	const float edge = 0.5f * (float)(FIELD - 1) - 0.5f;
	float worst = -1e30f, last = -1e30f;
	uint32_t i;

	reset();
	srand(33);
	step.still_speed = 0.1f;
	rough_field(1.5f, 0.25f);
	add_ground(1.0f);
	for (i = 0; i < 300; i++) {
		PhysBody *b = add_any((int)(i % 3), pv3(12.0f * rnd2(), 5.0f + 15.0f * rnd(), 12.0f * rnd2()), 0.2f + 0.3f * rnd(), 1.0f + rnd());

		turn_random(b);
		b->velocity[1] = -20.0f * rnd();
		b->angular_damping = 0.5f;
	}
	for (k = 0; k < 1500; k++) {
		run(1.0f / 60.0f);
		for (i = 1; i < body_count; i++) {
			const float in = field_height(&bodies[0], bodies[i].position[0], bodies[i].position[2]) - bodies[i].position[1];

			if (pf_abs(bodies[i].position[0]) > edge || pf_abs(bodies[i].position[2]) > edge)
				continue;		/* a ball may roll over the edge */
			worst = pf_max(worst, in);
			if (k > 200)
				last = pf_max(last, in);
		}
	}
	for (i = 1; i < body_count; i++) {
		asleep += (bodies[i].flags & PHYS_BODY_ASLEEP) != 0;
		slow += speed(&bodies[i]) < 0.2f;
		off += pf_abs(bodies[i].position[0]) > edge || pf_abs(bodies[i].position[2]) > edge;
	}
	CHECK(off < 4, "%d over the edge", off);
	INFO("a centre at most %.3f m in the ground, later %.3f; %d of 300 asleep, %d slow", worst, last, asleep, slow);
	CHECK(worst < 0.4f && last < 0.0f, "%f m in the ground, later %f", worst, last);
	CHECK(asleep > 270, "%d asleep, %d slow", asleep, slow);
	return failed;
}

/* bodies much larger than the squares, and beside the field */
static int test_ground_sizes(void)
{
	int failed = 0;
	PhysManifold m;
	PhysBody *g, *b;

	reset();
	tilt_field(pv3(0, 1, 0), 0.5f);
	g = add_ground(0.5f);
	b = add_box(pv3(0.1f, 0.99f, 0.2f), pv3(9, 1, 9), 1.0f);
	collide_ground(g, b, &m);
	CHECK(m.count == 4 && m.normal[1] > 0.9999f && pf_abs(m.points[0].separation + 0.01f) < 1e-3f, "%u points", m.count);
	b = add_sphere(pv3(0, 6.99f, 0), 7.0f, 1.0f);
	collide_ground(g, b, &m);
	CHECK(m.count == 1 && m.normal[1] > 0.9999f && pf_abs(m.points[0].separation + 0.01f) < 1e-3f, "%u points", m.count);
	b = add_sphere(pv3(10.5f, -1, 0), 0.4f, 1.0f);
	collide_ground(g, b, &m);
	CHECK(!m.count, "beside it");
	b = add_box(pv3(10.2f, 0.29f, 0), pv3(0.3f, 0.3f, 0.3f), 1.0f);
	collide_ground(g, b, &m);
	CHECK(m.count >= 2 && m.normal[1] > 0.99f, "partly on it: %u", m.count);
	b = add_sphere(pv3(3, -4, 3), 0.4f, 1.0f);
	collide_ground(g, b, &m);
	CHECK(m.count == 1 && m.normal[1] > 0.9999f && m.points[0].separation < -4.0f, "deep in it");
	return failed;
}

/* lines at the ground, against walking along them in small steps */
static int test_ray_ground(void)
{
	int failed = 0, k, hits = 0;
	PhysV3 n;
	float t;

	reset();
	tilt_field(pv3(0, 1, 0), 1.0f);
	add_ground(1.0f);
	CHECK(cast(pv3(0, 5, 0), pv3(0, -5, 0), &t, &n) == 0 && pf_abs(t - 0.5f) < 1e-6f && n.y > 0.9999f, "straight down: %f", t);
	CHECK(cast(pv3(-19.5f, 5, 3), pv3(19.5f, -5, 3.5f), &t, &n) == 0 && pf_abs(t - 0.5f) < 1e-5f, "slanted: %f", t);
	CHECK(cast(pv3(0, -1, 0), pv3(0, 5, 0), &t, &n) == -1, "from below");
	CHECK(cast(pv3(0, 5, 0), pv3(0, 0.01f, 0), &t, &n) == -1, "ends above it");
	CHECK(cast(pv3(30, 5, 0), pv3(30, -5, 0), &t, &n) == -1, "beside it");
	CHECK(cast(pv3(0, 5, 0), pv3(9, 5, 3), &t, &n) == -1, "over it");
	srand(34);
	for (k = 0; k < 4000; k++) {
		const PhysV3 from = pv3(25.0f * rnd2(), 6.0f * rnd() - 1.0f, 25.0f * rnd2());
		const PhysV3 to = k % 4 ? pv3(25.0f * rnd2(), 8.0f * rnd() - 5.0f, 25.0f * rnd2())
								: k % 8 ? pv3(from.x, from.y - 9.0f * rnd(), from.z) : pv3(roundf(from.x) + 9, 0, roundf(from.z));
		const PhysBody *g;
		float want = 2.0f, over = 0.0f, start = 1.0f;
		int i, hit;
		const int steps = 3000;

		if (k % 100 == 0)
			rough_field(1.2f, 0.4f * rnd());
		reset();
		g = add_ground(1.0f);
		for (i = 0; i <= steps; i++) {
			const float s = (float)i / (float)steps;
			const PhysV3 p = pv_madd(from, pv_sub(to, from), s);
			const float was = over;

			if (pf_abs(p.x) > 20.0f || pf_abs(p.z) > 20.0f)
				continue;
			over = p.y - field_height(g, p.x, p.z);
			if (start > 0.0f && was == 0.0f && over <= 0.0f)
				break;		/* it comes from within */
			start = 0.0f;
			if (over <= 0.0f) {
				want = s;
				break;
			}
		}
		hit = cast(from, to, &t, &n);
		if (want > 1.0f) {
			/* it may touch a crest between two steps */
			CHECK(hit == -1 || pf_abs(from.y + t * (to.y - from.y) - field_height(g, from.x + t * (to.x - from.x), from.z + t * (to.z - from.z))) <
								   2e-3f, "%d: hit at %f", k, t);
			continue;
		}
		hits++;
		CHECK(hit == 0 && t <= want + 1e-4f, "%d: %d at %f, not %f", k, hit, t, want);
		if (hit == 0) {
			const PhysV3 p = pv_madd(from, pv_sub(to, from), t);

			CHECK(pf_abs(p.y - field_height(g, p.x, p.z)) < 2e-3f, "%d: %f over the ground", k, p.y - field_height(g, p.x, p.z));
			CHECK(pv_dot(n, pv_sub(to, from)) < 1e-4f && pf_abs(pv_dot(n, n) - 1.0f) < 1e-4f, "%d: a wrong normal", k);
		}
	}
	INFO("%d of %d hit", hits, k);
	return failed;
}

int main(int argc, char **argv)
{
	static const struct {
		const char *name;
		int (*run)(void);
	} tests[] = {
		{ "fall", test_fall },
		{ "bounce", test_bounce },
		{ "energy", test_energy },
		{ "slide", test_slide },
		{ "slope", test_slope },
		{ "stack of 10", test_stack },
		{ "heavy on light", test_heavy_on_light },
		{ "pyramid of 55", test_pyramid },
		{ "settle on a face", test_settle },
		{ "momentum", test_momentum },
		{ "box and box", test_box_box },
		{ "box and sphere", test_box_sphere },
		{ "pairs in ranges", test_pair_ranges },
		{ "groups of four", test_groups },
		{ "boxes on a loose slab", test_slab },
		{ "fast bodies", test_fast },
		{ "fast bodies' hits", test_fast_hits },
		{ "rolling friction", test_rolling },
		{ "pile of 512", test_pile },
		{ "pile of 512, asleep", test_pile_asleep },
		{ "ball into a sleeping wall", test_hit_asleep },
		{ "capsule and everything", test_capsule_contacts },
		{ "capsules at rest", test_capsule_rest },
		{ "pile with capsules", test_capsule_pile },
		{ "lines, known", test_ray_known },
		{ "lines, random", test_ray_random },
		{ "balls, random", test_ball_random },
		{ "ground as a plane", test_ground_plane },
		{ "rough ground", test_ground_rough },
		{ "ground, sloping", test_ground_slope },
		{ "ground, at rest", test_ground_rest },
		{ "ground, rain on hills", test_ground_rain },
		{ "ground, large bodies", test_ground_sizes },
		{ "lines at the ground", test_ray_ground },
	};
	size_t i;

	verbose = argc > 1 && !strcmp(argv[1], "--verbose");
	for (i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
		const clock_t start = clock();
		const int f = tests[i].run();

		INFO("%.2f s", (double)(clock() - start) / CLOCKS_PER_SEC);
		printf("%-6s %s\n", f ? "FAILED" : "ok", tests[i].name);
		failures += f;
	}
	printf("physics: %d of %d tests failed, %d checks\n", failures, (int)i, checks);
	return failures;
}
