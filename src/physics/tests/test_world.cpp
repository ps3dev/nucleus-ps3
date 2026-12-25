// Tests of PhysicsWorld on the PC, on the PPU's way and on the SPU jobs', with stand-ins (host/) for
// vectormath, the scene, SPU DMA and the job queue. Prints a line per test; exits with the number
// that failed.

#include <nucleus/physics/character.hpp>
#include <nucleus/physics/physics_world.hpp>

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <nucleus/camera.hpp>
#include <nucleus/follow_camera.hpp>
#include <nucleus/height_field.hpp>
#include <nucleus/scene.hpp>

using namespace nucleus;

extern bool testLate;	// host/fake_jobs.cpp: jobs finish at some time, not when asked

namespace {

int failed;

#define CHECK(cond) \
	do { \
		if (!(cond)) { \
			failed = 1; \
			printf("  %s:%d: %s\n", __FILE__, __LINE__, #cond); \
		} \
	} while (0)

constexpr f32 kDt = 1.0f / 60.0f;

SpuJobs jobs, oneSpu;
bool useJobs;	// the tests run once without and once with

bool near(f32 a, f32 b, f32 by = 1e-4f) { return fabsf(a - b) <= by; }

Result init(PhysicsWorld &w, PhysicsConfig config = PhysicsConfig())
{
	config.jobs = useJobs ? &jobs : nullptr;
	return w.init(config);
}

// A step and its result, whoever makes it.
void step(PhysicsWorld &w)
{
	w.step(kDt);
	w.finish();
}

void run(PhysicsWorld &w, int steps)
{
	for (int i = 0; i < steps; ++i)
		step(w);
}

void testInit()
{
	PhysicsWorld w;
	PhysicsConfig c;
	CHECK(w.add(PhysicsBody()) == kNoBody);	// not initialized
	step(w);
	c.maxBodies = 0;
	CHECK(init(w, c) == Result::ErrInvalidArgument);
	c.maxBodies = PhysicsWorld::kMaxBodies + 1;
	CHECK(init(w, c) == Result::ErrInvalidArgument);
	c.maxBodies = 3;
	CHECK(ok(init(w, c)) && w.valid());
	CHECK(init(w, c) == Result::ErrAlreadyInitialized);
	CHECK(w.add(PhysicsBody::box(Vector3(0.0f), 1.0f)) == kNoBody);
	CHECK(w.add(PhysicsBody::sphere(1.0f, -1.0f)) == kNoBody);
	CHECK(w.add(PhysicsBody::capsule(0.0f, 1.0f, 1.0f)) == kNoBody && w.add(PhysicsBody::capsule(1.0f, -1.0f, 1.0f)) == kNoBody);
	for (int i = 0; i < 3; ++i)
		CHECK(w.add(PhysicsBody::sphere(1.0f, 1.0f)) != kNoBody);
	CHECK(w.add(PhysicsBody::sphere(1.0f, 1.0f)) == kNoBody);	// full
	w.release();
	CHECK(!w.valid() && ok(init(w)));
}

// An id is dead once its body is, also when another takes the place.
void testIds()
{
	PhysicsWorld w;
	CHECK(ok(init(w)));
	const BodyId a = w.add(PhysicsBody::sphere(1.0f, 1.0f)), b = w.add(PhysicsBody::sphere(1.0f, 1.0f));
	int tag = 0;
	CHECK(a != b && w.contains(a) && w.contains(b) && !w.contains(kNoBody) && w.stats().bodies == 2);
	w.remove(a);
	w.remove(a);
	CHECK(!w.contains(a) && w.contains(b) && w.stats().bodies == 1);
	PhysicsBody body = PhysicsBody::sphere(0.5f, 1.0f);
	body.user = &tag;
	body.position = Point3(7, 8, 9);
	const BodyId c = w.add(body);
	CHECK(c != a && w.contains(c) && !w.contains(a) && w.user(c) == &tag && w.user(a) == nullptr);
	CHECK(w.position(c).getX() == 7.0f && w.position(a).getX() == 0.0f);
	w.applyImpulse(a, Vector3(100.0f));	// nobody: must not reach c
	step(w);
	CHECK(w.velocity(c).getX() == 0.0f);
}

// Changes wait for the step, and are made in their order.
void testCommands()
{
	PhysicsWorld w;
	PhysicsConfig config;
	config.gravity = Vector3(0.0f);
	CHECK(ok(init(w, config)));
	PhysicsBody body = PhysicsBody::box(Vector3(0.5f), 2.0f);
	body.angularDamping = 0.0f;
	const BodyId a = w.add(body);
	step(w);
	w.setVelocity(a, Vector3(1, 0, 0));
	CHECK(w.velocity(a).getX() == 0.0f);
	w.applyImpulse(a, Vector3(4, 0, 0));	// + 2 m/s
	step(w);
	CHECK(near(w.velocity(a).getX(), 3.0f) && near(w.position(a).getX(), 3.0f * kDt));
	w.setVelocity(a, Vector3(5, 0, 0));
	w.setVelocity(a, Vector3(0.0f));
	w.setTransform(a, Point3(0, 10, 0), Quat::identity());
	CHECK(w.position(a).getY() == 10.0f);
	step(w);
	CHECK(near(w.position(a).getY(), 10.0f) && near(w.velocity(a).getX(), 0.0f));
	// At a corner's height it turns, about the axis the cross product says.
	const Point3 p = w.position(a);
	w.applyImpulse(a, Vector3(1, 0, 0), Point3(p.getX(), p.getY() + 0.5f, p.getZ()));
	step(w);
	CHECK(near(w.velocity(a).getX(), 0.5f));
	CHECK(w.angularVelocity(a).getZ() < -0.5f && near(w.angularVelocity(a).getX(), 0.0f));
	w.setAngularVelocity(a, Vector3(0, 2, 0));
	step(w);
	CHECK(near(w.angularVelocity(a).getY(), 2.0f) && near(w.angularVelocity(a).getZ(), 0.0f));
}

// A crate falls on the floor: one hit, its node follows, and it stays.
void testScene()
{
	PhysicsWorld w;
	SceneNode node;
	CHECK(ok(init(w)));
	const BodyId floor = w.add(PhysicsBody::plane(Vector3(0, 2, 0), Point3(5, 1, 3)));
	PhysicsBody crate = PhysicsBody::box(Vector3(0.5f), 10.0f);
	crate.position = Point3(0, 6.5f, 0);
	crate.node = &node;
	const BodyId id = w.add(crate);
	w.updateNodes(0.5f);
	CHECK(near(node.position().getY(), 6.5f));
	int hits = 0;
	f32 speed = 0.0f;
	for (int i = 0; i < 180; ++i) {
		step(w);
		for (u32 h = 0; h < w.hitCount(); ++h) {
			++hits;
			speed = w.hits()[h].speed;
			CHECK(w.hits()[h].a == floor && w.hits()[h].b == id);
			CHECK(near(w.hits()[h].normal.getY(), 1.0f) && near(w.hits()[h].position.getY(), 1.0f, 0.2f));
		}
	}
	CHECK(hits == 1 && near(speed, sqrtf(2.0f * 9.81f * 5.0f), 0.3f));
	CHECK(near(w.position(id).getY(), 1.5f, 0.01f) && w.stats().contacts == 1 && w.stats().pairs == 1);
	w.updateNodes(1.0f);
	CHECK(near(node.position().getY(), static_cast<f32>(w.position(id).getY())));

	// Between two steps the node is between their places.
	w.setVelocity(id, Vector3(0, 6, 0));
	const f32 y0 = w.position(id).getY();
	step(w);
	const f32 y1 = w.position(id).getY();
	w.updateNodes(0.25f);
	CHECK(y1 > y0 + 0.05f && near(node.position().getY(), y0 + 0.25f * (y1 - y0), 1e-3f));
	// Set down elsewhere it does not glide there.
	w.setTransform(id, Point3(50, 20, 0), Quat::identity());
	w.updateNodes(0.25f);
	CHECK(near(node.position().getX(), 50.0f) && near(node.position().getY(), 20.0f));
	// Removed, the node is left alone.
	w.remove(id);
	step(w);
	node.setPosition(Vector3(1, 2, 3));
	w.updateNodes(0.5f);
	CHECK(node.position().getX() == 1.0f && w.stats().contacts == 0);
}

// A body in the place of another does not take over its contacts' push.
void testReuse()
{
	PhysicsWorld w;
	CHECK(ok(init(w)));
	w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
	PhysicsBody heavy = PhysicsBody::box(Vector3(0.5f), 1000.0f);
	heavy.position = Point3(0, 0.5f, 0);
	const BodyId a = w.add(heavy);
	run(w, 60);
	w.remove(a);
	PhysicsBody light = PhysicsBody::box(Vector3(0.5f), 0.1f);
	light.position = Point3(0, 0.5f, 0);
	const BodyId b = w.add(light);
	CHECK((a & 0xffff) == (b & 0xffff));
	run(w, 5);
	CHECK(near(w.position(b).getY(), 0.5f, 0.01f) && fabsf(w.velocity(b).getY()) < 0.05f);
}

// A fixed body with a velocity carries what stands on it.
void testMovingPlatform()
{
	PhysicsWorld w;
	CHECK(ok(init(w)));
	PhysicsBody lift = PhysicsBody::box(Vector3(2.0f, 0.25f, 2.0f), 0.0f);
	lift.velocity = Vector3(1, 0.5f, 0);
	const BodyId l = w.add(lift);
	PhysicsBody crate = PhysicsBody::box(Vector3(0.5f), 1.0f);
	crate.position = Point3(0, 0.75f, 0);
	const BodyId c = w.add(crate);
	run(w, 240);
	CHECK(near(w.position(l).getX(), 4.0f, 0.01f) && near(w.position(l).getY(), 2.0f, 0.01f));
	CHECK(near(w.position(c).getX(), 4.0f, 0.2f) && near(w.position(c).getY(), 2.75f, 0.03f));
}

// With no room for more changes, bodies can still be removed.
void testManyChanges()
{
	PhysicsWorld w;
	PhysicsConfig config;
	config.maxBodies = 4;
	config.gravity = Vector3(0.0f);
	CHECK(ok(init(w, config)));
	BodyId ids[4];
	for (int i = 0; i < 4; ++i) {
		PhysicsBody b = PhysicsBody::sphere(0.5f, 1.0f);
		b.position = Point3(3.0f * static_cast<f32>(i), 0, 0);
		ids[i] = w.add(b);
	}
	for (int i = 0; i < 14; ++i)
		w.applyImpulse(ids[0], Vector3(1, 0, 0));	// 12 fit
	for (int i = 1; i < 4; ++i)
		w.remove(ids[i]);
	CHECK(w.contains(ids[0]) && !w.contains(ids[1]) && !w.contains(ids[3]) && w.stats().bodies == 1);
	step(w);
	CHECK(near(w.velocity(ids[0]).getX(), 12.0f));
	CHECK(w.add(PhysicsBody::sphere(0.5f, 1.0f)) != kNoBody);
}

// Bodies come and go at random; nothing falls through, no id is taken twice.
void testChurn()
{
	PhysicsWorld w;
	PhysicsConfig config;
	config.maxBodies = 65;
	CHECK(ok(init(w, config)));
	w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
	BodyId ids[64] = {};
	u32 seed = 1;
	for (int i = 0; i < 2000; ++i) {
		seed = seed * 1664525u + 1013904223u;
		const u32 k = (seed >> 8) % 64;
		if (ids[k]) {
			CHECK(w.contains(ids[k]) && w.position(ids[k]).getY() > 0.2f);
			w.remove(ids[k]);
			ids[k] = kNoBody;
		} else {
			PhysicsBody b = (seed >> 16) & 1 ? PhysicsBody::sphere(0.4f, 1.0f) : PhysicsBody::box(Vector3(0.4f), 1.0f);
			b.position = Point3(static_cast<f32>(k % 8), 3.0f, static_cast<f32>(k / 8));
			ids[k] = w.add(b);
			CHECK(ids[k] != kNoBody);
			for (u32 j = 0; j < 64; ++j)
				CHECK(j == k || ids[j] != ids[k]);
		}
		if (i % 3 == 0)
			step(w);
	}
	CHECK(w.stats().dropped == 0);
}

f32 random(u32 &seed)
{
	seed = seed * 1664525u + 1013904223u;
	return static_cast<f32>(seed >> 8) / 16777216.0f;
}

// What the PPU's world had after a step.
struct Seen {
	BodyId ids[PhysicsWorld::kMaxBodies];
	Point3 position[PhysicsWorld::kMaxBodies];
	Quat rotation[PhysicsWorld::kMaxBodies];
	Vector3 velocity[PhysicsWorld::kMaxBodies], angular[PhysicsWorld::kMaxBodies];
	bool asleep[PhysicsWorld::kMaxBodies];
	PhysicsHit hits[PhysicsWorld::kMaxHits];
	u32 hitCount;
	PhysicsStats stats;
};

template <class T> bool same(const T &a, const T &b) { return !memcmp(&a, &b, sizeof(T)); }

// The jobs' steps are the PPU's to the last bit, whichever one the world shows: a pit filled with
// bodies that come, go, are pushed and put elsewhere while steps are queued. maxPairs too small for
// a while: the same pairs go. hills: not a flat floor, but a landscape of so many points a side.
void compare(SpuJobs &queue, u32 maxBodies, u32 maxPairs, u32 fill, int steps, u32 hills = 0)
{
	HeightField field;		// before the worlds: outlives the steps queued
	PhysicsWorld ppu, spu;
	PhysicsWorld *const worlds[2] = {&ppu, &spu};
	PhysicsConfig config;
	config.maxBodies = maxBodies;
	config.maxPairs = maxPairs;
	CHECK(ok(ppu.init(config)));
	config.jobs = &queue;
	CHECK(ok(spu.init(config)));
	static BodyId ids[PhysicsWorld::kMaxBodies];
	static int placed[PhysicsWorld::kMaxBodies];	// the step it was put somewhere before
	static Point3 place[PhysicsWorld::kMaxBodies];
	static Seen seen[4];							// step i: i % 4
	memset(ids, 0, sizeof(ids));
	auto add = [&](const PhysicsBody &b) {
		const BodyId id = ppu.add(b);
		CHECK(spu.add(b) == id && id != kNoBody);
		return id;
	};
	if (hills) {
		static f32 heights[65 * 65];
		const f32 spacing = 16.0f / static_cast<f32>(hills - 1);
		for (u32 k = 0; k < hills * hills; ++k)
			heights[k] = 0.4f * sinf(1.1f * spacing * static_cast<f32>(k % hills)) + 0.4f * cosf(1.3f * spacing * static_cast<f32>(k / hills));
		CHECK(ok(field.create(heights, hills, hills, spacing)));
		add(PhysicsBody::ground(field));
		PhysicsBody slab = PhysicsBody::box(Vector3(2.5f, 0.2f, 2.2f), 20.0f);	// spans more squares than are looked at
		slab.position = Point3(0.0f, 2.0f, 0.0f);
		add(slab);
	} else {
		add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
	}
	add(PhysicsBody::plane(Vector3(1, 0, 0), Point3(-7, 0, 0)));
	add(PhysicsBody::plane(Vector3(-1, 0, 0), Point3(7, 0, 0)));
	add(PhysicsBody::plane(Vector3(0, 0, 1), Point3(0, 0, -7)));
	add(PhysicsBody::plane(Vector3(0, 0, -1), Point3(0, 0, 7)));
	u32 seed = 7, hits = 0, contacts = 0, dropped = 0, pairs = 0, asleep = 0, woken = 0, before = 0;
	u32 came[4] = {};		// steps that brought so many results
	int shown = -1;			// the step the world shows
	for (int i = 0; i < steps; ++i) {
		for (u32 k = 0; k < fill; ++k) {
			// Nothing changes for a long while in the last two thirds: they fall asleep. Then some wake.
			const bool calm = i > steps / 3 && i != steps - steps / 12;
			const u32 change = i == 0 ? 0 : static_cast<u32>(random(seed) * 400.0f);
			const BodyId id = ids[k];
			const Point3 to(12.0f * random(seed) - 6.0f, 1.0f + 10.0f * random(seed), 12.0f * random(seed) - 6.0f);
			if (calm)
				continue;
			if (!id && change < 40) {
				const Vector3 size(0.2f + 0.3f * random(seed), 0.2f + 0.3f * random(seed), 0.2f + 0.3f * random(seed));
				const f32 kind = random(seed);
				PhysicsBody b = kind < 0.2f ? PhysicsBody::sphere(size.getX(), 1.0f)
							  : kind < 0.5f ? PhysicsBody::capsule(0.7f * size.getX(), size.getY(), 1.0f) : PhysicsBody::box(size, 1.0f);
				b.upright = kind > 0.45f && kind < 0.5f;
				b.position = place[k] = to;
				b.rotation = Quat(random(seed), random(seed), random(seed), 1.0f);
				b.restitution = 0.3f * random(seed);
				b.rollingFriction = k % 3 ? 0.0f : 0.2f * b.restitution;
				ids[k] = add(b);
				placed[k] = i;
				if (random(seed) < 0.5f)	// a change to a body no step has seen
					for (PhysicsWorld *w : worlds)
						w->applyImpulse(ids[k], Vector3(1.0f, 2.0f, -1.0f), Point3(to.getX() + 0.1f, to.getY() + 0.2f, to.getZ()));
			} else if (id && change == 0) {
				ppu.remove(id);
				spu.remove(id);
				ids[k] = kNoBody;
			} else if (id && change == 1) {
				const Vector3 push(6.0f * random(seed) - 3.0f, 5.0f * random(seed), 6.0f * random(seed) - 3.0f);
				for (PhysicsWorld *w : worlds)
					w->applyImpulse(id, push);
			} else if (id && change == 3) {	// much more than its size in a step
				const Vector3 fast(200.0f * random(seed) - 100.0f, -20.0f * random(seed), 200.0f * random(seed) - 100.0f);
				for (PhysicsWorld *w : worlds)
					w->setVelocity(id, fast);
			} else if (id && change == 2 && random(seed) < 0.3f) {
				for (PhysicsWorld *w : worlds)
					w->setTransform(id, to, Quat::identity());
				place[k] = to;
				placed[k] = i;
			}
		}
		ppu.step(kDt);
		Seen &now = seen[i % 4];
		for (u32 k = 0; k < fill; ++k) {
			now.ids[k] = ids[k];
			now.position[k] = ppu.position(ids[k]);
			now.rotation[k] = ppu.rotation(ids[k]);
			now.velocity[k] = ppu.velocity(ids[k]);
			now.angular[k] = ppu.angularVelocity(ids[k]);
			now.asleep[k] = ppu.asleep(ids[k]);
		}
		now.hitCount = ppu.hitCount();
		for (u32 h = 0; h < now.hitCount; ++h)
			now.hits[h] = ppu.hits()[h];
		now.stats = ppu.stats();

		spu.step(kDt);
		if (i % 37 == 36)
			spu.finish();
		const int first = shown + 1;
		shown = i - static_cast<int>(spu.stats().behind);
		CHECK(shown >= first - 1 && shown >= i - 2 && shown - first < 3);
		CHECK(testLate || i % 37 == 36 || shown == i - 1);
		if (failed)
			return;
		++came[shown - first + 1];
		u32 at = 0;
		for (int j = first; j <= shown; ++j)
			for (u32 h = 0; h < seen[j % 4].hitCount; ++h) {
				const PhysicsHit &c = seen[j % 4].hits[h];
				if (!ppu.contains(c.a) || !ppu.contains(c.b))
					continue;	// removed since
				CHECK(at < spu.hitCount());
				if (at < spu.hitCount()) {
					const PhysicsHit &d = spu.hits()[at++];
					CHECK(c.a == d.a && c.b == d.b && c.speed == d.speed && same(c.position, d.position) && same(c.normal, d.normal));
				}
			}
		CHECK(at == spu.hitCount());
		hits += at;
		if (shown >= 0) {
			const Seen &s = seen[shown % 4];
			for (u32 k = 0; k < fill; ++k) {
				if (!ids[k])
					continue;
				if (placed[k] > shown)
					CHECK(same(spu.position(ids[k]), place[k]));
				else
					CHECK(s.ids[k] == ids[k] && same(spu.position(ids[k]), s.position[k]) && same(spu.rotation(ids[k]), s.rotation[k]) &&
						  same(spu.velocity(ids[k]), s.velocity[k]) && same(spu.angularVelocity(ids[k]), s.angular[k]) &&
						  spu.asleep(ids[k]) == s.asleep[k]);
			}
			const PhysicsStats &x = s.stats, &y = spu.stats();
			CHECK(x.pairs == y.pairs && x.contacts == y.contacts && x.dropped == y.dropped && x.asleep == y.asleep && ppu.stats().bodies == y.bodies);
			contacts = y.contacts > contacts ? y.contacts : contacts;
			pairs = y.pairs > pairs ? y.pairs : pairs;
			dropped += y.dropped;
			asleep = y.asleep > asleep ? y.asleep : asleep;
			woken += y.asleep < before ? before - y.asleep : 0;
			before = y.asleep;
		}
		if (failed) {
			printf("  first difference in step %d, seen after step %d\n", shown, i);
			return;
		}
	}
	printf("  %u bodies: at most %u pairs and %u contacts, %u hits, %u pairs dropped, %u asleep, %u times woken; steps with 0 results %u, 1: %u, 2: %u, 3: %u\n",
		   fill, pairs, contacts, hits, dropped, asleep, woken, came[0], came[1], came[2], came[3]);
	CHECK(contacts > fill / 2 && hits > 0 && (dropped > 0) == (maxPairs < 4096));
	CHECK(!testLate || (came[0] > 1 && came[1] && came[2] + came[3]));
	CHECK(steps < 600 || (asleep > fill / 2 && woken > 0));
}

void testSame()
{
	compare(jobs, 40, 4096, 30, 600);
	compare(jobs, 640, 6144, 600, 1200);
	compare(oneSpu, 640, 6144, 599, 300);
	compare(jobs, 1024, 16384, 1000, 100);
	compare(jobs, 640, 1002, 600, 100);
	compare(jobs, 640, 6144, 200, 600, 17);
	compare(oneSpu, 640, 6144, 200, 150, 34);
	compare(jobs, 640, 6144, 300, 150, 63);
	compare(jobs, 640, 6144, 100, 150, 64);
}

void testSameLate()
{
	testLate = true;
	testSame();
	testLate = false;
}

// Three crates on each other and one beside them fall asleep; each way to wake them.
void testSleep()
{
	for (int how = 0; how < 10; ++how) {
		PhysicsWorld w;
		PhysicsConfig config;
		config.sleepSpeed = how == 9 ? 0.0f : 0.1f;
		CHECK(ok(init(w, config)));
		const BodyId floor = w.add(PhysicsBody::box(Vector3(5.0f, 0.5f, 5.0f), 0.0f));
		BodyId ids[4];
		for (int i = 0; i < 4; ++i) {
			PhysicsBody b = PhysicsBody::box(Vector3(0.5f), 1.0f);
			b.position = i == 3 ? Point3(3, 1, 0) : Point3(0, 1.0f + static_cast<f32>(i), 0);
			ids[i] = w.add(b);
		}
		run(w, 120);
		if (how == 9) {
			CHECK(w.stats().asleep == 0 && !w.asleep(ids[0]));
			continue;
		}
		CHECK(w.stats().asleep == 4 && w.stats().contacts == 4 && w.asleep(ids[2]) && !w.asleep(floor));
		const Point3 before = w.position(ids[2]), beside = w.position(ids[3]);
		run(w, 60);
		CHECK(same(before, w.position(ids[2])) && w.stats().asleep == 4 && w.hitCount() == 0);
		bool all = false;		// the one beside wakes too
		switch (how) {
		case 0:					// the lowest goes: the others fall
			w.remove(ids[0]);
			run(w, 60);
			CHECK(near(w.position(ids[2]).getY(), 2.0f, 0.02f));
			break;
		case 1:					// put away, the same
			w.setTransform(ids[0], Point3(-3, 1, 0), Quat::identity());
			run(w, 60);
			CHECK(near(w.position(ids[2]).getY(), 2.0f, 0.02f));
			break;
		case 2:					// the floor goes
			w.remove(floor);
			run(w, 60);
			CHECK(w.position(ids[2]).getY() < 0.0f);
			all = true;
			break;
		case 3:					// it becomes a lift
			w.setVelocity(floor, Vector3(0, 0.5f, 0));
			run(w, 60);
			CHECK(near(w.position(ids[2]).getY(), before.getY() + 0.5f, 0.03f) && w.stats().asleep == 0);
			all = true;
			break;
		case 4:					// gravity
			w.setGravity(Vector3(0, 9.81f, 0));
			run(w, 60);
			CHECK(w.position(ids[2]).getY() > 5.0f);
			all = true;
			break;
		case 5:					// a push
			w.applyImpulse(ids[2], Vector3(0, 5, 0));
			run(w, 10);
			CHECK(w.position(ids[2]).getY() > before.getY() + 0.3f);
			break;
		case 6: {				// something falls on it: one hit, and nothing of the others
			PhysicsBody b = PhysicsBody::sphere(0.3f, 1.0f);
			b.position = Point3(0, 6, 0);
			const BodyId ball = w.add(b);
			u32 hits = 0;
			for (int i = 0; i < 48; ++i) {
				step(w);
				for (u32 h = 0; h < w.hitCount(); ++h, ++hits)
					CHECK(w.hits()[h].a == ids[2] && w.hits()[h].b == ball);
			}
			CHECK(hits == 1 && !w.asleep(ids[0]) && !w.asleep(ids[2]));
			break;
		}
		case 8: {				// the last body there is goes, from under another
			w.setTransform(ids[2], Point3(3, 2, 0), Quat::identity());	// onto the one beside, the last
			run(w, 120);
			CHECK(w.stats().asleep == 4);
			w.remove(ids[3]);
			run(w, 60);
			CHECK(near(w.position(ids[2]).getY(), 1.0f, 0.02f));
			break;
		}
		default:				// another fixed body is put into it
			w.setTransform(floor, Point3(0, 0.3f, 0), Quat::identity());
			run(w, 60);
			CHECK(near(w.position(ids[2]).getY(), before.getY() + 0.3f, 0.05f));
			all = true;
			break;
		}
		CHECK(w.asleep(ids[3]) == !all || how >= 7);
		CHECK(all || how == 8 || same(beside, w.position(ids[3])));
		if (failed) {
			printf("  waking them the way %d\n", how);
			return;
		}
		if (how != 2 && how != 3 && how != 4) {	// and they sleep again
			run(w, 240);
			CHECK(w.stats().asleep == w.stats().bodies - 1);
		}
	}
}

// Results that come late: what is shown stands still or catches up, but never goes back.
void testLateNodes()
{
	PhysicsWorld w;
	PhysicsConfig config;
	config.gravity = Vector3(0.0f);
	CHECK(ok(init(w, config)));
	SceneNode node;
	PhysicsBody b = PhysicsBody::sphere(0.5f, 1.0f);
	b.velocity = Vector3(6, 0, 0);
	b.node = &node;
	w.add(b);
	testLate = true;
	f32 x = 0.0f;
	u32 late = 0;
	for (int i = 1; i <= 300; ++i) {
		w.step(kDt);
		late += w.stats().behind > 1 ? 1 : 0;
		for (int k = 0; k <= 4; ++k) {
			w.updateNodes(0.25f * static_cast<f32>(k));
			const f32 at = node.position().getX();
			CHECK(at >= x - 1e-4f && at <= x + 0.2f + 1e-3f);
			x = at;
		}
		CHECK(near(x, 0.1f * static_cast<f32>(i - static_cast<int>(w.stats().behind)), 1e-2f));
	}
	testLate = false;
	CHECK(late > 10 || !useJobs);
}

// A character: it stands whatever hits it, turns when the game says so, and finds the ground below.
void testUpright()
{
	PhysicsWorld w;
	CHECK(ok(init(w)));
	w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
	PhysicsBody b = PhysicsBody::capsule(0.3f, 0.6f, 70.0f);
	b.position = Point3(0, 1.5f, 0);
	b.upright = true;
	const BodyId man = w.add(b);
	run(w, 60);
	CHECK(near(w.position(man).getY(), 0.9f, 0.01f));
	b = PhysicsBody::sphere(0.2f, 5.0f);
	b.position = Point3(-3, 1.4f, 0.1f);
	b.velocity = Vector3(12, 0, 0);
	w.add(b);
	run(w, 60);
	CHECK(w.position(man).getX() > 0.02f && near(w.rotation(man).getY(), 0.0f) && near(w.rotation(man).getW(), 1.0f));
	PhysicsRayHit hit;
	const Point3 p = w.position(man);
	CHECK(w.rayCast(p, Point3(p.getX(), p.getY() - 1.0f, p.getZ()), hit, man) && near(hit.position.getY(), 0.0f) && near(hit.fraction, 0.9f, 0.01f));
	CHECK(w.rayCast(Point3(p.getX(), 5, p.getZ()), p, hit) && hit.body == man && near(hit.position.getY(), p.getY() + 0.9f, 1e-3f));
	w.setAngularVelocity(man, Vector3(0, 3, 0));
	run(w, 30);
	CHECK(w.rotation(man).getY() > 0.5f && near(w.rotation(man).getX(), 0.0f));
}

// Lines see bodies where position() says they are: added, moved, removed, and stepped.
void testRays()
{
	PhysicsWorld w;
	PhysicsRayHit hit;
	const Point3 left(-5, 0, 0), right(5, 0, 0);
	CHECK(!w.rayCast(left, right, hit));	// not initialized
	PhysicsConfig config;
	config.gravity = Vector3(0.0f);
	CHECK(ok(init(w, config)) && !w.rayCast(left, right, hit) && hit.body == kNoBody);
	PhysicsBody b = PhysicsBody::sphere(0.5f, 1.0f);
	b.position = Point3(-2, 0, 0);
	const BodyId a = w.add(b);
	b = PhysicsBody::box(Vector3(0.5f), 1.0f);
	b.position = Point3(2, 0, 0);
	const BodyId c = w.add(b);
	CHECK(w.rayCast(left, right, hit) && hit.body == a && near(hit.position.getX(), -2.5f) && near(hit.fraction, 0.25f));
	CHECK(near(hit.normal.getX(), -1.0f));
	CHECK(w.rayCast(right, left, hit) && hit.body == c && near(hit.position.getX(), 2.5f) && near(hit.normal.getX(), 1.0f));
	CHECK(w.rayCast(left, right, hit, a) && hit.body == c && near(hit.position.getX(), 1.5f));
	CHECK(!w.rayCast(left, Point3(0.0f), hit, a));
	step(w);
	w.setTransform(a, Point3(-2, 3, 0), Quat::identity());
	CHECK(w.rayCast(left, right, hit) && hit.body == c);
	w.setTransform(a, Point3(-2, 0, 0), Quat::identity());
	CHECK(w.rayCast(left, right, hit) && hit.body == a);
	w.setVelocity(a, Vector3(0, 0, 60));
	run(w, 2);
	CHECK(w.rayCast(left, right, hit) && hit.body == c);
	CHECK(w.rayCast(Point3(-2, 5, 2), Point3(-2, -5, 2), hit) && hit.body == a);
	w.remove(c);
	CHECK(!w.rayCast(left, right, hit) && w.rayCast(Point3(-2, 5, 2), Point3(-2, -5, 2), hit, c) && hit.body == a);
	b.position = Point3(0.0f);
	const BodyId d = w.add(b);
	CHECK(d != c && w.rayCast(left, right, hit) && hit.body == d);
	w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0, -4, 0)));
	CHECK(w.rayCast(Point3(9, 0, 9), Point3(9, -8, 9), hit) && near(hit.position.getY(), -4.0f) && near(hit.fraction, 0.5f));

	// A pile while it falls: straight down on a body from right above, that body or one over it.
	PhysicsWorld pile;
	CHECK(ok(init(pile)));
	pile.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
	BodyId ids[200];
	u32 seed = 5;
	for (BodyId &id : ids) {
		b = random(seed) < 0.5f ? PhysicsBody::sphere(0.3f, 1.0f) : PhysicsBody::box(Vector3(0.3f), 1.0f);
		b.position = Point3(4.0f * random(seed), 1.0f + 8.0f * random(seed), 4.0f * random(seed));
		id = pile.add(b);
	}
	for (int i = 0; i < 60; ++i) {
		step(pile);
		for (const BodyId id : ids) {
			const Point3 p = pile.position(id);
			CHECK(pile.rayCast(Point3(p.getX(), 50.0f, p.getZ()), p, hit));
			CHECK(hit.position.getY() >= p.getY() + 0.29f && (hit.body == id || pile.position(hit.body).getY() > p.getY() - 0.6f));
		}
	}
}

// A ball between two points: beside a body it still touches it.
void testBalls()
{
	PhysicsWorld w;
	PhysicsRayHit hit;
	const Point3 left(-5, 0, 0), right(5, 0, 0);
	CHECK(!w.ballCast(left, right, 0.5f, hit) && ok(init(w)));
	PhysicsBody b = PhysicsBody::box(Vector3(1.0f), 0.0f);
	b.position = Point3(0, 1.3f, 0);	// its lower side 0.3 over the line
	b.groups = 1;
	const BodyId box = w.add(b);
	CHECK(!w.rayCast(left, right, hit) && !w.ballCast(left, right, 0.29f, hit) && !w.ballCast(left, right, 0.0f, hit));
	CHECK(w.ballCast(left, right, 0.5f, hit) && hit.body == box);
	// against the edge: 0.4 before it, 0.3 below
	CHECK(near(hit.fraction, 0.36f) && near(hit.position.getX(), -1) && near(hit.position.getY(), 0.3f) && near(hit.normal.getX(), -0.8f) &&
		  near(hit.normal.getY(), -0.6f));
	CHECK(!w.ballCast(left, right, 0.5f, hit, box) && !w.ballCast(left, right, 0.5f, hit, kNoBody, 1));
	CHECK(!w.ballCast(Point3(0.0f), right, 0.5f, hit));	// it touches it already
	w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0, -2, 0)));
	CHECK(w.ballCast(Point3(4, 0, 0), Point3(4, -4, 0), 0.5f, hit) && near(hit.fraction, 0.375f) && near(hit.position.getY(), -2));
	HeightField f;
	const f32 heights[4] = {1, 1, 1, 1};
	CHECK(ok(f.create(heights, 2, 2, 4.0f, Point3(10, 0, 0))));
	w.add(PhysicsBody::ground(f));
	CHECK(w.ballCast(Point3(9, 5, 1), Point3(9, 1, 1), 0.5f, hit) && near(hit.fraction, 0.875f) &&
		  near(hit.position.getY(), 1));
}

// How far a point is from a box that stands straight.
f32 toBox(const Point3 &p, const Point3 &centre, const Vector3 &half)
{
	const Vector3 d = p - centre;
	const f32 x = fmaxf(fabsf(d.getX()) - half.getX(), 0), y = fmaxf(fabsf(d.getY()) - half.getY(), 0), z = fmaxf(fabsf(d.getZ()) - half.getZ(), 0);
	return sqrtf(x * x + y * y + z * z);
}

void testFollow()
{
	PhysicsWorld w;
	CHECK(ok(init(w)));
	w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
	FollowCamera f;
	Camera camera;
	Input input;
	f.settings().ignoredGroups = 1;
	// At once at its place, behind and above, looking along -z.
	f.reset(0.0f, 0.5f);
	f.update(&w, Point3(1, 0, 2), kDt, camera);
	CHECK(near(camera.eye.getX(), 1) && near(camera.eye.getY(), 1.5f + 4 * sinf(0.5f)) && near(camera.eye.getZ(), 2 + 4 * cosf(0.5f)));
	CHECK(near(f.distance(), 4) && camera.target.getZ() < camera.eye.getZ() && camera.target.getY() < camera.eye.getY());
	// The stick: right looks right, up looks up; within the limits.
	input.right.x = 1;
	for (int i = 0; i < 36; ++i)	// 0.6 s at 150 degrees
		f.update(input, &w, Point3(1, 0, 2), kDt, camera);
	CHECK(near(f.yaw(), -0.5f * kPi, 1e-3f) && near(camera.eye.getX(), 1 - 4 * cosf(0.5f), 1e-3f));
	Stick stick;
	stick.y = 1;
	Vector3 way = f.onGround(stick);
	CHECK(near(way.getX(), 1, 1e-3f) && near(way.getZ(), 0, 1e-3f) && way.getY() == 0.0f);
	stick.x = 1;
	way = f.onGround(stick);
	CHECK(near(length(way), 1) && way.getZ() > 0.7f);
	input.right.x = 0;
	input.right.y = -1;
	for (int i = 0; i < 100; ++i)
		f.update(input, &w, Point3(1, 0, 2), kDt, camera);
	CHECK(near(f.pitch(), f.settings().highest));
	input.right.y = 1;
	for (int i = 0; i < 100; ++i)
		f.update(input, &w, Point3(1, 0, 2), kDt, camera);
	CHECK(near(f.pitch(), f.settings().lowest) && camera.eye.getY() >= 0.2f);	// not through the floor
	CHECK(near(f.distance(), (1.5f - 0.2f) / sinf(-f.pitch()) - 0.01f, 0.01f));
	// A step up: the picture follows slowly; one frame moves it by little.
	f.reset(0.0f, 0.2f);
	f.update(&w, Point3(0.0f), kDt, camera);
	const f32 before = camera.eye.getY();
	f.update(&w, Point3(0, 0.3f, 0), kDt, camera);
	CHECK(camera.eye.getY() > before + 0.01f && camera.eye.getY() < before + 0.05f);
	for (int i = 0; i < 120; ++i)
		f.update(&w, Point3(0, 0.3f, 0), kDt, camera);
	CHECK(near(camera.eye.getY(), before + 0.3f, 1e-3f));
	// A wall behind: in front of it at once, back slowly; other groups do not count.
	PhysicsBody b = PhysicsBody::box(Vector3(5, 5, 0.5f), 0.0f);
	b.position = Point3(0, 0, 2.5f);
	const BodyId wall = w.add(b);
	f.update(&w, Point3(0, 0.3f, 0), kDt, camera);
	CHECK(near(camera.eye.getZ(), 2.0f - 0.2f, 0.02f));
	w.setGroups(wall, 1, 0);
	f.update(&w, Point3(0, 0.3f, 0), kDt, camera);
	const f32 back = f.distance();
	CHECK(back > 1.8f && back < 2.2f);
	for (int i = 0; i < 180; ++i)
		f.update(&w, Point3(0, 0.3f, 0), kDt, camera);
	CHECK(near(f.distance(), 4, 0.01f));
	f.update(nullptr, Point3(0.0f), kDt, camera);

	// Someone runs around a house and between two walls while the camera turns: never in or near a wall.
	PhysicsWorld town;
	CHECK(ok(init(town)));
	town.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
	const struct {
		Point3 centre;
		Vector3 half;
	} walls[] = {{Point3(0, 2, 0), Vector3(2, 2, 2)}, {Point3(3.5f, 2, 0), Vector3(0.5f, 2, 3)}, {Point3(0, 3, 5), Vector3(6, 0.1f, 1)}};
	for (const auto &x : walls) {
		b = PhysicsBody::box(x.half, 0.0f);
		b.position = x.centre;
		town.add(b);
	}
	f.settings().ignoredGroups = 0;
	f.reset(1.0f);
	f32 nearest = 9, largest = 0;
	Point3 last;
	const f32 round = 2.5f;		// the way around the house at x, z = +- round, 0.5 from it
	for (int i = 0; i < 6000; ++i) {
		const f32 t = fmodf(static_cast<f32>(i) * 4.5f * kDt / (2 * round), 4.0f), u = (t - floorf(t)) * 2 * round - round;
		const Point3 feet = t < 1 ? Point3(u, 0, round) : t < 2 ? Point3(round, 0, -u) : t < 3 ? Point3(-u, 0, -round) : Point3(-round, 0, u);
		f.turn(0.03f * sinf(static_cast<f32>(i) * 0.011f), 0.02f * cosf(static_cast<f32>(i) * 0.017f));
		f.update(&town, feet, kDt, camera);
		for (const auto &x : walls)
			nearest = fminf(nearest, toBox(camera.eye, x.centre, x.half));
		nearest = fminf(nearest, camera.eye.getY());
		if (i && f.distance() > 3.9f)
			largest = fmaxf(largest, length(camera.eye - last));
		last = camera.eye;
	}
	CHECK(nearest > 0.19f && largest < 0.5f);
}

// A landscape: things come down on it where HeightField says it is.
void testGround()
{
	constexpr u32 kPoints = 33;
	static f32 heights[kPoints * kPoints];
	for (u32 i = 0; i < kPoints * kPoints; ++i)
		heights[i] = 0.8f * sinf(0.4f * static_cast<f32>(i % kPoints)) + 0.6f * cosf(0.5f * static_cast<f32>(i / kPoints));
	HeightField field;
	PhysicsWorld w;
	CHECK(ok(init(w)));
	CHECK(w.add(PhysicsBody::ground(field)) == kNoBody);	// has no heights yet
	CHECK(ok(field.create(heights, kPoints, kPoints, 1.0f, Point3(100, 7, -50))));
	const BodyId ground = w.add(PhysicsBody::ground(field));
	CHECK(ground != kNoBody);
	w.setTransform(ground, Point3(0, 90, 0), Quat::identity());	// stays
	w.setVelocity(ground, Vector3(0, 9, 0));
	BodyId ids[30];
	for (int i = 0; i < 30; ++i) {
		PhysicsBody b = i % 3 == 0 ? PhysicsBody::sphere(0.3f, 1.0f)
					  : i % 3 == 1 ? PhysicsBody::box(Vector3(0.3f), 1.0f) : PhysicsBody::capsule(0.3f, 0.4f, 1.0f);
		b.upright = i % 3 == 2;
		b.position = Point3(100.0f + 2.0f * static_cast<f32>(i % 6 - 3), 12.0f, -50.0f + 2.0f * static_cast<f32>(i / 6 - 2));
		ids[i] = w.add(b);
	}
	run(w, 300);
	for (int i = 0; i < 30; ++i) {
		const Point3 p = w.position(ids[i]);
		const f32 over = p.getY() - field.height(p.getX(), p.getZ()), rest = i % 3 == 2 ? 0.7f : 0.3f;
		CHECK(over > rest - 0.02f && over < 1.5f * rest + 0.35f);
		PhysicsRayHit hit;
		CHECK(w.rayCast(Point3(p.getX(), 20, p.getZ()), Point3(p.getX(), 0, p.getZ()), hit, ids[i]));
		if (hit.body == ground)
			CHECK(near(hit.position.getY(), field.height(p.getX(), p.getZ()), 2e-3f) && hit.normal.getY() > 0.5f);
	}
	CHECK(w.velocity(ground).getY() == 0.0f);
	w.remove(ground);
	run(w, 60);
	CHECK(w.position(ids[0]).getY() < 5.0f);	// nothing holds it now
}

// Bodies that ignore a group pass through its bodies, and only through those.
// A small ball at 90 m/s, 1.5 m a step, hits a thin wall once and a sleeping crate behind it not at
// all; where the wall lets it through, the crate.
void testFast()
{
	for (int through = 0; through < 2; ++through) {
		PhysicsWorld w;
		CHECK(ok(init(w)));
		w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
		PhysicsBody b = PhysicsBody::box(Vector3(2.0f, 2.0f, 0.04f), 0.0f);
		b.position = Point3(0, 2, 0);
		b.groups = 1;
		const BodyId wall = w.add(b);
		b = PhysicsBody::box(Vector3(0.4f), 8.0f);
		b.position = Point3(0, 0.4f, -0.6f);
		const BodyId crate = w.add(b);
		run(w, 60);
		CHECK(w.asleep(crate));
		b = PhysicsBody::sphere(0.1f, 1.0f);
		b.position = Point3(0, 0.45f, 5.3f);
		b.velocity = Vector3(0, 0, -90);
		b.ignores = through ? 1 : 0;
		const BodyId ball = w.add(b);
		u32 hits = 0;
		for (int i = 0; i < 12; ++i) {
			step(w);
			for (u32 k = 0; k < w.hitCount(); ++k) {
				const PhysicsHit &h = w.hits()[k];
				if (h.a != ball && h.b != ball)
					continue;
				const BodyId other = h.a == ball ? h.b : h.a;
				CHECK(other == (through ? crate : wall) && near(h.speed, 90.0f, 0.5f));
				++hits;
			}
		}
		CHECK(hits == 1);
		CHECK(w.position(ball).getZ() > (through ? w.position(crate).getZ() + 0.45f : 0.1f));	// on this side of it
		CHECK(through ? w.velocity(crate).getZ() < -1.0f : near(w.position(crate).getZ(), -0.6f, 1e-3f));
	}
}

// The steps are not waited for here: on the SPUs the character sees them late, as in a game.
struct Walk {
	PhysicsWorld w;
	PhysicsCharacter man;
	f32 top = -1e9f, low = 1e9f;	// of the feet
	int air = 0;					// steps off the ground

	explicit Walk(const Point3 &feet = Point3(0.0f), bool floor = true)
	{
		CHECK(ok(init(w)));
		if (floor)
			w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
		CHECK(ok(man.init(w, CharacterConfig(), feet)));
	}
	BodyId box(const Vector3 &half, const Point3 &at, f32 mass = 0.0f, const Quat &turned = Quat::identity())
	{
		PhysicsBody b = PhysicsBody::box(half, mass);
		b.position = at;
		b.rotation = turned;
		return w.add(b);
	}
	void go(const Vector3 &velocity, int steps, bool jump = false)
	{
		top = -1e9f;
		low = 1e9f;
		air = 0;
		for (int i = 0; i < steps; ++i) {
			man.move(velocity, jump && i == 0, kDt);
			w.step(kDt);
			const f32 y = man.feet().getY();
			top = y > top ? y : top;
			low = y < low ? y : low;
			air += man.onGround() ? 0 : 1;
		}
	}
	f32 x() const { return man.feet().getX(); }
	f32 y() const { return man.feet().getY(); }
};

// It stands, walks, stops and jumps as high as it should, on the SPUs too.
void testCharacter()
{
	Walk a;
	a.go(Vector3(0.0f), 120);
	CHECK(near(a.y(), 0.0f, 0.005f) && near(a.x(), 0.0f, 1e-4f) && a.low > -0.02f && a.top < 0.02f && a.air < 3 && a.man.onGround());
	a.go(Vector3(5, 0, 0), 120);
	CHECK(near(a.x(), 10.0f, 0.5f) && near(a.man.velocity().getX(), 5.0f, 0.01f) && a.air == 0 && a.top < 0.005f);
	const f32 before = a.x();
	a.go(Vector3(0.0f), 30);
	CHECK(a.x() - before < 0.6f && near(a.man.velocity().getX(), 0.0f, 0.01f));
	a.go(Vector3(0.0f), 20, true);
	const f32 high = 4.8f * 4.8f / (2.0f * 9.81f);
	f32 top = a.top;
	a.go(Vector3(0.0f), 100);
	top = a.top > top ? a.top : top;
	printf("  jumps %.3f m of %.3f\n", static_cast<double>(top), static_cast<double>(high));
	CHECK(near(top, high, 0.06f) && near(a.y(), 0.0f, 0.005f) && a.man.onGround());
	CHECK(a.low > -0.06f);

	// From 3 m: how fast it lands, once.
	a.man.place(Point3(0, 3, 0));
	int landings = 0;
	for (int i = 0; i < 90; ++i) {
		a.go(Vector3(0.0f), 1);
		if (a.man.landed() > 0.0f) {
			++landings;
			CHECK(near(a.man.landed(), sqrtf(2.0f * 9.81f * 3.0f), 0.5f));
		}
	}
	CHECK(landings == 1);
	a.man.launch(Vector3(0, 6, 0));
	a.go(Vector3(0.0f), 60);
	CHECK(near(a.top, 36.0f / 19.62f, 0.1f));
	// bad sizes
	PhysicsCharacter none;
	CharacterConfig config;
	config.height = 1.0f;
	CHECK(none.init(a.w, config, Point3(0.0f)) == Result::ErrInvalidArgument);
	CHECK(a.man.init(a.w, CharacterConfig(), Point3(0.0f)) == Result::ErrAlreadyInitialized);
	const BodyId body = a.man.body();
	a.man.release();
	CHECK(!a.w.contains(body) && !a.man.onGround());
}

// Steps up and down, walls, slopes, edges and what moves.
void testCharacterGround()
{
	{	// eight steps 0.3 m high and wide, at a run; then down again
		Walk a;
		for (int i = 0; i < 8; ++i)
			a.box(Vector3(5.0f, 0.15f, 2.0f), Point3(7.0f + 0.3f * static_cast<f32>(i), 0.15f + 0.3f * static_cast<f32>(i), 0));
		a.go(Vector3(5, 0, 0), 90);
		CHECK(near(a.y(), 2.4f, 0.02f) && a.x() > 5.0f && a.top < 2.45f && a.low > -0.02f);
		printf("  up the stairs at 5 m/s: at %.2f m after 1.5 s, %d steps in the air\n", static_cast<double>(a.x()), a.air);
		a.go(Vector3(-5, 0, 0), 100);
		CHECK(near(a.y(), 0.0f, 0.02f) && a.x() < 0.5f && a.low > -0.05f && a.air == 0);
	}
	{	// half a metre is no step
		Walk a;
		a.box(Vector3(1, 0.25f, 2), Point3(3, 0.25f, 0));
		a.go(Vector3(5, 0, 0), 120);
		CHECK(a.x() < 1.75f && a.x() > 1.5f && a.y() < 0.05f);
		a.go(Vector3(2, 0, 0), 60, true);	// but it can be jumped on
		CHECK(near(a.y(), 0.5f, 0.05f) && a.x() > 2.0f);
	}
	const f32 angles[] = {0.3f, 0.7f, 1.0f};
	for (const f32 angle : angles) {	// slopes: walked on, or slid down
		Walk a(Point3(0, 0, 0), false);
		a.w.add(PhysicsBody::plane(Vector3(-sinf(angle), cosf(angle), 0), Point3(0.0f)));
		a.go(Vector3(0.0f), 60);
		const f32 slope = tanf(angle);
		if (angle < 0.8f) {
			CHECK(near(a.x(), 0.0f, 0.02f) && near(a.y(), 0.0f, 0.02f) && a.man.onGround());
			a.go(Vector3(5, 0, 0), 60);
			CHECK(near(a.x(), 5.0f, 0.4f) && near(a.y(), a.x() * slope, 0.05f) && a.air == 0);
			a.go(Vector3(-5, 0, 0), 60);
			CHECK(near(a.x(), 0.0f, 0.9f) && near(a.y(), a.x() * slope, 0.08f) && a.air == 0);
			a.go(Vector3(0.0f), 60);
			CHECK(near(a.man.velocity().getX(), 0.0f, 0.01f));
		} else {
			CHECK(a.x() < -1.0f && !a.man.onGround());
			const f32 at = a.x();
			a.go(Vector3(5, 0, 0), 60);
			CHECK(a.x() < at - 2.0f && near(a.y(), a.x() * slope, 0.2f));
		}
	}
	{	// it stays on the edge with its middle over nothing, falls farther out, and can jump a little late
		Walk a(Point3(0, 1, 0));
		a.box(Vector3(1, 0.5f, 2), Point3(0, 0.5f, 0));
		a.go(Vector3(2, 0, 0), 33);
		a.go(Vector3(0.0f), 30);
		CHECK(a.x() > 1.0f && a.x() < 1.2f && near(a.y(), 1.0f, 0.02f) && a.man.onGround());
		a.go(Vector3(5, 0, 0), 60);
		CHECK(near(a.y(), 0.0f, 0.02f));
		a.man.place(Point3(0, 1, 0));
		a.go(Vector3(0.0f), 5);
		int i = 0;
		for (; i < 60 && a.man.onGround(); ++i)
			a.go(Vector3(5, 0, 0), 1);
		a.go(Vector3(5, 0, 0), 2);
		a.go(Vector3(5, 0, 0), 25, true);
		CHECK(i < 60 && a.top > 1.9f);
		a.go(Vector3(5, 0, 0), 8);
		a.go(Vector3(5, 0, 0), 2, true);	// not from the air
		CHECK(a.man.velocity().getY() < 0.0f);
	}
	{	// a platform that moves, up as well, takes it along
		Walk a(Point3(0, 1, 0));
		PhysicsBody b = PhysicsBody::box(Vector3(1.5f, 0.5f, 1.5f), 0.0f);
		b.position = Point3(0, 0.5f, 0);
		b.velocity = Vector3(2, 0.5f, 0);
		const BodyId lift = a.w.add(b);
		a.go(Vector3(0.0f), 120);
		const Point3 p = a.w.position(lift);
		CHECK(near(a.x(), p.getX(), 0.12f) && near(a.y(), p.getY() + 0.5f, 0.03f) && a.air < 3 && a.man.ground() == lift);
	}
}

// Crates it pushes and stands on, balls it does not touch.
void testCharacterThings()
{
	Walk a;
	const BodyId crate = a.box(Vector3(0.4f), Point3(2, 0.4f, 0), 12.0f);
	a.go(Vector3(3, 0, 0), 90);
	CHECK(a.w.position(crate).getX() > 4.0f && a.x() > 3.0f && near(a.w.position(crate).getY(), 0.4f, 0.1f));
	// Upon it: it carries the weight and stays.
	Walk b(Point3(0, 1.2f, 0));
	const BodyId under = b.box(Vector3(0.5f), Point3(0, 0.5f, 0), 20.0f);
	b.go(Vector3(0.0f), 180);
	CHECK(near(b.y(), 1.0f, 0.02f) && b.man.ground() == under && near(b.w.position(under).getX(), 0.0f, 0.02f));
	// On one end of a plank across a block: down it goes.
	Walk c(Point3(1.5f, 0.75f, 0));
	c.box(Vector3(0.2f, 0.3f, 0.5f), Point3(0, 0.3f, 0));
	const BodyId plank = c.box(Vector3(2.0f, 0.05f, 0.4f), Point3(0, 0.65f, 0), 10.0f);
	c.go(Vector3(0.0f), 90);
	CHECK(c.w.rotation(plank).getZ() < -0.1f && c.y() < 0.4f);
	// Groups: through a wall it ignores, and not onto it.
	PhysicsWorld w;
	CHECK(ok(init(w)));
	w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
	PhysicsBody wall = PhysicsBody::box(Vector3(0.5f, 0.2f, 1.0f), 0.0f);
	wall.position = Point3(2, 0.2f, 0);
	wall.groups = 4;
	w.add(wall);
	CharacterConfig config;
	config.ignores = 4;
	PhysicsCharacter ghost;
	CHECK(ok(ghost.init(w, config, Point3(0.0f))));
	for (int i = 0; i < 60; ++i) {
		ghost.move(Vector3(4, 0, 0), false, kDt);
		w.step(kDt);
		CHECK(near(ghost.feet().getY(), 0.0f, 0.02f));
	}
	CHECK(ghost.feet().getX() > 3.0f);
}

void testGroups()
{
	constexpr u8 kPlayer = 1, kBall = 2;
	PhysicsWorld w;
	CHECK(ok(init(w)));
	w.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
	PhysicsBody b = PhysicsBody::box(Vector3(1.0f, 0.5f, 1.0f), 0.0f);
	b.position = Point3(0, 3, 0);
	b.groups = kPlayer;
	const BodyId shelf = w.add(b);
	BodyId balls[4];
	for (u32 i = 0; i < 4; ++i) {	// 0 passes through the shelf, 1 and 2 stay on it, 3 is in its group: that means nothing
		b = PhysicsBody::sphere(0.2f, 1.0f);
		b.position = Point3(i % 2 ? 0.5f : -0.5f, 4, i / 2 ? 0.5f : -0.5f);
		b.groups = i == 3 ? kPlayer : kBall;
		b.ignores = i == 0 ? kPlayer : i == 1 ? 128 : 0;
		balls[i] = w.add(b);
	}
	u32 hits = 0;
	for (int i = 0; i < 180; ++i) {
		step(w);
		for (u32 k = 0; k < w.hitCount(); ++k)
			hits += w.hits()[k].a == balls[0] || w.hits()[k].b == balls[0];
	}
	CHECK(near(w.position(balls[0]).getY(), 0.2f, 0.01f) && hits == 1);	// the floor
	for (u32 i = 1; i < 4; ++i)
		CHECK(near(w.position(balls[i]).getY(), 3.7f, 0.01f) && w.asleep(balls[i]));

	PhysicsRayHit hit;
	const Point3 above(0, 9, 0), below(0, -9, 0);
	CHECK(w.rayCast(above, below, hit) && hit.body == shelf);
	CHECK(w.rayCast(above, below, hit, kNoBody, kBall) && hit.body == shelf);
	CHECK(w.rayCast(above, below, hit, kNoBody, kPlayer | kBall) && near(hit.position.getY(), 0.0f));

	// The shelf lets the balls through: those asleep on it wake and fall. Later it holds again.
	w.setGroups(shelf, kPlayer, kBall);
	run(w, 90);
	CHECK(near(w.position(balls[1]).getY(), 0.2f, 0.01f) && near(w.position(balls[2]).getY(), 0.2f, 0.01f));
	CHECK(near(w.position(balls[3]).getY(), 3.7f, 0.01f));
	w.setGroups(shelf, 0, 0);
	CHECK(w.rayCast(above, below, hit, kNoBody, kPlayer) && hit.body == shelf);
	w.setTransform(balls[1], Point3(0, 4, 0), Quat::identity());
	run(w, 120);
	CHECK(near(w.position(balls[1]).getY(), 3.7f, 0.01f));
}

} // namespace

int main()
{
	static const struct {
		const char *name;
		void (*run)();
	} tests[] = {
		{"init", testInit}, {"ids", testIds}, {"commands", testCommands}, {"crate on the floor", testScene},
		{"reused places", testReuse}, {"moving platform", testMovingPlatform}, {"many changes", testManyChanges},
		{"churn", testChurn}, {"sleep", testSleep},
		{"same as the PPU", testSame}, {"same as the PPU, late", testSameLate}, {"late nodes", testLateNodes},
		{"lines", testRays}, {"balls", testBalls}, {"follow camera", testFollow}, {"upright", testUpright}, {"ground", testGround}, {"groups", testGroups},
		{"fast bodies", testFast},
		{"character", testCharacter}, {"character's ground", testCharacterGround}, {"character and things", testCharacterThings},
	};
	int failures = 0, count = 0;
	jobs.init();
	SpuJobsConfig one;
	one.spuCount = 1;
	oneSpu.init(one);
	for (int k = 0; k < 2; ++k) {
		useJobs = k != 0;
		for (const auto &t : tests) {
			if ((t.run == testSame || t.run == testSameLate) && !useJobs)
				continue;
			failed = 0;
			t.run();
			printf("%-6s %s, %s\n", failed ? "FAILED" : "ok", t.name, useJobs ? "SPU jobs" : "PPU");
			failures += failed;
			++count;
		}
	}
	printf("physics world: %d of %d tests failed\n", failures, count);
	return failures;
}
