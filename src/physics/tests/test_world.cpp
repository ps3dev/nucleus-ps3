// Tests of PhysicsWorld on the PC, with stand-ins (host/) for vectormath and the scene. Prints a
// line per test; exits with the number that failed.

#include <nucleus/physics/physics_world.hpp>

#include <math.h>
#include <stdio.h>

#include <nucleus/scene.hpp>

using namespace nucleus;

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

bool near(f32 a, f32 b, f32 by = 1e-4f) { return fabsf(a - b) <= by; }

void run(PhysicsWorld &w, int steps)
{
	for (int i = 0; i < steps; ++i)
		w.step(kDt);
}

void testInit()
{
	PhysicsWorld w;
	PhysicsConfig c;
	CHECK(w.add(PhysicsBody()) == kNoBody);	// not initialized
	w.step(kDt);
	c.maxBodies = 0;
	CHECK(w.init(c) == Result::ErrInvalidArgument);
	c.maxBodies = PhysicsWorld::kMaxBodies + 1;
	CHECK(w.init(c) == Result::ErrInvalidArgument);
	c.maxBodies = 3;
	CHECK(ok(w.init(c)) && w.valid());
	CHECK(w.init(c) == Result::ErrAlreadyInitialized);
	CHECK(w.add(PhysicsBody::box(Vector3(0.0f), 1.0f)) == kNoBody);
	CHECK(w.add(PhysicsBody::sphere(1.0f, -1.0f)) == kNoBody);
	for (int i = 0; i < 3; ++i)
		CHECK(w.add(PhysicsBody::sphere(1.0f, 1.0f)) != kNoBody);
	CHECK(w.add(PhysicsBody::sphere(1.0f, 1.0f)) == kNoBody);	// full
	w.release();
	CHECK(!w.valid() && ok(w.init()));
}

// An id is dead once its body is, also when another takes the place.
void testIds()
{
	PhysicsWorld w;
	CHECK(ok(w.init()));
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
	w.step(kDt);
	CHECK(w.velocity(c).getX() == 0.0f);
}

// Changes wait for the step, and are made in their order.
void testCommands()
{
	PhysicsWorld w;
	PhysicsConfig config;
	config.gravity = Vector3(0.0f);
	CHECK(ok(w.init(config)));
	PhysicsBody body = PhysicsBody::box(Vector3(0.5f), 2.0f);
	body.angularDamping = 0.0f;
	const BodyId a = w.add(body);
	w.step(kDt);
	w.setVelocity(a, Vector3(1, 0, 0));
	CHECK(w.velocity(a).getX() == 0.0f);
	w.applyImpulse(a, Vector3(4, 0, 0));	// + 2 m/s
	w.step(kDt);
	CHECK(near(w.velocity(a).getX(), 3.0f) && near(w.position(a).getX(), 3.0f * kDt));
	w.setVelocity(a, Vector3(5, 0, 0));
	w.setVelocity(a, Vector3(0.0f));
	w.setTransform(a, Point3(0, 10, 0), Quat::identity());
	CHECK(w.position(a).getY() == 10.0f);
	w.step(kDt);
	CHECK(near(w.position(a).getY(), 10.0f) && near(w.velocity(a).getX(), 0.0f));
	// At a corner's height it turns, about the axis the cross product says.
	const Point3 p = w.position(a);
	w.applyImpulse(a, Vector3(1, 0, 0), Point3(p.getX(), p.getY() + 0.5f, p.getZ()));
	w.step(kDt);
	CHECK(near(w.velocity(a).getX(), 0.5f));
	CHECK(w.angularVelocity(a).getZ() < -0.5f && near(w.angularVelocity(a).getX(), 0.0f));
	w.setAngularVelocity(a, Vector3(0, 2, 0));
	w.step(kDt);
	CHECK(near(w.angularVelocity(a).getY(), 2.0f) && near(w.angularVelocity(a).getZ(), 0.0f));
}

// A crate falls on the floor: one hit, its node follows, and it stays.
void testScene()
{
	PhysicsWorld w;
	SceneNode node;
	CHECK(ok(w.init()));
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
		w.step(kDt);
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
	w.step(kDt);
	const f32 y1 = w.position(id).getY();
	w.updateNodes(0.25f);
	CHECK(y1 > y0 + 0.05f && near(node.position().getY(), y0 + 0.25f * (y1 - y0), 1e-3f));
	// Set down elsewhere it does not glide there.
	w.setTransform(id, Point3(50, 20, 0), Quat::identity());
	w.updateNodes(0.25f);
	CHECK(near(node.position().getX(), 50.0f) && near(node.position().getY(), 20.0f));
	// Removed, the node is left alone.
	w.remove(id);
	w.step(kDt);
	node.setPosition(Vector3(1, 2, 3));
	w.updateNodes(0.5f);
	CHECK(node.position().getX() == 1.0f && w.stats().contacts == 0);
}

// A body in the place of another does not take over its contacts' push.
void testReuse()
{
	PhysicsWorld w;
	CHECK(ok(w.init()));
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
	CHECK(ok(w.init()));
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
	CHECK(ok(w.init(config)));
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
	w.step(kDt);
	CHECK(near(w.velocity(ids[0]).getX(), 12.0f));
	CHECK(w.add(PhysicsBody::sphere(0.5f, 1.0f)) != kNoBody);
}

// Bodies come and go at random; nothing falls through, no id is taken twice.
void testChurn()
{
	PhysicsWorld w;
	PhysicsConfig config;
	config.maxBodies = 65;
	CHECK(ok(w.init(config)));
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
			w.step(kDt);
	}
	CHECK(w.stats().dropped == 0);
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
		{"churn", testChurn},
	};
	int failures = 0;
	for (const auto &t : tests) {
		failed = 0;
		t.run();
		printf("%-6s %s\n", failed ? "FAILED" : "ok", t.name);
		failures += failed;
	}
	printf("physics world: %d of %d tests failed\n", failures, static_cast<int>(sizeof(tests) / sizeof(tests[0])));
	return failures;
}
