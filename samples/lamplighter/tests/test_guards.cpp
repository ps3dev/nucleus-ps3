// Tests of the guards on the PC: the ways they find, and what they do in the village. Prints a line
// per test; exits with the number that failed.

#include <math.h>
#include <stdio.h>

#include <nucleus/physics/character.hpp>
#include <nucleus/physics/physics_world.hpp>
#include <nucleus/scene.hpp>

#include "guards.hpp"
#include "paths.hpp"
#include "pilot.hpp"
#include "round.hpp"
#include "village.hpp"

using namespace lamplighter;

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

Village village;
Paths paths;

f32 flat(const Point3 &a, const Point3 &b)
{
	const Vector3 d = a - b;
	return sqrtf(d.getX() * d.getX() + d.getZ() * d.getZ());
}

u32 seed = 1;
f32 random(f32 from, f32 to)
{
	seed = seed * 1664525u + 1013904223u;
	return from + (to - from) * static_cast<f32>(seed >> 8) / 16777216.0f;
}

u32 randomCell()
{
	for (;;) {
		const u32 cell = static_cast<u32>(random(0.0f, static_cast<f32>(Paths::kCells) - 1.0f));
		if (paths.walkable(cell))
			return cell;
	}
}

// Every lamp can be reached from the start, up on the raised part too.
void testLamps()
{
	Paths::Way way;
	for (u32 i = 0; i < kLamps; ++i) {
		const Point3 lamp = village.lamp(i);
		CHECK(paths.find(village.start(), lamp, way));
		CHECK(way.count && flat(way.corners[way.count - 1], lamp) < 1.0f);
		CHECK(way.count && fabsf(way.corners[way.count - 1].getY() - lamp.getY()) < 0.1f);
	}
}

// Ways are as short as any: compared with the cost to every cell, worked out by going over the
// whole grid until nothing changes. One can walk straight between the corners.
void testShortest()
{
	static f32 cost[Paths::kCells];
	u32 most = 0;
	for (u32 k = 0; k < 6; ++k) {
		const u32 start = randomCell();
		for (f32 &c : cost)
			c = 1e9f;
		cost[start] = 0.0f;
		const auto near = [](u32 a, s32 dx, s32 dz) -> s32 {
			const s32 x = static_cast<s32>(a % Paths::kSide) + dx, z = static_cast<s32>(a / Paths::kSide) + dz;
			if (x < 0 || z < 0 || x >= static_cast<s32>(Paths::kSide) || z >= static_cast<s32>(Paths::kSide))
				return -1;
			const u32 b = static_cast<u32>(z) * Paths::kSide + static_cast<u32>(x);
			return paths.walkable(b) && fabsf(paths.height(a) - paths.height(b)) < 0.455f ? static_cast<s32>(b) : -1;
		};
		for (bool changed = true; changed;) {
			changed = false;
			for (u32 a = 0; a < Paths::kCells; ++a) {
				if (cost[a] > 1e8f)
					continue;
				for (s32 dz = -1; dz <= 1; ++dz)
					for (s32 dx = -1; dx <= 1; ++dx) {
						const s32 b = near(a, dx, dz);
						if (b < 0 || (dx && dz && (near(a, dx, 0) < 0 || near(a, 0, dz) < 0)))
							continue;
						const f32 c = cost[a] + (dx && dz ? 0.7f : 0.5f);
						if (c < cost[b] - 1e-3f) {
							cost[b] = c;
							changed = true;
						}
					}
			}
		}
		for (u32 n = 0; n < 60; ++n) {
			const u32 goal = randomCell();
			Paths::Way way;
			const bool found = paths.find(paths.place(start), paths.place(goal), way);
			CHECK(found && cost[goal] < 1e8f);	// what cannot be reached is no cell to stand on
			if (!found)
				continue;
			most = most > paths.looked() ? most : paths.looked();
			CHECK(fabsf(paths.cost() - cost[goal]) < 0.05f);
			CHECK(way.count < Paths::kMaxCorners);
			Point3 at = paths.place(start);
			f32 far = 0.0f;
			for (u32 i = 0; i < way.count; ++i) {
				CHECK(paths.straight(at, way.corners[i]));
				far += flat(at, way.corners[i]);
				at = way.corners[i];
			}
			CHECK(flat(at, paths.place(goal)) < 0.01f);
			CHECK(far < 1.0102f * cost[goal] + 0.01f);	// pulled straight, it only gets shorter (14 / 10 < sqrt(2))
		}
	}
	printf("  a search takes up %u of %u cells at most\n", most, Paths::kCells);
}

struct Game {
	PhysicsWorld world;
	PhysicsCharacter player;
	BodyId crates[kCrates];
	Guards guards;
	SceneNode nodes[kGuards];

	bool init(const Point3 &where)
	{
		PhysicsConfig config;
		config.maxBodies = 256;
		config.maxPairs = 1024;
		if (!ok(world.init(config)))
			return false;
		for (u32 i = 0; i < village.boxCount(); ++i) {
			const Box &b = village.box(i);
			if (!b.solid || b.tiltX != 0.0f || b.tiltZ != 0.0f)
				continue;
			PhysicsBody body = PhysicsBody::box(b.half, 0.0f);
			body.position = b.centre;
			world.add(body);
		}
		for (u32 i = 0; i < kCrates; ++i) {
			PhysicsBody body = PhysicsBody::box(Vector3(kCrateHalf), 15.0f);
			body.position = village.crate(i);
			body.friction = 0.6f;
			body.groups = 2;
			crates[i] = world.add(body);
		}
		CharacterConfig who;
		who.radius = 0.3f;
		who.acceleration = 22.0f;
		who.groups = 1;
		SceneNode *each[kGuards];
		for (u32 i = 0; i < kGuards; ++i)
			each[i] = &nodes[i];
		return ok(player.init(world, who, where)) && ok(guards.init(world, village, who, each));
	}
	void step(const Vector3 &velocity, bool jump = false)
	{
		player.move(velocity, jump, kDt);
		guards.step(player, crates, kCrates, kDt);
		world.step(kDt);
	}
	// Along a way at the player's speed; true once there.
	bool goTo(const Point3 &where, bool jump = false)
	{
		const f32 far = flat(where, player.feet());
		const Vector3 d = where - player.feet();
		step(far < 0.3f ? Vector3(0.0f) : Vector3(d.getX(), 0.0f, d.getZ()) * (4.5f / far), jump);
		return far < 0.3f;
	}
	void release()
	{
		guards.release();
		player.release();
		world.release();
	}
};

// Ten minutes with nobody about: they go their rounds and nobody stays anywhere for long.
void testRounds()
{
	static Game g;
	const Point3 hidden(21.4f, 0.0f, 18.5f);		// behind the tower: out of their sight
	CHECK(g.init(hidden));
	Point3 was[kGuards];
	f32 walked[kGuards] = {}, longest = 0.0f, still[kGuards] = {};
	for (u32 i = 0; i < kGuards; ++i)
		was[i] = g.guards.body(i).feet();
	u32 up = 0;
	for (u32 n = 0; n < 60 * 600; ++n) {
		g.player.place(hidden);
		g.step(Vector3(0.0f));
		CHECK(g.guards.noticed() < 0);
		for (u32 i = 0; i < kGuards; ++i) {
			const Point3 at = g.guards.body(i).feet();
			CHECK(at.getY() > -0.1f && at.getY() < 1.8f);
			up += at.getY() > 1.5f;
			still[i] += kDt;
			if (flat(at, was[i]) > 0.5f) {
				walked[i] += flat(at, was[i]);
				was[i] = at;
				longest = fmaxf(longest, still[i]);
				still[i] = 0.0f;
			}
		}
	}
	for (u32 i = 0; i < kGuards; ++i) {
		CHECK(walked[i] > 500.0f);
		CHECK(still[i] < 6.0f);
	}
	printf("  walked %.0f, %.0f and %.0f m, stood %.1f s at the longest, %.0f s on the raised part\n", walked[0], walked[1], walked[2], longest,
		   static_cast<f32>(up) * kDt);
	CHECK(longest < 6.0f);
	CHECK(up > 600);
	g.release();
}

// Someone who stands in its way is noticed and caught.
void testCaught()
{
	static Game g;
	CHECK(g.init(Point3(-19.6f, 0.0f, 5.0f)));
	s32 who = -1;
	f32 noticed = -1.0f, t = 0.0f;
	for (; t < 90.0f && who < 0; t += kDt) {
		g.step(Vector3(0.0f));
		if (g.guards.noticed() >= 0 && noticed < 0.0f)
			noticed = t;
		who = g.guards.caught();
	}
	printf("  noticed after %.1f s, caught %.1f s later by guard %d\n", noticed, t - noticed, who);
	CHECK(who >= 0 && noticed > 0.0f && t - noticed < 8.0f);
	g.release();
}

// Running from it around houses and over a low wall: it loses sight, looks about, and goes back to its round.
void testLost()
{
	static Game g;
	CHECK(g.init(Point3(-9.6f, 0.0f, 9.0f)));
	const Point3 away[] = {Point3(-9.1f, 0.0f, 12.0f), Point3(-9.1f, 0.0f, 19.6f), Point3(0.3f, 0.0f, 19.6f), Point3(0.3f, 0.0f, 8.6f),
						   Point3(6.5f, 0.0f, 0.0f), Point3(6.5f, 0.0f, -9.7f), Point3(10.0f, 0.0f, -10.2f), Point3(10.0f, 0.0f, -20.0f),
						   Point3(19.9f, 0.0f, -20.0f), Point3(20.0f, 0.0f, -11.4f), Point3(11.5f, 0.0f, -11.4f),
						   Point3(10.6f, 0.0f, 0.0f), Point3(10.6f, 0.0f, 10.0f)};
	bool chased = false, searched = false, back = false;
	u32 leg = 0;
	f32 t = 0.0f;
	for (; t < 60.0f && !back; t += kDt) {
		if (g.guards.noticed() == 0)
			chased = true;
		if (chased && leg < sizeof(away) / sizeof(away[0]))
			leg += g.goTo(away[leg], leg == 5 && g.player.feet().getZ() < -6.6f);	// over the low wall
		else
			g.step(Vector3(0.0f));
		CHECK(g.guards.caught() < 0);
		if (g.guards.mood(0) == Guards::Mood::Search)
			searched = true;
		back = searched && g.guards.mood(0) == Guards::Mood::Patrol;
	}
	printf("  back on its round after %.1f s\n", t);
	CHECK(chased);
	CHECK(searched);
	CHECK(back);
	g.release();
}

// On the fountain's rim, where they cannot follow: one comes as near as it gets, without searching
// the whole village for a way.
void testFountain()
{
	static Game g;
	CHECK(g.init(Point3(0.0f, 0.6f, 1.6f)));
	u32 most = 0, searches = 0;
	f32 nearest = 1e9f;
	bool noticed = false;
	for (f32 t = 0.0f; t < 60.0f && g.guards.caught() < 0; t += kDt) {
		g.step(Vector3(0.0f));
		noticed |= g.guards.noticed() >= 0;
		searches += g.guards.looked() > 0;
		most = most > g.guards.looked() ? most : g.guards.looked();
		for (u32 i = 0; i < kGuards; ++i)
			nearest = fminf(nearest, flat(g.player.feet(), g.guards.body(i).feet()));
	}
	printf("  came to %.2f m, %u searches, %u cells at most\n", nearest, searches, most);
	CHECK(noticed && nearest < 1.2f);
	CHECK(most < 2000 && searches < 200);
	g.release();
}

// Nobody is seen through a house.
void testHidden()
{
	static Game g;
	CHECK(g.init(Point3(-14.0f, 0.0f, -18.5f)));		// behind the house in the north west
	f32 most = 0.0f;
	for (f32 t = 0.0f; t < 25.0f; t += kDt) {
		g.step(Vector3(0.0f));
		most = fmaxf(most, g.guards.suspicion(0));
	}
	CHECK(most == 0.0f);
	g.release();
}

// The autopilot plays: lamps are lit and put out, games are won, and nothing gets stuck.
void testGames()
{
	static Game g;
	static Round round;
	static Pilot pilot;
	CHECK(g.init(village.start()));
	round.init(village, g.player, g.guards);
	pilot.init(village);
	u32 won = 0, lost = 0, caught = 0, out = 0, lit = 0;
	f32 longest = 0.0f, wins = 0.0f;
	for (u32 n = 0; n < 12; ++n) {
		round.begin();
		pilot.begin();
		for (u32 i = 0; i < kCrates; ++i)
			g.world.setTransform(g.crates[i], village.crate(i), Quat::identity());
		for (u32 k = 0; k < 60 * n; ++k) {		// each game another start
			g.guards.step(g.player, g.crates, kCrates, kDt);
			g.world.step(kDt);
		}
		while (round.phase() != Round::Phase::Won && round.phase() != Round::Phase::Lost && round.time() < 600.0f) {
			round.step(pilot.step(round, g.player, g.guards, kDt), g.crates, kCrates, kDt);
			g.world.step(kDt);
			const Round::Events &e = round.events();
			lit += e.lit >= 0;
			out += e.out >= 0;
			caught += e.caught >= 0;
			if (e.caught >= 0)
				pilot.begin();
			u32 count = 0;
			for (u32 i = 0; i < kLamps; ++i)
				count += round.lit(i);
			CHECK(count == round.litCount());
		}
		won += round.phase() == Round::Phase::Won;
		lost += round.phase() == Round::Phase::Lost;
		if (round.phase() == Round::Phase::Won)
			wins += round.time();
		longest = fmaxf(longest, round.time());
		printf("  game %u: %s after %.0f s, %u lit, %u tries left\n", n, round.phase() == Round::Phase::Won ? "won" : round.phase() == Round::Phase::Lost ? "lost" : "OPEN",
			   round.time(), round.litCount(), round.tries());
	}
	printf("  %u won in %.0f s each, %u lost; caught %u times, %u lamps lit, %u put out\n", won, won ? wins / static_cast<f32>(won) : 0.0f, lost, caught, lit,
		   out);
	CHECK(won + lost == 12 && won > 0);
	CHECK(lit > 24 * won && out > 0);
	CHECK(longest < 500.0f);
	g.release();
}

} // namespace

int main()
{
	village.build();
	paths.build(village);
	const struct {
		const char *name;
		void (*run)();
	} tests[] = {{"ways to the lamps", testLamps}, {"shortest ways", testShortest}, {"rounds", testRounds}, {"caught", testCaught}, {"lost", testLost}, {"fountain", testFountain}, {"hidden", testHidden}, {"whole games", testGames}};
	int failures = 0;
	for (const auto &t : tests) {
		failed = 0;
		t.run();
		printf("%-6s %s\n", failed ? "FAILED" : "ok", t.name);
		failures += failed;
	}
	printf("lamplighter: %d tests failed\n", failures);
	return failures;
}
