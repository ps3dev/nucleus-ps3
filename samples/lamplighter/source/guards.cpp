#include "guards.hpp"

#include <math.h>

#include "village.hpp"

namespace lamplighter {

namespace {

constexpr f32 kPatrolSpeed = 1.4f, kChaseSpeed = 3.8f, kSearchSpeed = 2.2f;	// the player runs 4.5
constexpr f32 kSight = 13.0f;
constexpr f32 kWide = 0.5f;			// cosine of half the angle it sees
constexpr f32 kHears = 2.2f;		// so near it notices whoever moves, behind it too
constexpr f32 kReach = 0.85f;
constexpr f32 kGivesUp = 2.5f;		// seconds without seeing the player
constexpr f32 kLooksAround = 4.0f;

const struct {
	u32 count;
	f32 at[Guards::kStops][2];
} kRound[kGuards] = {
	{6, {{-9.5f, -0.5f}, {-9.6f, 11.6f}, {-19.6f, 11.5f}, {-19.6f, 0.0f}, {-19.6f, -8.6f}, {-9.6f, -8.6f}}},	// the west
	{7, {{10.6f, 10.0f}, {10.5f, 19.2f}, {0.0f, 19.3f}, {-9.8f, 19.4f}, {-9.4f, 9.0f}, {-3.6f, 4.2f}, {4.0f, 4.2f}}},	// the south
	{8, {{10.3f, -10.0f}, {10.3f, -19.4f}, {-0.2f, -19.4f}, {-0.2f, -7.0f}, {6.5f, 0.0f}, {15.0f, 0.0f}, {17.5f, 4.5f}, {14.5f, 0.0f}}},	// north and east
};

Vector3 level(const Vector3 &v) { return Vector3(v.getX(), 0.0f, v.getZ()); }

} // namespace

Result Guards::init(PhysicsWorld &world, const Village &village, const CharacterConfig &who, SceneNode *const *nodes)
{
	world_ = &world;
	people_ = who.groups;
	paths_.build(village);
	for (u32 i = 0; i < kGuards; ++i) {
		for (u32 k = 0; k < kRound[i].count; ++k) {
			const f32 x = kRound[i].at[k][0], z = kRound[i].at[k][1];
			stops_[i][k] = Point3(x, village.floor(x, z, 0.0f, kTerrace + 0.1f), z);
		}
		CharacterConfig c = who;
		c.node = nodes[i];
		const Result r = guards_[i].body.init(world, c, stops_[i][0]);
		if (!ok(r))
			return r;
	}
	begin();
	return Result::Ok;
}

void Guards::release()
{
	for (Guard &g : guards_)
		g.body.release();
	world_ = nullptr;
}

void Guards::begin()
{
	for (u32 i = 0; i < kGuards; ++i) {
		Guard &g = guards_[i];
		g.body.place(stops_[i][0]);
		g.mood = Mood::Patrol;
		g.velocity = Vector3(0.0f);
		g.looking = normalize(level(stops_[i][1] - stops_[i][0]));
		g.stop = 1;
		g.suspicion = g.unseen = g.again = g.wait = g.stuck = 0.0f;
		g.planned = false;
	}
	noticed_ = caught_ = -1;
}

void Guards::stand(u32 i, f32 dt)
{
	guards_[i].velocity = Vector3(0.0f);
	guards_[i].body.move(Vector3(0.0f), false, dt);
}

bool Guards::sees(const Guard &g, const PhysicsCharacter &player) const
{
	const Vector3 d = player.feet() - g.body.feet();
	const f32 far = length(d);
	if (far > kSight)
		return false;
	const bool hears = far < kHears && length(level(player.velocity())) > 1.0f;
	if (!hears && dot(level(d), g.looking) < kWide * length(level(d)))
		return false;
	// Its eyes to the player's head, over the low walls: what can be seen of them.
	PhysicsRayHit hit;
	return !world_->rayCast(g.body.feet() + Vector3(0.0f, 1.65f, 0.0f), player.feet() + Vector3(0.0f, 1.35f, 0.0f), hit, g.body.body(), people_);
}

// Towards a place, on the way found to it; a new one now and then.
void Guards::walk(Guard &g, const Point3 &goal, f32 speed, f32 dt)
{
	const Point3 feet = g.body.feet();
	Point3 to = goal;
	if (paths_.straight(feet, goal)) {
		g.planned = false;
		g.again = 0.0f;
	} else {
		if (g.again <= 0.0f && !searched_) {
			searched_ = true;
			g.planned = paths_.find(feet, goal, g.way);
			looked_ = paths_.looked();
			g.corner = 0;
			g.again = g.mood == Mood::Chase ? 0.4f : 2.0f;
		}
		if (!g.planned) {
			g.velocity = Vector3(0.0f);
			return;
		}
		while (g.corner + 1 < g.way.count && length(level(g.way.corners[g.corner] - feet)) < 0.3f)
			++g.corner;
		to = g.way.corners[g.corner];
	}
	const Vector3 d = level(to - feet);
	const f32 far = length(d);
	if (far < 0.1f) {
		g.velocity = Vector3(0.0f);
		return;
	}
	Vector3 way = d * (1.0f / far);
	// Past another guard coming the other way: each keeps to the right.
	for (const Guard &other : guards_) {
		const Vector3 o = level(other.body.feet() - feet);
		const f32 near = length(o);
		if (&other != &g && near < 1.6f && near > 0.01f && dot(o, way) > 0.3f * near)
			way = normalize(way + Vector3(-way.getZ(), 0.0f, way.getX()) * 0.9f);
	}
	// It does not get on: sideways for a moment.
	g.stuck = length(level(g.body.velocity())) < 0.25f * speed ? g.stuck + dt : 0.0f;
	if (g.stuck > 0.7f) {
		way = normalize(way * 0.2f + Vector3(-way.getZ(), 0.0f, way.getX()));
		if (g.stuck > 1.4f)
			g.stuck = g.again = 0.0f;
	}
	g.velocity = way * speed;
}

void Guards::step(const PhysicsCharacter &player, const BodyId *crates, u32 crateCount, f32 dt)
{
	noticed_ = caught_ = -1;
	looked_ = 0;
	searched_ = false;
	paths_.clearObstacles();
	for (u32 i = 0; i < crateCount; ++i)
		paths_.addObstacle(world_->position(crates[i]), kCrateHalf);

	for (u32 i = 0; i < kGuards; ++i) {
		Guard &g = guards_[i];
		g.again -= dt;
		const Vector3 d = player.feet() - g.body.feet();
		const f32 far = length(level(d));
		const bool seen = sees(g, player);
		g.unseen = seen ? 0.0f : g.unseen + dt;
		if (seen)
			g.lastSeen = player.feet();

		if (g.mood != Mood::Chase) {
			// The nearer, the sooner it is sure: half a second to three.
			const f32 sure = 0.4f + 2.4f * far / kSight;
			g.suspicion += seen ? dt / (g.mood == Mood::Search ? 0.5f * sure : sure) : -0.4f * dt;
			g.suspicion = fminf(fmaxf(g.suspicion, 0.0f), 1.0f);
			if (g.suspicion == 1.0f) {
				g.mood = Mood::Chase;
				g.planned = false;
				g.again = 0.0f;
				noticed_ = static_cast<s32>(i);
			}
		}

		switch (g.mood) {
		case Mood::Patrol: {
			if (seen && g.suspicion > 0.25f) {	// stops and looks
				g.velocity = Vector3(0.0f);
				g.looking = normalize(level(d));
				break;
			}
			if (g.wait > 0.0f) {
				g.wait -= dt;
				g.velocity = Vector3(0.0f);
				break;
			}
			const Point3 &stop = stops_[i][g.stop];
			if (length(level(stop - g.body.feet())) < 0.6f) {
				g.stop = (g.stop + 1) % kRound[i].count;
				g.wait = 1.0f;
				g.planned = false;
				g.again = 0.0f;
				g.velocity = Vector3(0.0f);
				break;
			}
			walk(g, stop, kPatrolSpeed, dt);
			break;
		}
		case Mood::Chase:
			if (g.unseen > kGivesUp) {
				g.mood = Mood::Search;
				g.wait = kLooksAround;
				g.suspicion = 0.5f;
				g.planned = false;
				g.again = 0.0f;
				g.velocity = Vector3(0.0f);
				break;
			}
			// For a moment it guesses where the player went, then it goes where it saw them last.
			walk(g, g.unseen < 0.8f ? player.feet() : g.lastSeen, kChaseSpeed, dt);
			if (far < kReach && fabsf(d.getY()) < 1.2f && seen)
				caught_ = static_cast<s32>(i);
			break;
		case Mood::Search:
			if (length(level(g.lastSeen - g.body.feet())) > 0.8f && g.wait == kLooksAround && g.unseen < 12.0f) {
				walk(g, g.lastSeen, kSearchSpeed, dt);
				break;
			}
			// Turns once around where it lost them.
			g.velocity = Vector3(0.0f);
			g.wait -= dt;
			{
				const f32 turn = 2.0f * kPi / kLooksAround * dt, c = cosf(turn), s = sinf(turn);
				const f32 x = g.looking.getX(), z = g.looking.getZ();
				g.looking = normalize(Vector3(c * x + s * z, 0.0f, c * z - s * x));
			}
			if (g.wait <= 0.0f) {
				g.mood = Mood::Patrol;
				g.wait = 0.0f;
				g.suspicion = 0.0f;
				g.planned = false;
				g.again = 0.0f;
			}
			break;
		}
		if (length(g.velocity) > 0.1f)
			g.looking = normalize(level(g.velocity));
		g.body.move(g.velocity, false, dt);
	}
}

} // namespace lamplighter
