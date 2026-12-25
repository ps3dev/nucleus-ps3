#include "round.hpp"

#include <math.h>

namespace crates {

namespace {

constexpr f32 kGravity = 9.81f;
constexpr f32 kRadius = 0.35f, kHalfHeight = 0.55f;	// the player: 1.8 m
constexpr f32 kWalk = 6.0f;			// m/s
constexpr f32 kJump = 4.8f;
constexpr f32 kAirPush = 8.0f;		// m/s2, to steer a jump
constexpr f32 kSteepest = 0.7f;		// cosine: the player slides down what is steeper
constexpr f32 kTurn = 2.6f;			// rad/s
constexpr f32 kLookUp = 1.2f, kLookDown = -1.0f;
constexpr u8 kPlayerGroup = 1;		// what balls pass through
constexpr u32 kFewestBalls = 20, kFewerBalls = 4;	// a round
constexpr u32 kCratePoints = 10, kBallPoints = 50;

void *tag(Thing t) { return reinterpret_cast<void *>(static_cast<uintptr_t>(t)); }

f32 clamp(f32 v, f32 from, f32 to) { return v < from ? from : v > to ? to : v; }

} // namespace

Result Round::init(const HeightField &field, SpuJobs *jobs, const Nodes &nodes)
{
	field_ = &field;
	nodes_ = nodes;
	PhysicsConfig config;
	config.maxBodies = kMaxCrates + kMaxBalls + kSites + 6;
	config.maxPairs = 2048;
	config.hitSpeed = 0.8f;
	config.jobs = jobs;
	const Result r = world_.init(config);
	if (!ok(r))
		return r;

	PhysicsBody ground = PhysicsBody::ground(field);
	ground.friction = 0.8f;
	ground.user = tag(Thing::Ground);
	bool all = world_.add(ground) != kNoBody;
	// Beside the landscape is nothing: walls nobody sees keep everything on it.
	const Vector3 inwards[4] = {Vector3(1.0f, 0.0f, 0.0f), Vector3(-1.0f, 0.0f, 0.0f), Vector3(0.0f, 0.0f, 1.0f),
								Vector3(0.0f, 0.0f, -1.0f)};
	for (const Vector3 &n : inwards)
		all &= world_.add(PhysicsBody::plane(n, Point3(n * -kEdge))) != kNoBody;
	for (u32 i = 0; i < kSites; ++i) {
		const Site &s = kSite[i];
		top_[i] = field.height(s.x, s.z) + kPlatformHeight;
		PhysicsBody b = PhysicsBody::box(Vector3(s.halfX, 0.5f * kPlatformHeight, s.halfZ), 0.0f);
		b.position = Point3(s.x, top_[i] - 0.5f * kPlatformHeight, s.z);
		b.user = tag(Thing::Platform);
		all &= world_.add(b) != kNoBody;
	}
	PhysicsBody player = PhysicsBody::capsule(kRadius, kHalfHeight, 80.0f);
	player.position = Point3(0.0f, field.height(0.0f, 0.0f) + kHalfHeight + kRadius, 0.0f);
	player.upright = true;
	player.friction = 0.0f;		// walk() stops it
	player.node = nodes.player;
	player.groups = kPlayerGroup;
	player.user = tag(Thing::Player);
	player_ = world_.add(player);
	return all && player_ != kNoBody ? Result::Ok : Result::ErrOutOfMemory;
}

bool Round::start()
{
	const bool next = phase_ == Phase::Won;
	number_ = next ? number_ + 1 : 1;
	points_ = next ? points_ : 0;
	const u32 fewer = kFewerBalls * (number_ - 1);
	ballsLeft_ = fewer < kMaxBalls - kFewestBalls ? kMaxBalls - fewer : kFewestBalls;

	for (u32 i = 0; i < crateCount_; ++i)
		world_.remove(crates_[i].id);
	for (u32 i = 0; i < ballsThrown_; ++i)
		world_.remove(balls_[i]);
	crateCount_ = cratesDown_ = ballsThrown_ = hitCount_ = 0;
	bool all = true;
	for (u32 i = 0; i < kSites; ++i)
		all &= addStack(i);

	world_.setTransform(player_, Point3(0.0f, field_->height(0.0f, 0.0f) + kHalfHeight + kRadius, 0.0f), Quat::identity());
	world_.setVelocity(player_, Vector3(0.0f));
	yaw_ = pitch_ = charge_ = 0.0f;
	aiming_ = false;
	sinceThrow_ = 0.0f;
	sinceJump_ = 1.0f;	// on the ground: the speed from before is of no use
	phase_ = Phase::Playing;
	return all;
}

bool Round::addCrate(u32 site, f32 x, u32 level, f32 z)
{
	if (crateCount_ == kMaxCrates)
		return false;
	PhysicsBody b = PhysicsBody::box(Vector3(kCrateHalf), 12.0f);
	b.position = Point3(kSite[site].x + x, top_[site] + kCrateHalf * static_cast<f32>(2 * level + 1), kSite[site].z + z);
	b.friction = 0.6f;
	b.node = nodes_.crates[crateCount_];
	b.user = tag(Thing::Crate);
	Crate &c = crates_[crateCount_];
	c.id = world_.add(b);
	c.site = static_cast<u8>(site);
	c.down = false;
	if (c.id == kNoBody)
		return false;
	++crateCount_;
	return true;
}

bool Round::addStack(u32 site)
{
	constexpr f32 kApart = 2.0f * kCrateHalf + 0.02f;
	bool all = true;
	// a layer of nx by nz crates around the middle
	const auto layer = [&](u32 level, u32 nx, u32 nz, f32 apart) {
		for (u32 k = 0; k < nz; ++k)
			for (u32 i = 0; i < nx; ++i)
				all &= addCrate(site, (static_cast<f32>(i) - 0.5f * static_cast<f32>(nx - 1)) * apart, level,
								(static_cast<f32>(k) - 0.5f * static_cast<f32>(nz - 1)) * apart);
	};
	switch (kSite[site].stack) {
	case Stack::Steps:
		for (u32 l = 0; l < 5; ++l)
			layer(l, 5 - l, 1, kApart);
		break;
	case Stack::Tower:
		for (u32 l = 0; l < 5; ++l)
			layer(l, 2, 2, kApart);
		break;
	case Stack::Pyramid:
		for (u32 l = 0; l < 3; ++l)
			layer(l, 3 - l, 3 - l, kApart);
		break;
	case Stack::Columns:
		for (u32 l = 0; l < 5; ++l)
			layer(l, 3, 1, 1.5f);
		break;
	case Stack::Block:
		for (u32 l = 0; l < 2; ++l)
			layer(l, 3, 3, kApart);
		break;
	case Stack::Wall:
		for (u32 l = 0; l < 4; ++l)
			layer(l, 4, 1, kApart);
		break;
	}
	return all;
}

void Round::step(f32 dt, const Controls &controls)
{
	yaw_ -= controls.turn * kTurn * dt;
	pitch_ = clamp(pitch_ + controls.tilt * kTurn * 0.6f * dt, kLookDown, kLookUp);
	sinceThrow_ += dt;
	sinceJump_ += dt;
	walk(dt, controls);
	if (phase_ == Phase::Playing) {
		if (controls.aim && ballsLeft_) {
			charge_ = aiming_ ? fminf(charge_ + dt / kCharge, 1.0f) : 0.0f;
			aiming_ = true;
		} else if (aiming_) {
			throwBall();
		}
	} else {
		aiming_ = false;
	}
	world_.step(dt);
	takeHits();
	count();
}

void Round::walk(f32 dt, const Controls &controls)
{
	const f32 s = sinf(yaw_), c = cosf(yaw_);
	Vector3 want = Vector3(c, 0.0f, -s) * controls.right + Vector3(-s, 0.0f, -c) * controls.forward;
	const f32 much = length(want);
	want *= much > 1.0f ? kWalk / much : kWalk;

	// The ground under the feet: on a slope the round end touches it beside the middle.
	const Point3 at = world_.position(player_);
	Vector3 v = world_.velocity(player_);
	PhysicsRayHit under;
	const f32 reach = kHalfHeight + kRadius / kSteepest + 0.15f;
	onGround_ = false;
	if (sinceJump_ > 0.2f && world_.rayCast(at, at - Vector3(0.0f, reach, 0.0f), under, player_)) {
		const f32 up = under.normal.getY();
		onGround_ = up > kSteepest && reach * under.fraction < kHalfHeight + kRadius / up + 0.12f;
	}
	if (onGround_) {
		// Along the ground, pressed on it a little; the step's gravity is taken out, or it would creep
		// down every slope.
		const Vector3 n = under.normal;
		v = want - n * dot(want, n) - n * 0.3f + Vector3(0.0f, kGravity * dt, 0.0f);
		if (controls.jump) {
			v.setY(kJump);
			onGround_ = false;
			sinceJump_ = 0.0f;
		}
	} else {
		Vector3 more = want - Vector3(v.getX(), 0.0f, v.getZ());
		const f32 far = length(more), most = kAirPush * dt;
		v += far > most ? more * (most / far) : more;
	}
	world_.setVelocity(player_, v);
}

void Round::throwBall()
{
	aiming_ = false;
	const f32 cp = cosf(pitch_);
	const Vector3 ahead(-sinf(yaw_), 0.0f, -cosf(yaw_));
	const Vector3 look = ahead * cp + Vector3(0.0f, sinf(pitch_), 0.0f);
	// It starts on the line of sight, or it would not go where the cross on the screen is: partly
	// inside the player, whom balls pass through.
	const Point3 eyes = world_.position(player_) + Vector3(0.0f, kEyes, 0.0f);
	const Point3 from = eyes + look * 0.6f;
	PhysicsRayHit hit;
	if (world_.rayCast(eyes, from + look * kBallRadius, hit, player_))
		return;		// right in front of something
	PhysicsBody b = PhysicsBody::sphere(kBallRadius, 15.0f);
	b.position = from;
	b.velocity = look * (kSlowest + (kFastest - kSlowest) * charge_);
	b.friction = 0.6f;
	b.restitution = 0.3f;
	b.linearDamping = 0.1f;
	b.angularDamping = 0.7f;	// or it would roll on and on
	b.node = nodes_.balls[ballsThrown_];
	b.ignores = kPlayerGroup;
	b.user = tag(Thing::Ball);
	const BodyId id = world_.add(b);
	if (id == kNoBody)
		return;
	balls_[ballsThrown_++] = id;
	--ballsLeft_;
	sinceThrow_ = 0.0f;
}

void Round::takeHits()
{
	hitCount_ = 0;
	for (u32 i = 0; i < world_.hitCount() && hitCount_ < sizeof(hits_) / sizeof(hits_[0]); ++i) {
		const PhysicsHit &h = world_.hits()[i];
		Hit &out = hits_[hitCount_];
		out.a = thing(h.a);
		out.b = thing(h.b);
		if (out.a == Thing::None || out.b == Thing::None)
			continue;	// a wall nobody sees, or gone since
		out.position = h.position;
		out.normal = h.normal;
		out.speed = h.speed;
		if (out.a > out.b) {
			const Thing t = out.a;
			out.a = out.b;
			out.b = t;
			out.normal = -h.normal;
		}
		++hitCount_;
	}
}

void Round::count()
{
	if (phase_ != Phase::Playing)
		return;
	bool moving = false;
	for (u32 i = 0; i < crateCount_; ++i) {
		Crate &c = crates_[i];
		moving |= !world_.asleep(c.id);
		if (c.down)
			continue;
		const Site &s = kSite[c.site];
		const Point3 p = world_.position(c.id);
		c.down = p.getY() < top_[c.site] || fabsf(p.getX() - s.x) > s.halfX + kCrateHalf
				 || fabsf(p.getZ() - s.z) > s.halfZ + kCrateHalf;
		if (c.down) {
			++cratesDown_;
			points_ += kCratePoints;
		}
	}
	if (cratesDown_ == crateCount_) {
		phase_ = Phase::Won;
		points_ += kBallPoints * ballsLeft_;
	} else if (ballsLeft_ == 0 && sinceThrow_ > (moving ? 8.0f : 3.0f)) {
		phase_ = Phase::Lost;	// what still falls got its time
	}
	best_ = points_ > best_ ? points_ : best_;
}

} // namespace crates
