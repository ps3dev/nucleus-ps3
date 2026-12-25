#include <nucleus/physics/character.hpp>

#include <math.h>

namespace nucleus {
namespace {

constexpr f32 kRise = 0.4f;			// of the way to its height over the ground, a step
constexpr f32 kSkin = 0.03f;		// so near the ground it stands on it
constexpr f32 kNoLook = 0.1f;		// seconds after a jump
constexpr f32 kFeel = 0.25f;		// seconds after something touched it
constexpr f32 kWall = 0.2f;			// a normal's y: steeper is no ground at all

Vector3 flat(const Vector3 &v) { return Vector3(v.getX(), 0.0f, v.getZ()); }

// v, no longer than most
Vector3 limit(const Vector3 &v, f32 most)
{
	const f32 l = length(v);
	return l > most ? v * (most / l) : v;
}

} // namespace

Result PhysicsCharacter::init(PhysicsWorld &world, const CharacterConfig &config, const Point3 &feet)
{
	if (world_)
		return Result::ErrAlreadyInitialized;
	if (!world.valid() || config.radius <= 0.0f || config.stepHeight < 0.0f || config.mass <= 0.0f ||
		config.height <= config.stepHeight + 2.0f * config.radius)
		return Result::ErrInvalidArgument;
	config_ = config;
	PhysicsBody b = PhysicsBody::capsule(config.radius, 0.5f * (config.height - config.stepHeight) - config.radius, config.mass);
	b.position = feet + Vector3(0.0f, centreHeight(), 0.0f);
	b.upright = true;
	b.friction = 0.0f;		// move() stops it
	b.groups = config.groups;
	b.ignores = config.ignores;
	b.node = config.node;
	b.user = config.user;
	body_ = world.add(b);
	if (body_ == kNoBody)
		return Result::ErrOutOfMemory;
	world_ = &world;
	place(feet);
	return Result::Ok;
}

void PhysicsCharacter::release()
{
	if (world_)
		world_->remove(body_);
	world_ = nullptr;
	body_ = ground_ = kNoBody;
	onGround_ = false;
}

Point3 PhysicsCharacter::feet() const
{
	return world_ ? world_->position(body_) - Vector3(0.0f, centreHeight(), 0.0f) : Point3(0.0f);
}

void PhysicsCharacter::place(const Point3 &feet)
{
	if (!world_)
		return;
	world_->setTransform(body_, feet + Vector3(0.0f, centreHeight(), 0.0f), Quat::identity());
	world_->setVelocity(body_, Vector3(0.0f));
	walk_ = given_[0] = given_[1] = Vector3(0.0f);
	flying_ = rising_ = landed_ = feeling_ = 0.0f;
	onGround_ = jumped_ = false;
}

void PhysicsCharacter::launch(const Vector3 &velocity)
{
	if (!world_)
		return;
	world_->applyImpulse(body_, velocity * config_.mass);
	onGround_ = false;
	jumped_ = true;			// or it could jump off the air
	rising_ = kNoLook;
}

// The ground from the capsule's lower end to down below the feet: under the middle, or if there is
// none, where the capsule's edge is over some.
bool PhysicsCharacter::findGround(const Point3 &feet, f32 down, PhysicsRayHit &hit) const
{
	const f32 up = config_.stepHeight + config_.radius;		// the middle of the capsule's round end
	const Vector3 way(0.0f, -(up + down), 0.0f);
	const Point3 from = feet + Vector3(0.0f, up, 0.0f);
	if (world_->rayCast(from, from + way, hit, body_, config_.ignores) && hit.normal.getY() > kWall)
		return true;
	bool found = false;
	f32 nearest = 1.0f;
	for (u32 i = 0; i < 4; ++i) {
		const f32 r = 0.7f * config_.radius, side = i & 1 ? r : -r;
		const Vector3 off = i & 2 ? Vector3(side, 0.0f, 0.0f) : Vector3(0.0f, 0.0f, side);
		PhysicsRayHit h;
		// flat ground only: beside a slope the middle would have found it
		if (world_->rayCast(from + off, from + off + way, h, body_, config_.ignores) && h.normal.getY() > 0.95f && h.fraction < nearest) {
			nearest = h.fraction;
			hit = h;
			found = true;
		}
	}
	return found;
}

// The capsule's round end would ride up on ledges higher than a step: what is walked against them
// is taken off. Things that move are pushed instead.
void PhysicsCharacter::stopAtLedges(const Point3 &feet, f32 dt)
{
	const f32 speed = length(walk_);
	if (speed < 0.01f)
		return;
	const Vector3 ahead = walk_ * (1.0f / speed), beside(ahead.getZ(), 0.0f, -ahead.getX());
	const Vector3 way = ahead * (config_.radius + speed * dt + 0.1f);
	const f32 high = config_.stepHeight + kSkin;
	for (s32 i = -1; i <= 1; ++i) {
		const Point3 from = feet + beside * (0.7f * config_.radius * static_cast<f32>(i)) + Vector3(0.0f, high, 0.0f);
		PhysicsRayHit hit, floor;
		if (!world_->rayCast(from, from + way, hit, body_, config_.ignores) || hit.normal.getY() > kWall || world_->mass(hit.body) > 0.0f)
			continue;
		// The next of some stairs is no ledge: seen from the step before it, it is low enough.
		const Point3 before = hit.position + hit.normal * 0.03f;
		if (world_->rayCast(before, before - Vector3(0.0f, high, 0.0f), floor, body_, config_.ignores)) {
			const f32 up = high * (1.0f - floor.fraction);
			PhysicsRayHit h;
			if (up > kSkin && !world_->rayCast(from + Vector3(0.0f, up, 0.0f), from + way + Vector3(0.0f, up, 0.0f), h, body_, config_.ignores))
				continue;
		}
		const Vector3 n = flat(hit.normal);
		const f32 room = dot(feet - hit.position, n) - config_.radius, into = -dot(walk_, n) - fmaxf(room, 0.0f) / dt;
		if (into > 0.0f)
			walk_ += n * into;
	}
}

void PhysicsCharacter::move(const Vector3 &velocity, bool jump, f32 dt)
{
	if (!world_ || dt <= 0.0f)
		return;
	const f32 g = -world_->gravity().getY() * dt;		// a step's
	const u32 behind = world_->stats().behind;
	const Vector3 want = flat(velocity);
	Vector3 v = world_->velocity(body_);
	Point3 at = feet();
	// On the SPUs steps are under way: where it will be when this one begins, unless something stops it.
	for (u32 i = 0; i < behind && i < 2; ++i) {
		if (onGround_)
			at += given_[i] * dt;
		else
			at += (v - Vector3(0.0f, g * static_cast<f32>(i + 1), 0.0f)) * dt;
	}
	f32 falling = -v.getY();
	if (!onGround_)
		falling += g * static_cast<f32>(behind);

	// Untouched it moves exactly as it was told.
	const Vector3 differs = v - given_[behind < 1 ? 0 : 1];
	feeling_ = onGround_ && dot(differs, differs) > 1e-4f ? kFeel : feeling_ - dt;

	const bool stood = onGround_;
	const f32 steepest = cosf(config_.steepest);
	onGround_ = false;
	landed_ = 0.0f;
	flying_ += dt;
	rising_ -= dt;

	// Who stood follows the ground down a step; who falls stands once the feet reach it.
	PhysicsRayHit hit;
	const f32 down = stood ? config_.stepHeight + kSkin + fmaxf(at.getY() - groundY_, 0.0f) : kSkin + fmaxf(falling + g, 0.0f) * dt;
	if (rising_ <= 0.0f && (stood || falling > -0.5f) && findGround(at, down, hit)) {
		const Vector3 n = hit.normal;
		const Point3 middle = world_->position(hit.body);
		const Vector3 carried = world_->velocity(hit.body) + cross(world_->angularVelocity(hit.body), hit.position - middle);
		const f32 gap = at.getY() - hit.position.getY();	// what is left to the ground; below 0: in it

		if (!stood) {
			landed_ = fmaxf(falling + carried.getY(), 0.0f);
			walk_ = flat(v - carried);
		}
		if (n.getY() >= steepest) {
			onGround_ = true;
			jumped_ = false;
			flying_ = 0.0f;
			ground_ = hit.body;
			normal_ = n;
			walk_ += limit(want - walk_, config_.acceleration * dt);
			if (feeling_ > 0.0f)
				stopAtLedges(at, dt);
		} else {
			// Down along it, steered across it only.
			const f32 lean = length(flat(n));
			const Vector3 slope = flat(n) * (1.0f / fmaxf(lean, 1e-3f)), more = want - walk_;
			walk_ += slope * (g * n.getY() * lean) + limit(more - slope * dot(more, slope), config_.airAcceleration * dt);
		}
		Vector3 go = carried + walk_;
		go.setY(carried.getY() - dot(walk_, n) / n.getY() - gap * kRise / dt);
		groundY_ = hit.position.getY() + carried.getY() * dt;
		// Its weight on what it stands on: they do not touch.
		const f32 mass = world_->mass(hit.body);
		if (mass > 0.0f)
			world_->applyImpulse(hit.body, Vector3(0.0f, -config_.mass * g, 0.0f), hit.position);
		if (onGround_ && jump) {
			go.setY(fmaxf(carried.getY(), 0.0f) + config_.jumpSpeed);
			onGround_ = false;
			jumped_ = true;
			rising_ = kNoLook;
			world_->setVelocity(body_, go);
		} else {
			world_->setVelocity(body_, go + Vector3(0.0f, g, 0.0f));	// the step's gravity is taken out
		}
		given_[1] = given_[0];
		given_[0] = go;
		return;
	}

	// In the air. Pushes only: the velocity known may be a step old, and to set it would undo what
	// gravity did since.
	Vector3 push = limit(want - flat(v), config_.airAcceleration * dt);
	if (jump && !jumped_ && flying_ <= config_.lateJump) {
		push.setY(config_.jumpSpeed + fmaxf(falling, 0.0f));
		jumped_ = true;
		rising_ = kNoLook;
	}
	if (dot(push, push) > 0.0f)
		world_->applyImpulse(body_, push * config_.mass);
}

} // namespace nucleus
