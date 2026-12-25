#include "autopilot.hpp"

#include <math.h>

namespace crates {

namespace {

constexpr f32 kNear = 11.0f;	// throws from here
constexpr f32 kGravity = 9.81f;

f32 clamp(f32 v) { return v < -1.0f ? -1.0f : v > 1.0f ? 1.0f : v; }

} // namespace

Controls Autopilot::play(const Round &round, f32 dt)
{
	Controls c;
	if (round.phase() != Phase::Playing)
		return c;
	const Point3 me = round.playerPosition();

	// The nearest crate that still stands.
	Point3 target(0.0f);
	f32 far = 1e9f;
	for (u32 i = 0; i < round.crateCount(); ++i) {
		if (round.crateDown(i))
			continue;
		const Point3 p = round.cratePosition(i);
		const f32 px = p.getX() - me.getX(), pz = p.getZ() - me.getZ(), d = sqrtf(px * px + pz * pz);
		if (d < far) {
			target = p;
			far = d;
		}
	}
	if (far == 1e9f)
		return c;
	const f32 dx = target.getX() - me.getX(), dz = target.getZ() - me.getZ();
	const f32 up = target.getY() - (me.getY() + kEyes);

	f32 turn = atan2f(-dx, -dz) - round.yaw();
	turn -= 2.0f * kPi * floorf(turn / (2.0f * kPi) + 0.5f);
	c.turn = clamp(-turn * 5.0f);
	// The flatter way to throw there at full strength.
	const f32 v2 = kFastest * kFastest;
	const f32 root = v2 * v2 - kGravity * (kGravity * far * far + 2.0f * up * v2);
	const f32 pitch = root > 0.0f ? atan2f(v2 - sqrtf(root), kGravity * far) : 0.7f;
	c.tilt = clamp((pitch - round.pitch()) * 8.0f);

	wait_ -= dt;
	if (far > kNear) {
		c.forward = fabsf(turn) < 0.5f ? 1.0f : 0.0f;
		const f32 mx = me.getX() - last_.getX(), mz = me.getZ() - last_.getZ();
		sinceMoved_ = mx * mx + mz * mz > 0.0004f || c.forward == 0.0f ? 0.0f : sinceMoved_ + dt;
		if (sinceMoved_ > 0.5f) {
			aside_ = 1.0f;
			sinceMoved_ = 0.0f;
		}
		if (aside_ > 0.0f) {
			aside_ -= dt;
			c.right = 1.0f;
			c.forward = 0.2f;
			c.jump = true;
		}
		wait_ = wait_ < 0.4f ? 0.4f : wait_;
	} else if (wait_ <= 0.0f && round.ballsLeft()) {
		c.aim = round.charge() < 1.0f || !round.aiming() || fabsf(turn) > 0.02f || fabsf(pitch - round.pitch()) > 0.02f;
		if (!c.aim)
			wait_ = 2.0f;	// the crates come to rest
	}
	last_ = me;
	return c;
}

} // namespace crates
