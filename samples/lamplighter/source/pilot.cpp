#include "pilot.hpp"

#include <math.h>

namespace lamplighter {

namespace {

constexpr f32 kRun = 4.5f;

f32 level(const Point3 &a, const Point3 &b)
{
	const Vector3 d = a - b;
	return sqrtf(d.getX() * d.getX() + d.getZ() * d.getZ());
}

} // namespace

void Pilot::init(const Village &village)
{
	village_ = &village;
	paths_.build(village);
	begin();
}

void Pilot::begin()
{
	lamp_ = -1;
	flees_ = false;
	again_ = stuck_ = 0.0f;
	way_.count = corner_ = 0;
}

Round::Controls Pilot::step(const Round &round, const PhysicsCharacter &player, const Guards &guards, f32 dt)
{
	Round::Controls c;
	const Point3 feet = player.feet();
	bool chased = false;
	f32 nearest = 1e9f;
	for (u32 i = 0; i < kGuards; ++i) {
		const f32 far = level(guards.body(i).feet(), feet);
		if (guards.mood(i) == Guards::Mood::Chase && far < 9.0f)
			chased = true;
		nearest = fminf(nearest, far);
	}
	again_ -= dt;
	if (again_ <= 0.0f || chased != flees_ || (!flees_ && (lamp_ < 0 || round.lit(static_cast<u32>(lamp_))))) {
		flees_ = chased;
		again_ = flees_ ? 1.5f : 2.0f;
		paths_.clearObstacles();
		for (u32 i = 0; i < kGuards; ++i)
			paths_.addObstacle(guards.body(i).feet(), 2.5f);
		// The nearest dark lamp no guard is about, or, chased, any lamp far from them.
		f32 best = 1e9f;
		lamp_ = -1;
		for (u32 i = 0; i < kLamps; ++i) {
			if (!flees_ && round.lit(i))
				continue;
			const Point3 lamp = village_->lamp(i);
			f32 cost = level(lamp, feet);
			for (u32 k = 0; k < kGuards; ++k) {
				const f32 far = level(lamp, guards.body(k).feet());
				cost += flees_ ? -1.5f * fminf(far, 20.0f) : 2.0f * fmaxf(8.0f - far, 0.0f);
			}
			if (cost < best) {
				best = cost;
				lamp_ = static_cast<s32>(i);
			}
		}
		corner_ = 0;
		if (lamp_ >= 0)
			paths_.find(feet, village_->lamp(static_cast<u32>(lamp_)), way_);
	}
	if (round.near() >= 0 && (!flees_ || nearest > 5.0f)) {	// stands still to light it
		c.light = true;
		return c;
	}
	while (corner_ + 1 < way_.count && level(way_.corners[corner_], feet) < 0.35f)
		++corner_;
	if (corner_ >= way_.count)
		return c;
	const Vector3 d = way_.corners[corner_] - feet;
	const f32 far = sqrtf(d.getX() * d.getX() + d.getZ() * d.getZ());
	if (far > 0.1f)
		c.velocity = Vector3(d.getX(), 0.0f, d.getZ()) * (kRun / far);
	stuck_ = far > 0.4f && length(player.velocity()) < 1.0f ? stuck_ + dt : 0.0f;
	if (stuck_ > 0.4f) {	// something in the way: over it
		c.jump = true;
		stuck_ = again_ = 0.0f;
	}
	return c;
}

} // namespace lamplighter
