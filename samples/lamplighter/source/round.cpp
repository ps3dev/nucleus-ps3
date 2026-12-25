#include "round.hpp"

#include <math.h>

namespace lamplighter {

namespace {

constexpr f32 kReachLamp = 1.4f;	// from the lamp's foot, for the player
constexpr f32 kGuardLamp = 1.5f;	// for a guard on its round
constexpr f32 kLightTime = 0.6f;	// seconds
constexpr f32 kRest = 34.0f;
constexpr f32 kHeld = 1.6f;

f32 level(const Point3 &a, const Point3 &b)
{
	const Vector3 d = a - b;
	return sqrtf(d.getX() * d.getX() + d.getZ() * d.getZ());
}

} // namespace

void Round::init(const Village &village, PhysicsCharacter &player, Guards &guards)
{
	village_ = &village;
	player_ = &player;
	guards_ = &guards;
	begin();
}

void Round::startOver()
{
	player_->place(village_->start());
	guards_->begin();
	near_ = -1;
	lighting_ = held_ = 0.0f;
	for (u32 i = 0; i < kGuards; ++i)
		rest_[i] = 0.3f * kRest * static_cast<f32>(i + 1);
}

void Round::begin()
{
	for (bool &l : lit_)
		l = false;
	litCount_ = 0;
	tries_ = kTries;
	time_ = 0.0f;
	phase_ = Phase::Playing;
	events_ = Events();
	startOver();
}

void Round::step(const Controls &controls, const BodyId *crates, u32 crateCount, f32 dt)
{
	events_ = Events();
	if (phase_ != Phase::Playing) {
		player_->move(Vector3(0.0f), false, dt);
		for (u32 i = 0; i < kGuards; ++i)
			guards_->stand(i, dt);
		if (phase_ == Phase::Caught && (held_ -= dt) <= 0.0f) {
			phase_ = Phase::Playing;
			startOver();
		}
		return;
	}
	time_ += dt;
	player_->move(controls.velocity, controls.jump, dt);
	guards_->step(*player_, crates, crateCount, dt);
	events_.noticed = guards_->noticed();

	// The nearest dark lamp in reach; holding the button lights it.
	const Point3 feet = player_->feet();
	s32 near = -1;
	f32 nearest = kReachLamp;
	for (u32 i = 0; i < kLamps; ++i) {
		const Point3 lamp = village_->lamp(i);
		const f32 far = level(lamp, feet);
		if (!lit_[i] && far < nearest && fabsf(lamp.getY() - feet.getY()) < 1.2f) {
			nearest = far;
			near = static_cast<s32>(i);
		}
	}
	lighting_ = near >= 0 && near == near_ && controls.light ? lighting_ + dt / kLightTime : 0.0f;
	near_ = near;
	if (lighting_ >= 1.0f) {
		lit_[near] = true;
		++litCount_;
		events_.lit = near;
		near_ = -1;
		lighting_ = 0.0f;
	}

	// A guard on its round puts out a lamp it comes by, now and then.
	for (u32 i = 0; i < kGuards; ++i) {
		rest_[i] -= dt;
		if (rest_[i] > 0.0f || guards_->mood(i) != Guards::Mood::Patrol)
			continue;
		for (u32 k = 0; k < kLamps && events_.out < 0; ++k) {
			const Point3 lamp = village_->lamp(k);
			if (lit_[k] && level(lamp, guards_->body(i).feet()) < kGuardLamp &&
				fabsf(lamp.getY() - guards_->body(i).feet().getY()) < 1.0f) {
				lit_[k] = false;
				--litCount_;
				events_.out = static_cast<s32>(k);
				rest_[i] = kRest;
				guards_->pause(i, 0.8f);
			}
		}
	}

	if (litCount_ == kLamps) {
		phase_ = Phase::Won;
		events_.ended = true;
		if (best_ == 0.0f || time_ < best_)
			best_ = time_;
	} else if (guards_->caught() >= 0) {
		events_.caught = guards_->caught();
		held_ = kHeld;
		phase_ = --tries_ ? Phase::Caught : Phase::Lost;
		events_.ended = !tries_;
	}
}

} // namespace lamplighter
