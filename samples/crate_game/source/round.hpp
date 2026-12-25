// The game's rules and physics, without picture and sound: the player walks and throws balls, the
// crates count once they are off their platform. main.cpp shows it.
#pragma once

#include <nucleus/physics/character.hpp>
#include <nucleus/physics/physics_world.hpp>

#include "landscape.hpp"

namespace crates {

constexpr u32 kMaxCrates = 104;
constexpr u32 kMaxBalls = 36;
constexpr f32 kCrateHalf = 0.4f;
constexpr f32 kBallRadius = 0.25f;
constexpr f32 kMiddle = 0.9f;		// the player's, above the feet
constexpr f32 kEyes = 0.75f;		// above that
constexpr f32 kSlowest = 12.0f;		// a ball's speed, thrown at once or after kCharge seconds
constexpr f32 kFastest = 27.0f;
constexpr f32 kCharge = 0.8f;

// What the player wants in a step; the autopilot gives the same.
struct Controls {
	f32 right = 0.0f, forward = 0.0f;	// -1 to 1
	f32 turn = 0.0f, tilt = 0.0f;		// -1 to 1: to the right, up
	bool aim = false;					// held: the throw gets stronger; let go: thrown
	bool jump = false;
};

enum class Thing : u8 { None, Ground, Platform, Crate, Ball, Player };

// Two things that met.
struct Hit {
	Thing a, b;			// a: the one of them that comes first in Thing
	Point3 position;
	Vector3 normal;		// from a to b
	f32 speed;
};

enum class Phase : u8 { Playing, Won, Lost };

class Round {
public:
	// Nodes that follow the bodies: kMaxCrates and kMaxBalls of them, and the player's, which is
	// playerNodeHeight() above the feet.
	struct Nodes {
		SceneNode **crates;
		SceneNode **balls;
		SceneNode *player;
	};

	// jobs: a queue of its own; nullptr: on the PPU. The field must outlive the round.
	Result init(const HeightField &field, SpuJobs *jobs, const Nodes &nodes);
	void release() { world_.release(); }

	// Builds the stacks anew: after a win with fewer balls and the points kept, else from the
	// beginning.
	bool start();
	void step(f32 dt, const Controls &controls);

	PhysicsWorld &world() { return world_; }
	const PhysicsWorld &world() const { return world_; }
	Phase phase() const { return phase_; }
	u32 number() const { return number_; }
	u32 points() const { return points_; }
	u32 best() const { return best_; }
	u32 ballsLeft() const { return ballsLeft_; }
	u32 ballsThrown() const { return ballsThrown_; }
	u32 crateCount() const { return crateCount_; }
	u32 cratesDown() const { return cratesDown_; }
	bool crateDown(u32 i) const { return crates_[i].down; }
	u32 crateSite(u32 i) const { return crates_[i].site; }
	Point3 cratePosition(u32 i) const { return world_.position(crates_[i].id); }
	Point3 ballPosition(u32 i) const { return world_.position(balls_[i]); }	// i < ballsThrown()
	f32 playerNodeHeight() const { return player_.centreHeight(); }
	Point3 playerPosition() const { return player_.feet() + Vector3(0.0f, kMiddle, 0.0f); }
	bool onGround() const { return player_.onGround(); }
	f32 yaw() const { return yaw_; }
	f32 pitch() const { return pitch_; }
	f32 charge() const { return charge_; }		// 0 to 1
	bool aiming() const { return aiming_; }
	f32 platformTop(u32 site) const { return top_[site]; }

	// Of the last step.
	const Hit *hits() const { return hits_; }
	u32 hitCount() const { return hitCount_; }

private:
	struct Crate {
		BodyId id = kNoBody;
		u8 site = 0;
		bool down = false;
	};

	bool addCrate(u32 site, f32 x, u32 level, f32 z);
	bool addStack(u32 site);
	void walk(f32 dt, const Controls &controls);
	void throwBall();
	void takeHits();
	void count();
	Thing thing(BodyId id) const { return static_cast<Thing>(reinterpret_cast<uintptr_t>(world_.user(id))); }

	const HeightField *field_ = nullptr;
	Nodes nodes_ = {};
	PhysicsWorld world_;
	PhysicsCharacter player_;
	BodyId balls_[kMaxBalls] = {};
	Crate crates_[kMaxCrates];
	f32 top_[kSites] = {};
	Hit hits_[2 * PhysicsWorld::kMaxHits];
	u32 hitCount_ = 0;
	u32 crateCount_ = 0, cratesDown_ = 0;
	u32 ballsLeft_ = 0, ballsThrown_ = 0;
	u32 number_ = 0, points_ = 0, best_ = 0;
	Phase phase_ = Phase::Lost;
	f32 yaw_ = 0.0f, pitch_ = 0.0f, charge_ = 0.0f;
	f32 sinceThrow_ = 0.0f;
	bool aiming_ = false;
};

} // namespace crates
