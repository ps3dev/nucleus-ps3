// The three guards: each walks its round, looks for the player, chases them, and gives up when it has
// lost them for a while. Nothing here draws or makes a sound: main.cpp asks what happened.
#pragma once

#include <nucleus/physics/character.hpp>
#include <nucleus/physics/physics_world.hpp>

#include "paths.hpp"

namespace lamplighter {

constexpr u32 kGuards = 3;

class Guards {
public:
	static constexpr u32 kStops = 8;	// of a round, at most
	enum class Mood : u8 { Patrol, Chase, Search };

	// nodes: one for each, to follow its body. who: the characters' size and groups.
	Result init(PhysicsWorld &world, const Village &village, const CharacterConfig &who, SceneNode *const *nodes);
	void release();
	void begin();	// everyone to the start of their round

	// Before each PhysicsWorld::step. crates: what to walk around.
	void step(const PhysicsCharacter &player, const BodyId *crates, u32 crateCount, f32 dt);

	void pause(u32 i, f32 seconds) { guards_[i].wait = seconds; }	// on its round
	void put(u32 i, const Point3 &feet) { guards_[i].body.place(feet); }
	void stand(u32 i, f32 dt);	// instead of step(): the guard only stands

	const PhysicsCharacter &body(u32 i) const { return guards_[i].body; }
	const Vector3 &velocity(u32 i) const { return guards_[i].velocity; }
	Mood mood(u32 i) const { return guards_[i].mood; }
	f32 suspicion(u32 i) const { return guards_[i].suspicion; }	// 0 to 1: at 1 it is sure
	Vector3 looking(u32 i) const { return guards_[i].looking; }
	// Of the last step:
	s32 noticed() const { return noticed_; }	// who began a chase, -1: nobody
	s32 caught() const { return caught_; }		// who caught the player, -1: nobody
	u32 looked() const { return looked_; }		// cells its path finding took up

private:
	struct Guard {
		PhysicsCharacter body;
		Mood mood = Mood::Patrol;
		Vector3 velocity = Vector3(0.0f);
		Vector3 looking = Vector3(0.0f, 0.0f, 1.0f);
		Point3 lastSeen = Point3(0.0f);
		Paths::Way way;
		u32 corner = 0;
		u32 stop = 0;			// of its round
		f32 suspicion = 0.0f;
		f32 unseen = 0.0f;		// seconds since it saw the player
		f32 again = 0.0f;		// seconds until it may look for a way again
		f32 wait = 0.0f;		// stands so many seconds more
		f32 stuck = 0.0f;		// seconds without getting on
		bool planned = false;
	};
	bool sees(const Guard &g, const PhysicsCharacter &player) const;
	void walk(Guard &g, const Point3 &goal, f32 speed, f32 dt);

	PhysicsWorld *world_ = nullptr;
	u8 people_ = 0;		// the groups nobody hides behind
	Paths paths_;
	Guard guards_[kGuards];
	Point3 stops_[kGuards][kStops];		// where their feet are to go
	const BodyId *crates_ = nullptr;
	u32 crateCount_ = 0;
	s32 noticed_ = -1, caught_ = -1;
	u32 looked_ = 0;
	bool searched_ = false;		// one search a step
};

} // namespace lamplighter
