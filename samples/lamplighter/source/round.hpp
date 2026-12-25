// The game's rules: which lamps burn, who lights them and puts them out, the tries, winning and
// losing. Moves the player and the guards; nothing here draws or makes a sound.
#pragma once

#include "guards.hpp"
#include "village.hpp"

namespace lamplighter {

constexpr u32 kTries = 3;

class Round {
public:
	enum class Phase : u8 {
		Playing,
		Caught,		// nobody moves for a moment
		Won,
		Lost,
	};
	// What the player does in a step.
	struct Controls {
		Vector3 velocity = Vector3(0.0f);	// m/s
		bool jump = false;
		bool light = false;		// held down
	};
	// What happened in the last step; -1: nothing.
	struct Events {
		s32 lit = -1;		// a lamp
		s32 out = -1;
		s32 noticed = -1;	// a guard
		s32 caught = -1;
		bool ended = false;	// won or lost
	};

	void init(const Village &village, PhysicsCharacter &player, Guards &guards);
	void begin();	// a new game

	// Before PhysicsWorld::step.
	void step(const Controls &controls, const BodyId *crates, u32 crateCount, f32 dt);

	Phase phase() const { return phase_; }
	const Events &events() const { return events_; }
	bool lit(u32 lamp) const { return lit_[lamp]; }
	u32 litCount() const { return litCount_; }
	u32 tries() const { return tries_; }	// left, the one being played with
	f32 time() const { return time_; }		// seconds played
	f32 best() const { return best_; }		// of the won games, 0: none yet
	s32 near() const { return near_; }		// the dark lamp the player could light, -1: none
	f32 lighting() const { return lighting_; }	// how far that is done, 0 to 1

private:
	void startOver();

	const Village *village_ = nullptr;
	PhysicsCharacter *player_ = nullptr;
	Guards *guards_ = nullptr;
	bool lit_[kLamps] = {};
	u32 litCount_ = 0;
	u32 tries_ = kTries;
	Phase phase_ = Phase::Playing;
	Events events_;
	f32 time_ = 0.0f, best_ = 0.0f;
	f32 held_ = 0.0f;				// seconds until a caught player starts over
	f32 rest_[kGuards] = {};		// seconds until a guard puts out another lamp
	s32 near_ = -1;
	f32 lighting_ = 0.0f;
};

} // namespace lamplighter
