// Plays the game by itself, for --demo and the tests: goes to the next dark lamp and lights it, and
// runs from a guard that is after it.
#pragma once

#include "paths.hpp"
#include "round.hpp"

namespace lamplighter {

class Pilot {
public:
	void init(const Village &village);
	void begin();
	Round::Controls step(const Round &round, const PhysicsCharacter &player, const Guards &guards, f32 dt);

private:
	const Village *village_ = nullptr;
	Paths paths_;
	Paths::Way way_;
	u32 corner_ = 0;
	s32 lamp_ = -1;		// where it is going
	bool flees_ = false;
	f32 again_ = 0.0f;	// seconds until it thinks again
	f32 stuck_ = 0.0f;
};

} // namespace lamplighter
