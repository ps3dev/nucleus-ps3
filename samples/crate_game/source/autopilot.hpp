// Plays the game by itself (--demo), through the same Controls as the pad: to watch, and for tests.
#pragma once

#include "round.hpp"

namespace crates {

class Autopilot {
public:
	// What to do in the next step.
	Controls play(const Round &round, f32 dt);

private:
	Point3 last_ = Point3(0.0f);
	f32 sinceMoved_ = 0.0f;		// how long it has been stuck on its way
	f32 aside_ = 0.0f;			// walks around something for so long
	f32 wait_ = 0.0f;			// after a throw
};

} // namespace crates
