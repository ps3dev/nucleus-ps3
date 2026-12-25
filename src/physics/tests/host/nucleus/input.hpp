// Stand-in for the engine's, for the tests on the PC: a right stick set by the test.
#ifndef NUCLEUS_INPUT_HPP
#define NUCLEUS_INPUT_HPP

#include <ppu-types.h>

namespace nucleus {

struct Stick {
	f32 x = 0.0f, y = 0.0f;
};

class Input {
public:
	Stick rightStick(u32 = 0) const { return right; }
	Stick right;
};

} // namespace nucleus

#endif
