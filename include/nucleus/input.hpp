#ifndef NUCLEUS_INPUT_HPP
#define NUCLEUS_INPUT_HPP

#include <ppu-types.h>

#include <nucleus/result.hpp>

namespace nucleus {

// Digital buttons as a bit mask.
enum Button : u32 {
	BtnLeft		= 1u << 0,
	BtnDown		= 1u << 1,
	BtnRight	= 1u << 2,
	BtnUp		= 1u << 3,
	BtnStart	= 1u << 4,
	BtnR3		= 1u << 5,
	BtnL3		= 1u << 6,
	BtnSelect	= 1u << 7,
	BtnSquare	= 1u << 8,
	BtnCross	= 1u << 9,
	BtnCircle	= 1u << 10,
	BtnTriangle	= 1u << 11,
	BtnR1		= 1u << 12,
	BtnL1		= 1u << 13,
	BtnR2		= 1u << 14,
	BtnL2		= 1u << 15,
};

// Stick deflection in [-1, 1], dead zone applied. +x right, +y up.
struct Stick {
	f32 x = 0.0f;
	f32 y = 0.0f;
};

// Polls up to kMaxPads controllers once per frame and keeps the previous state,
// so button edges (pressed / released this frame) are available.
class Input {
public:
	static constexpr u32 kMaxPads = 7;

	Input() = default;
	~Input();

	Input(const Input &) = delete;
	Input &operator=(const Input &) = delete;

	Result init();
	void shutdown();

	// Call once per frame, before the game reads input.
	void update();

	bool connected(u32 pad = 0) const;

	u32 buttons(u32 pad = 0) const;
	bool held(u32 buttonMask, u32 pad = 0) const;		// any of the buttons is down
	bool pressed(u32 buttonMask, u32 pad = 0) const;	// went down this frame
	bool released(u32 buttonMask, u32 pad = 0) const;	// went up this frame

	Stick leftStick(u32 pad = 0) const;
	Stick rightStick(u32 pad = 0) const;

	// Radial dead zone as a fraction of full deflection, 0 .. 0.9 (default 0.2).
	void setDeadZone(f32 deadZone);
	f32 deadZone() const { return deadZone_; }

private:
	struct PadState {
		bool connected = false;
		u32 buttons = 0;
		u32 previous = 0;
		u8 raw[4] = { 128, 128, 128, 128 };	// right x, right y, left x, left y
	};

	Stick stick(const PadState &p, u32 xIndex) const;

	PadState pads_[kMaxPads];
	f32 deadZone_ = 0.2f;
	bool initialized_ = false;
};

} // namespace nucleus

#endif
