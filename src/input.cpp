#include <nucleus/input.hpp>

#include <math.h>

#include <io/pad.h>

namespace nucleus {

namespace {

u32 packButtons(const padData &d)
{
	u32 b = 0;
	if (d.BTN_LEFT)		b |= BtnLeft;
	if (d.BTN_DOWN)		b |= BtnDown;
	if (d.BTN_RIGHT)	b |= BtnRight;
	if (d.BTN_UP)		b |= BtnUp;
	if (d.BTN_START)	b |= BtnStart;
	if (d.BTN_R3)		b |= BtnR3;
	if (d.BTN_L3)		b |= BtnL3;
	if (d.BTN_SELECT)	b |= BtnSelect;
	if (d.BTN_SQUARE)	b |= BtnSquare;
	if (d.BTN_CROSS)	b |= BtnCross;
	if (d.BTN_CIRCLE)	b |= BtnCircle;
	if (d.BTN_TRIANGLE)	b |= BtnTriangle;
	if (d.BTN_R1)		b |= BtnR1;
	if (d.BTN_L1)		b |= BtnL1;
	if (d.BTN_R2)		b |= BtnR2;
	if (d.BTN_L2)		b |= BtnL2;
	return b;
}

// 0..255 with 128 at rest -> [-1, 1]
f32 axis(u8 v)
{
	f32 a = (static_cast<f32>(v) - 128.0f) / 127.0f;
	if (a < -1.0f) a = -1.0f;
	if (a > 1.0f) a = 1.0f;
	return a;
}

} // namespace

Input::~Input()
{
	shutdown();
}

Result Input::init()
{
	if (initialized_)
		return Result::ErrAlreadyInitialized;
	if (ioPadInit(kMaxPads) != 0)
		return Result::ErrPadInit;
	initialized_ = true;
	return Result::Ok;
}

void Input::shutdown()
{
	if (!initialized_)
		return;
	ioPadEnd();
	initialized_ = false;
	for (PadState &p : pads_)
		p = PadState();
}

void Input::update()
{
	if (!initialized_)
		return;

	padInfo info;
	const bool haveInfo = ioPadGetInfo(&info) == 0;

	for (u32 i = 0; i < kMaxPads; ++i) {
		PadState &p = pads_[i];
		p.previous = p.buttons;

		if (!haveInfo || !info.status[i]) {
			p = PadState();
			continue;
		}
		p.connected = true;

		padData data;
		// len == 0: no change since the last read, keep the current state.
		if (ioPadGetData(i, &data) != 0 || data.len <= 0)
			continue;

		p.buttons = packButtons(data);
		p.raw[0] = static_cast<u8>(data.button[PAD_BUTTON_OFFSET_ANALOG_RIGHT_X]);
		p.raw[1] = static_cast<u8>(data.button[PAD_BUTTON_OFFSET_ANALOG_RIGHT_Y]);
		p.raw[2] = static_cast<u8>(data.button[PAD_BUTTON_OFFSET_ANALOG_LEFT_X]);
		p.raw[3] = static_cast<u8>(data.button[PAD_BUTTON_OFFSET_ANALOG_LEFT_Y]);
	}
}

bool Input::connected(u32 pad) const
{
	return pad < kMaxPads && pads_[pad].connected;
}

u32 Input::buttons(u32 pad) const
{
	return pad < kMaxPads ? pads_[pad].buttons : 0;
}

bool Input::held(u32 mask, u32 pad) const
{
	return (buttons(pad) & mask) != 0;
}

bool Input::pressed(u32 mask, u32 pad) const
{
	if (pad >= kMaxPads)
		return false;
	const PadState &p = pads_[pad];
	return (p.buttons & ~p.previous & mask) != 0;
}

bool Input::released(u32 mask, u32 pad) const
{
	if (pad >= kMaxPads)
		return false;
	const PadState &p = pads_[pad];
	return (~p.buttons & p.previous & mask) != 0;
}

Stick Input::leftStick(u32 pad) const
{
	return pad < kMaxPads ? stick(pads_[pad], 2) : Stick();
}

Stick Input::rightStick(u32 pad) const
{
	return pad < kMaxPads ? stick(pads_[pad], 0) : Stick();
}

void Input::setDeadZone(f32 dz)
{
	if (dz < 0.0f) dz = 0.0f;
	if (dz > 0.9f) dz = 0.9f;
	deadZone_ = dz;
}

Stick Input::stick(const PadState &p, u32 xIndex) const
{
	Stick s;
	if (!p.connected)
		return s;

	const f32 x = axis(p.raw[xIndex]);
	const f32 y = -axis(p.raw[xIndex + 1]);	// raw y grows downwards
	const f32 len = sqrtf(x * x + y * y);
	if (len <= deadZone_)
		return s;

	// Rescale so output starts at 0 at the edge of the dead zone and reaches 1 at full deflection.
	f32 scaled = (len - deadZone_) / (1.0f - deadZone_);
	if (scaled > 1.0f) scaled = 1.0f;
	s.x = x / len * scaled;
	s.y = y / len * scaled;
	return s;
}

} // namespace nucleus
