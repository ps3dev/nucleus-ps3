/*! \file nucleus/input.hpp
\brief Game controllers.
*/

#ifndef NUCLEUS_INPUT_HPP
#define NUCLEUS_INPUT_HPP

#include <ppu-types.h>

#include <nucleus/result.hpp>

namespace nucleus {

/*! \brief The digital buttons, as bits of a mask. */
enum Button : u32 {
	BtnLeft		= 1u << 0,	/*!< \brief D-pad left. */
	BtnDown		= 1u << 1,	/*!< \brief D-pad down. */
	BtnRight	= 1u << 2,	/*!< \brief D-pad right. */
	BtnUp		= 1u << 3,	/*!< \brief D-pad up. */
	BtnStart	= 1u << 4,	/*!< \brief Start. */
	BtnR3		= 1u << 5,	/*!< \brief Right stick pressed. */
	BtnL3		= 1u << 6,	/*!< \brief Left stick pressed. */
	BtnSelect	= 1u << 7,	/*!< \brief Select. */
	BtnSquare	= 1u << 8,	/*!< \brief Square. */
	BtnCross	= 1u << 9,	/*!< \brief Cross. */
	BtnCircle	= 1u << 10,	/*!< \brief Circle. */
	BtnTriangle	= 1u << 11,	/*!< \brief Triangle. */
	BtnR1		= 1u << 12,	/*!< \brief Right shoulder button. */
	BtnL1		= 1u << 13,	/*!< \brief Left shoulder button. */
	BtnR2		= 1u << 14,	/*!< \brief Right trigger. */
	BtnL2		= 1u << 15,	/*!< \brief Left trigger. */
};

/*! \brief A stick's deflection in [-1, 1], with the dead zone applied. */
struct Stick {
	f32 x = 0.0f;	/*!< \brief Positive to the right. */
	f32 y = 0.0f;	/*!< \brief Positive up. */
};

/*! \brief The game controllers' state, polled once per frame.

The state of the frame before is kept, so button edges (pressed or released in this frame) are
available. Application has one (Application::input()) and updates it.

Every query takes the controller's index, 0 to kMaxPads - 1; for one that is not connected, no
button is down and the sticks are centred.
*/
class Input {
public:
	static constexpr u32 kMaxPads = 7;	/*!< \brief Controllers polled at most. */

	/*! \brief Creates an empty object. */
	Input() = default;
	/*! \brief Closes the pads, as shutdown(). */
	~Input();

	Input(const Input &) = delete;				/*!< \brief Not copyable. */
	Input &operator=(const Input &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Opens the pad library.

	\return Result::Ok, ErrAlreadyInitialized or ErrPadInit.
	*/
	Result init();

	/*! \brief Closes the pad library. */
	void shutdown();

	/*! \brief Polls the controllers; call it once per frame, before the game reads input. */
	void update();

	/*! \brief Whether a controller is connected.

	\param pad The controller's index.
	\return True when it is.
	*/
	bool connected(u32 pad = 0) const;

	/*! \brief The buttons that are down.

	\param pad The controller's index.
	\return A mask of \ref Button bits.
	*/
	u32 buttons(u32 pad = 0) const;

	/*! \brief Whether any of some buttons is down.

	\param buttonMask One or more \ref Button bits.
	\param pad The controller's index.
	\return True while one of them is down.
	*/
	bool held(u32 buttonMask, u32 pad = 0) const;

	/*! \brief Whether any of some buttons went down in this frame.

	\param buttonMask One or more \ref Button bits.
	\param pad The controller's index.
	\return True in the frame one of them went down.
	*/
	bool pressed(u32 buttonMask, u32 pad = 0) const;

	/*! \brief Whether any of some buttons went up in this frame.

	\param buttonMask One or more \ref Button bits.
	\param pad The controller's index.
	\return True in the frame one of them went up.
	*/
	bool released(u32 buttonMask, u32 pad = 0) const;

	/*! \brief The left stick's deflection.

	\param pad The controller's index.
	\return The deflection, 0 within the dead zone.
	*/
	Stick leftStick(u32 pad = 0) const;

	/*! \brief The right stick's deflection.

	\param pad The controller's index.
	\return The deflection, 0 within the dead zone.
	*/
	Stick rightStick(u32 pad = 0) const;

	/*! \brief Sets the sticks' radial dead zone.

	\param deadZone A fraction of full deflection, 0 to 0.9 (default 0.2).
	*/
	void setDeadZone(f32 deadZone);

	/*! \brief Returns the sticks' dead zone, as a fraction of full deflection. */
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
