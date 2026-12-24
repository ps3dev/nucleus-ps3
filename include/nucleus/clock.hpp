/*! \file nucleus/clock.hpp
\brief The frame clock.
*/

#ifndef NUCLEUS_CLOCK_HPP
#define NUCLEUS_CLOCK_HPP

#include <ppu-types.h>

namespace nucleus {

/*! \brief Frame clock on the PPU timebase (79.8 MHz on retail consoles).

Application has one (Application::clock()) and ticks it every frame.
*/
class Clock {
public:
	/*! \brief The longest frame delta tick() reports, in seconds.

	Protects the simulation after a stall (XMB overlay, debugger break).
	*/
	static constexpr f32 kMaxDelta = 0.25f;

	/*! \brief Starts the clock, as reset(). */
	Clock();

	/*! \brief Starts a new frame.

	\return The seconds since the previous tick, clamped to kMaxDelta.
	*/
	f32 tick();

	/*! \brief Returns what the last tick() returned: the frame's length in seconds. */
	f32 delta() const { return delta_; }
	/*! \brief Returns the seconds since construction or reset(): the sum of the deltas. */
	f64 elapsed() const { return elapsed_; }
	/*! \brief Returns how often tick() was called since construction or reset(). */
	u64 frameCount() const { return frames_; }

	/*! \brief Starts over: elapsed time and frame count become 0. */
	void reset();

	/*! \brief Reads the raw timebase, for profiling sections of a frame.

	\return The timebase's ticks; toSeconds() converts a difference of two.
	*/
	static u64 now();

	/*! \brief Converts timebase ticks to seconds.

	\param ticks A number of ticks, such as the difference of two now() calls.
	\return The time in seconds.
	*/
	static f64 toSeconds(u64 ticks);

private:
	u64 last_;
	f32 delta_;
	f64 elapsed_;
	u64 frames_;
};

} // namespace nucleus

#endif
