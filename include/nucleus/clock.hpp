#ifndef NUCLEUS_CLOCK_HPP
#define NUCLEUS_CLOCK_HPP

#include <ppu-types.h>

namespace nucleus {

// Frame clock on the PPU timebase (79.8 MHz on retail consoles).
class Clock {
public:
	// Longest frame delta tick() reports; protects the simulation after a stall
	// (XMB overlay, debugger break).
	static constexpr f32 kMaxDelta = 0.25f;

	Clock();

	// Starts a new frame; returns the seconds since the previous tick (clamped to kMaxDelta).
	f32 tick();

	f32 delta() const { return delta_; }
	f64 elapsed() const { return elapsed_; }	// seconds since construction / reset, sum of deltas
	u64 frameCount() const { return frames_; }

	void reset();

	// Raw timebase access, for profiling sections of a frame.
	static u64 now();
	static f64 toSeconds(u64 ticks);

private:
	u64 last_;
	f32 delta_;
	f64 elapsed_;
	u64 frames_;
};

} // namespace nucleus

#endif
