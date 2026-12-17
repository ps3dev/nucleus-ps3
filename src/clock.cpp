#include <nucleus/clock.hpp>

#include <sys/systime.h>

namespace nucleus {

namespace {

f64 timebaseFrequency()
{
	static f64 freq = 0.0;
	if (freq == 0.0)
		freq = static_cast<f64>(sysGetTimebaseFrequency());
	return freq;
}

} // namespace

Clock::Clock()
{
	reset();
}

void Clock::reset()
{
	last_ = now();
	delta_ = 0.0f;
	elapsed_ = 0.0;
	frames_ = 0;
}

f32 Clock::tick()
{
	const u64 t = now();
	f32 dt = static_cast<f32>(toSeconds(t - last_));
	last_ = t;
	if (dt > kMaxDelta)
		dt = kMaxDelta;
	delta_ = dt;
	elapsed_ += dt;
	++frames_;
	return dt;
}

u64 Clock::now()
{
	// Same as ppu-asm.h's __gettime(), without its 'register' (-Wregister in C++17).
	// mftb can read 0 in the cycle the low word wraps on the Cell; read again then.
	u64 tb;
	asm volatile("1: mftb %[tb]; cmpwi 7,%[tb],0; beq- 7,1b" : [tb] "=r"(tb) : : "cr7");
	return tb;
}

f64 Clock::toSeconds(u64 ticks)
{
	return static_cast<f64>(ticks) / timebaseFrequency();
}

} // namespace nucleus
