#ifndef NUCLEUS_COLOR_HPP
#define NUCLEUS_COLOR_HPP

#include <ppu-types.h>

namespace nucleus {

// Linear RGBA colour, components in [0, 1].
struct Color {
	f32 r = 1.0f;
	f32 g = 1.0f;
	f32 b = 1.0f;
	f32 a = 1.0f;

	constexpr Color() = default;
	constexpr Color(f32 r_, f32 g_, f32 b_, f32 a_ = 1.0f) : r(r_), g(g_), b(b_), a(a_) {}

	static constexpr u8 toByte(f32 v)
	{
		return v <= 0.0f ? 0 : v >= 1.0f ? 255 : static_cast<u8>(v * 255.0f + 0.5f);
	}

	// Byte order R, G, B, A in memory (vertex colours).
	void toRGBA8(u8 out[4]) const
	{
		out[0] = toByte(r);
		out[1] = toByte(g);
		out[2] = toByte(b);
		out[3] = toByte(a);
	}

	// 0xAARRGGBB (surface clear colour).
	constexpr u32 toARGB32() const
	{
		return (u32(toByte(a)) << 24) | (u32(toByte(r)) << 16) | (u32(toByte(g)) << 8) | u32(toByte(b));
	}
};

namespace Colors {
constexpr Color White(1.0f, 1.0f, 1.0f);
constexpr Color Black(0.0f, 0.0f, 0.0f);
constexpr Color Red(1.0f, 0.0f, 0.0f);
constexpr Color Green(0.0f, 1.0f, 0.0f);
constexpr Color Blue(0.0f, 0.0f, 1.0f);
constexpr Color Yellow(1.0f, 1.0f, 0.0f);
constexpr Color Cyan(0.0f, 1.0f, 1.0f);
constexpr Color Magenta(1.0f, 0.0f, 1.0f);
} // namespace Colors

} // namespace nucleus

#endif
