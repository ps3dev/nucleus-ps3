/*! \file nucleus/color.hpp
\brief Colours, and conversions to the byte orders the RSX takes.
*/

#ifndef NUCLEUS_COLOR_HPP
#define NUCLEUS_COLOR_HPP

#include <ppu-types.h>

namespace nucleus {

/*! \brief A linear RGBA colour with components in [0, 1].

Components above 1 are allowed where a colour is used as light; the byte conversions clamp them.
*/
struct Color {
	f32 r = 1.0f;	/*!< \brief Red. */
	f32 g = 1.0f;	/*!< \brief Green. */
	f32 b = 1.0f;	/*!< \brief Blue. */
	f32 a = 1.0f;	/*!< \brief Alpha: 1 is opaque. */

	/*! \brief Opaque white. */
	constexpr Color() = default;

	/*! \brief A colour from its components.

	\param r_ Red.
	\param g_ Green.
	\param b_ Blue.
	\param a_ Alpha.
	*/
	constexpr Color(f32 r_, f32 g_, f32 b_, f32 a_ = 1.0f) : r(r_), g(g_), b(b_), a(a_) {}

	/*! \brief Converts a component to a byte.

	\param v The component; clamped to [0, 1].
	\return 0 to 255, rounded.
	*/
	static constexpr u8 toByte(f32 v)
	{
		return v <= 0.0f ? 0 : v >= 1.0f ? 255 : static_cast<u8>(v * 255.0f + 0.5f);
	}

	/*! \brief Writes the colour as bytes in the order R, G, B, A (vertex colours).

	\param out Receives the four bytes.
	*/
	void toRGBA8(u8 out[4]) const
	{
		out[0] = toByte(r);
		out[1] = toByte(g);
		out[2] = toByte(b);
		out[3] = toByte(a);
	}

	/*! \brief The colour as a word 0xAARRGGBB (the surface clear colour, texture pixels).

	\return The packed colour.
	*/
	constexpr u32 toARGB32() const
	{
		return (u32(toByte(a)) << 24) | (u32(toByte(r)) << 16) | (u32(toByte(g)) << 8) | u32(toByte(b));
	}
};

/*! \brief Ready-made opaque colours. */
namespace Colors {
constexpr Color White{1.0f, 1.0f, 1.0f};	/*!< \brief White. */
constexpr Color Black{0.0f, 0.0f, 0.0f};	/*!< \brief Black. */
constexpr Color Red{1.0f, 0.0f, 0.0f};		/*!< \brief Red. */
constexpr Color Green{0.0f, 1.0f, 0.0f};	/*!< \brief Green. */
constexpr Color Blue{0.0f, 0.0f, 1.0f};		/*!< \brief Blue. */
constexpr Color Yellow{1.0f, 1.0f, 0.0f};	/*!< \brief Yellow. */
constexpr Color Cyan{0.0f, 1.0f, 1.0f};		/*!< \brief Cyan. */
constexpr Color Magenta{1.0f, 0.0f, 1.0f};	/*!< \brief Magenta. */
} // namespace Colors

} // namespace nucleus

#endif
