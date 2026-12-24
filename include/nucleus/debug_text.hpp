/*! \file nucleus/debug_text.hpp
\brief On-screen text for debugging.
*/

#ifndef NUCLEUS_DEBUG_TEXT_HPP
#define NUCLEUS_DEBUG_TEXT_HPP

#include <ppu-types.h>

#include <nucleus/renderer.hpp>
#include <nucleus/result.hpp>
#include <nucleus/shader.hpp>

namespace nucleus {


/*! \brief Immediate-mode on-screen text with the built-in 8x9 bitmap font.

print() during the frame queues glyphs; flush() draws them all in one call before the flip.
Positions are in pixels from the top-left corner of the TV safe area.

Application has one (Application::debugText()) and flushes it.
*/
class DebugText {
public:
	static constexpr u32 kMaxGlyphs = 2048;	/*!< \brief Glyphs per frame at most; extra ones are dropped. */
	static constexpr u32 kGlyphWidth = 8;	/*!< \brief A glyph's width in font pixels. */
	static constexpr u32 kGlyphHeight = 9;	/*!< \brief A glyph's height in font pixels. */

	/*! \brief Creates an empty object. */
	DebugText() = default;
	/*! \brief Frees the font and buffers, as release(). */
	~DebugText();

	DebugText(const DebugText &) = delete;				/*!< \brief Not copyable. */
	DebugText &operator=(const DebugText &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates the font texture and the glyph buffers.

	\param renderer The renderer to draw with; it must be initialized and outlive this object's use.
	\return Result::Ok, ErrAlreadyInitialized, ErrNotInitialized (the renderer), ErrRsxAlloc or
	ErrHostAlloc.
	*/
	Result init(Renderer &renderer);

	/*! \brief Frees the font and buffers. The GPU must no longer use them. */
	void release();

	/*! \brief Sets the font's integer pixel scale.

	In modes with pixels twice as wide as tall (960x1080, stretched to 16:9) glyphs get half the
	horizontal scale, so text keeps its shape on screen.

	\param scale Screen pixels per font pixel (default: 2 at 720 lines and above, else 1).
	*/
	void setScale(u32 scale);

	/*! \brief Returns the font's pixel scale. */
	u32 scale() const { return scale_; }

	/*! \brief Sets the margin kept free on every side.

	\param fraction A fraction of the screen (default 0.05, for TV overscan).
	*/
	void setSafeArea(f32 fraction);

	/*! \brief Sets the colour of the text printed from now on.

	\param r Red, 0 to 1.
	\param g Green, 0 to 1.
	\param b Blue, 0 to 1.
	\param a Alpha, 0 to 1.
	*/
	void setColor(f32 r, f32 g, f32 b, f32 a = 1.0f);

	/*! \brief Queues text.

	\param x The left edge in pixels; a line break returns to it.
	\param y The top of the first line in pixels.
	\param text The text; a newline character starts a new line at x.
	\return The y of the line after the text.
	*/
	s32 print(s32 x, s32 y, const char *text);

	/*! \brief Queues formatted text.

	\param x The left edge in pixels; a line break returns to it.
	\param y The top of the first line in pixels.
	\param format As the C library's printf(), followed by its arguments.
	\return The y of the line after the text.
	*/
	s32 printf(s32 x, s32 y, const char *format, ...) __attribute__((format(printf, 4, 5)));

	/*! \brief Returns the distance from one line to the next, in pixels. */
	s32 lineHeight() const { return static_cast<s32>((kGlyphHeight + 1) * scale_); }
	/*! \brief Returns the width of a character, in pixels. */
	s32 charWidth() const { return static_cast<s32>(kGlyphWidth * scaleX()); }

	/*! \brief Draws the glyphs queued in this frame.

	Changes blend and depth state; Renderer::beginFrame restores the defaults in the next frame.
	*/
	void flush();

private:
	struct Vertex;

	void beginFrameIfNeeded();
	void emitGlyph(u8 c, f32 x, f32 y);

	Renderer *renderer_ = nullptr;
	ShaderProgram shader_;
	s32 posAttrib_ = -1;
	s32 uvAttrib_ = -1;
	s32 colorAttrib_ = -1;
	s32 texUnit_ = -1;

	u8 *texture_ = nullptr;
	u32 textureOffset_ = 0;

	Vertex *vertices_[Renderer::kFramesInFlight] = {};	// host memory, one slot per frame in flight
	u32 vertexOffset_[Renderer::kFramesInFlight] = {};
	u32 slot_ = 0;
	u32 glyphCount_ = 0;
	u32 flushedCount_ = 0;
	u64 frame_ = ~0ull;

	u32 scale_ = 1;
	u32 pixelAspect_ = 1;	// 2 when a pixel is twice as wide as tall
	u32 scaleX() const { return scale_ > pixelAspect_ ? scale_ / pixelAspect_ : 1; }
	f32 safeArea_ = 0.05f;
	u8 color_[4] = { 255, 255, 255, 255 };
};

} // namespace nucleus

#endif
