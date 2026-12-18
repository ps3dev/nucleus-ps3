#ifndef NUCLEUS_DEBUG_TEXT_HPP
#define NUCLEUS_DEBUG_TEXT_HPP

#include <ppu-types.h>

#include <nucleus/renderer.hpp>
#include <nucleus/result.hpp>
#include <nucleus/shader.hpp>

namespace nucleus {


// Immediate-mode on-screen text with the built-in 8x9 bitmap font.
// print() during the frame queues glyphs; flush() draws them all in one call before the flip.
// Positions are in pixels from the top-left corner of the TV safe area.
class DebugText {
public:
	static constexpr u32 kMaxGlyphs = 2048;	// per frame; extra glyphs are dropped
	static constexpr u32 kGlyphWidth = 8;
	static constexpr u32 kGlyphHeight = 9;

	DebugText() = default;
	~DebugText();

	DebugText(const DebugText &) = delete;
	DebugText &operator=(const DebugText &) = delete;

	Result init(Renderer &renderer);
	void release();

	// Integer pixel scale of the font (default: 2 at 720 lines and above, else 1). In modes with
	// pixels twice as wide as tall (960x1080, stretched to 16:9) glyphs get half the horizontal
	// scale, so text keeps its shape on screen.
	void setScale(u32 scale);
	u32 scale() const { return scale_; }
	// Margin kept free on every side, as a fraction of the screen (default 0.05 for TV overscan).
	void setSafeArea(f32 fraction);

	void setColor(f32 r, f32 g, f32 b, f32 a = 1.0f);

	// '\n' starts a new line at x. Returns the y of the line after the text.
	s32 print(s32 x, s32 y, const char *text);
	s32 printf(s32 x, s32 y, const char *format, ...) __attribute__((format(printf, 4, 5)));

	s32 lineHeight() const { return static_cast<s32>((kGlyphHeight + 1) * scale_); }
	s32 charWidth() const { return static_cast<s32>(kGlyphWidth * scaleX()); }

	// Draws the glyphs queued this frame. Changes blend / depth state; Renderer::beginFrame
	// restores the defaults next frame.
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
