/*! \file nucleus/canvas.hpp
\brief 2D drawing over the scene: text, images and rectangles for scores, bars and menus.
*/

#ifndef NUCLEUS_CANVAS_HPP
#define NUCLEUS_CANVAS_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/math.hpp>
#include <nucleus/renderer.hpp>
#include <nucleus/result.hpp>
#include <nucleus/shader.hpp>
#include <nucleus/texture.hpp>

namespace nucleus {

/*! \brief A font for Canvas: smooth at any size, with letters of different widths.

It is one texture of distances to the letters' outlines. <tt>tools/fontconv.py</tt> makes one from a
TrueType font; loadBuiltin() needs no file.

Texts are UTF-8. What a font does not have shows as a question mark; the built-in one has ASCII and
the letters of western European languages (Latin-1).
*/
class Font {
public:
	/*! \brief Creates an empty object. */
	Font() = default;
	/*! \brief Frees the memory, as release(). */
	~Font();
	Font(const Font &) = delete;			/*!< \brief Not copyable. */
	Font &operator=(const Font &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Loads the font that comes with the engine, a bold sans serif: DejaVu Sans Bold, whose
	licence (<tt>src/fonts/LICENSE</tt>) belongs into what you publish with it.

	\return As load().
	*/
	Result loadBuiltin();

	/*! \brief Loads a font from memory.

	\param data An .nfont file's contents; they may be freed afterwards.
	\param size Its size in bytes.
	\return Result::Ok, ErrInvalidData, ErrOutOfMemory or ErrRsxAlloc.
	*/
	Result load(const void *data, u32 size);

	/*! \brief Loads a font from a file, as load().

	\param path The .nfont file.
	\return As load(), or ErrInvalidArgument or ErrFileRead.
	*/
	Result loadFile(const char *path);

	/*! \brief Frees the memory. The GPU must no longer read the texture. */
	void release();

	/*! \brief Returns whether a font is loaded. */
	bool valid() const { return glyphs_ != nullptr; }

	/*! \brief Returns how wide a text is: its widest line.

	\param text The text, UTF-8.
	\param size The size it would be drawn in (Canvas::text()).
	\return The width, in the size's unit.
	*/
	f32 width(const char *text, f32 size) const;

	/*! \brief Returns the distance from one line to the next.

	\param size The text's size.
	\return The distance, in the size's unit.
	*/
	f32 lineHeight(f32 size) const { return lineHeight_ * size; }

	/*! \brief Returns the distance from a line's top to its baseline, on which the letters stand.

	\param size The text's size.
	\return The distance, in the size's unit.
	*/
	f32 ascent(f32 size) const { return ascent_ * size; }

private:
	friend class Canvas;
	struct Glyph;

	const Glyph *find(u32 code) const;
	f32 lineWidth(const char *text) const;		// in ems, up to a line break

	Glyph *glyphs_ = nullptr;					// by code
	const Glyph *unknown_ = nullptr;
	u32 glyphCount_ = 0;
	Texture texture_;
	f32 em_ = 1.0f;								// texels an em
	f32 range_ = 1.0f;							// texels the distances reach to either side
	f32 ascent_ = 0.0f;
	f32 lineHeight_ = 1.0f;
};

/*! \brief Which part of a line of text is at the given place. */
enum class TextAlign : u8 {
	Left,	/*!< \brief Its beginning. */
	Centre,	/*!< \brief Its middle. */
	Right,	/*!< \brief Its end. */
};

/*! \brief How a text looks. */
struct TextStyle {
	Color color = Colors::White;			/*!< \brief The letters' colour; alpha below 1 shows through. */
	TextAlign align = TextAlign::Left;		/*!< \brief What of each line is at x. */
	/*! \brief An outline this wide, for text over a scene; 0: none. A tenth of the size at most, more
	than the font can show is cut. */
	f32 outline = 0.0f;
	Color outlineColor = Color(0.0f, 0.0f, 0.0f, 0.8f);	/*!< \brief The outline's colour. */
};

/*! \brief Draws text, images and rectangles over the frame.

Places and sizes are in units of which the screen is always 720 high and, in 16:9, 1280 wide, from
its top left corner: a layout looks the same in every video mode. TVs may cut off the borders: keep
within left(), top(), right() and bottom().

\code
Font font;     font.loadBuiltin();               // in onInit
Canvas canvas; canvas.init(renderer());
...
scene_.render(renderer(), camera_);              // in onRender
canvas.rect(canvas.left(), canvas.top(), 200, 12, Color(0, 0, 0, 0.5f));
canvas.rect(canvas.left(), canvas.top(), 200 * health, 12, Colors::Red);
canvas.printf(font, canvas.right(), canvas.top(), 40, { Colors::White, TextAlign::Right, 2 }, "%u", score);
canvas.flush();
\endcode

What comes later lies over what came before. Each change of texture (between images, or to another
font) begins a new draw; rectangles and text share one.
*/
class Canvas {
public:
	/*! \brief Creates an empty object. */
	Canvas() = default;
	/*! \brief Frees the memory, as release(). */
	~Canvas();
	Canvas(const Canvas &) = delete;			/*!< \brief Not copyable. */
	Canvas &operator=(const Canvas &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Loads the shader and allocates the vertices.

	\param renderer The renderer; it must be initialized and outlive this object's use.
	\param maxQuads What fits into a frame: a rectangle, an image and a letter take one each, a letter
	with an outline two. 336 bytes of RSX-visible main memory each.
	\return Result::Ok, ErrAlreadyInitialized, ErrNotInitialized (the renderer), ErrInvalidArgument,
	ErrHostAlloc, ErrRsxAlloc or an error of the shader's.
	*/
	Result init(Renderer &renderer, u32 maxQuads = 1024);

	/*! \brief Frees the memory. The GPU must no longer use it. */
	void release();

	/*! \brief Returns the screen's width in units: 1280 in 16:9, 960 in 4:3. */
	f32 width() const { return width_; }
	/*! \brief Returns the screen's height in units: always 720. */
	f32 height() const { return 720.0f; }

	/*! \brief Sets the margin that left() to bottom() keep on every side.

	\param fraction A fraction of the screen, up to 0.25 (default 0.05).
	*/
	void setSafeArea(f32 fraction);

	/*! \brief Returns the safe area's left edge. */
	f32 left() const { return width_ * safeArea_; }
	/*! \brief Returns the safe area's right edge. */
	f32 right() const { return width_ * (1.0f - safeArea_); }
	/*! \brief Returns the safe area's top edge. */
	f32 top() const { return height() * safeArea_; }
	/*! \brief Returns the safe area's bottom edge. */
	f32 bottom() const { return height() * (1.0f - safeArea_); }

	/*! \brief Draws a rectangle. Its edges are moved to whole pixels, so that thin ones stay even.

	\param x The left edge.
	\param y The top edge.
	\param w The width; nothing is drawn for 0 or less.
	\param h The height; likewise.
	\param color The colour.
	*/
	void rect(f32 x, f32 y, f32 w, f32 h, const Color &color);

	/*! \brief Draws an image, or a part of one.

	\param texture The image; keep it until the GPU has drawn the frame.
	\param x The left edge.
	\param y The top edge.
	\param w The width it is drawn in.
	\param h The height.
	\param color What its colours and alpha are multiplied with.
	\param uv The part: left, top, right and bottom, 0 to 1.
	*/
	void image(const Texture &texture, f32 x, f32 y, f32 w, f32 h, const Color &color = Colors::White,
			   const Vector4 &uv = Vector4(0.0f, 0.0f, 1.0f, 1.0f));

	/*! \brief Draws a text.

	\param font Its font; keep it until the GPU has drawn the frame.
	\param x Where each line begins, or as TextStyle::align says.
	\param y The top of the first line.
	\param size The font's size (its em): capital letters are about three quarters of it high.
	\param text The text, UTF-8; a newline character begins a new line.
	\param style Colour, alignment and outline.
	\return The top of the line after the text.
	*/
	f32 text(const Font &font, f32 x, f32 y, f32 size, const char *text, const TextStyle &style = TextStyle());

	/*! \brief Draws formatted text of up to 511 bytes, as text().

	\param font Its font.
	\param x As for text().
	\param y As for text().
	\param size As for text().
	\param style As for text().
	\param format As the C library's printf(), followed by its arguments.
	\return As text().
	*/
	f32 printf(const Font &font, f32 x, f32 y, f32 size, const TextStyle &style, const char *format, ...)
		__attribute__((format(printf, 7, 8)));

	/*! \brief Draws what was given since the last flush, over what is there. Call it in
	Application::onRender, after the scene.

	Changes blend and depth state, and leaves blending off and the depth test on.
	*/
	void flush();

private:
	struct Vertex;
	struct Batch {
		const Texture *texture;
		u32 first, count;		// quads
		bool white;				// rectangles can use it: its colour is white
	};
	static constexpr u32 kMaxBatches = 64;

	bool begin();
	bool batch(const Texture &texture, bool white);
	void quad(f32 x0, f32 y0, f32 x1, f32 y1, const Vector4 &uv, f32 scale, f32 bias, const Color &color);	// pixels
	void letters(const Font &font, f32 x, f32 y, f32 size, const char *text, TextAlign align, const Color &color, f32 outline);

	Renderer *renderer_ = nullptr;
	ShaderProgram shader_;
	s32 posAttrib_ = -1, uvAttrib_ = -1, paramsAttrib_ = -1, colorAttrib_ = -1, texUnit_ = -1;
	Texture white_;
	Vertex *vertices_[Renderer::kFramesInFlight] = {};	// host memory
	u32 vertexOffset_[Renderer::kFramesInFlight] = {};
	u32 maxQuads_ = 0;
	u32 quadCount_ = 0;
	Batch batches_[kMaxBatches];		// not drawn yet
	u32 batchCount_ = 0;
	u32 slot_ = 0;
	u64 frame_ = ~0ull;
	f32 width_ = 1280.0f;
	f32 pixelsX_ = 1.0f, pixelsY_ = 1.0f;		// a unit
	f32 safeArea_ = 0.05f;
};

} // namespace nucleus

#endif
