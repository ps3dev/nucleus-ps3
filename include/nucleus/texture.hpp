#ifndef NUCLEUS_TEXTURE_HPP
#define NUCLEUS_TEXTURE_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

class Image;
class Renderer;

enum class TextureFilter : u8 {
	Nearest,	// nearest texel, nearest mip level
	Bilinear,	// blends 4 texels of the nearest mip level
	Trilinear,	// blends 4 texels in each of the two nearest mip levels (default)
};

enum class TextureWrap : u8 {
	Repeat,
	Mirror,		// repeats mirrored
	Clamp,		// clamps to the edge texel
};

// How a texture is sampled. Change it freely; the next bind applies it.
struct Sampler {
	TextureFilter filter = TextureFilter::Trilinear;
	TextureWrap wrapU = TextureWrap::Repeat;
	TextureWrap wrapV = TextureWrap::Repeat;
	u8 maxAnisotropy = 1;	// 1 (off), 2, 4, 6, 8, 10, 12 or 16; rounded down to one of these
};

enum class TextureLayout : u8 {
	// Swizzled when both sizes are powers of two, otherwise linear. Use this.
	Auto,
	// Texels in Z order: better texture cache use. Power-of-two sizes only.
	Swizzled,
	// Texels row by row, any size. Mip levels sit below each other at the base pitch.
	Linear,
};

struct TextureOptions {
	bool mipmaps = true;	// build the full mip chain (box filtered)
	TextureLayout layout = TextureLayout::Auto;
	Sampler sampler;
};

// A 2D A8R8G8B8 texture in RSX local memory.
//
// Pixels are u32 0xAARRGGBB (in memory A, R, G, B: the RSX texture format, and what the system
// PNG / JPEG decoders write). Creating writes the texels with the PPU; textures are load-time
// objects, not per-frame ones. Release a texture only when the GPU no longer reads it: after
// Renderer::finish(), or in Application::onShutdown (the GPU is idle by then).
class Texture {
public:
	static constexpr u32 kMaxSize = 4096;
	static constexpr u32 kMaxLevels = 13;	// 4096 down to 1

	Texture() = default;
	~Texture();

	Texture(const Texture &) = delete;
	Texture &operator=(const Texture &) = delete;

	// width x height pixels, rows top to bottom; the data may be freed afterwards.
	Result create(const u32 *pixels, u32 width, u32 height, const TextureOptions &options = TextureOptions());
	// From a decoded image; the image may be released afterwards.
	Result create(const Image &image, const TextureOptions &options = TextureOptions());
	// With every mip level given: levels[i] is max(1, width >> i) x max(1, height >> i) pixels.
	// layout Auto picks swizzled for power-of-two sizes; levelCount 1..kMaxLevels.
	Result createWithLevels(const u32 *const *levels, u32 levelCount, u32 width, u32 height,
							TextureLayout layout = TextureLayout::Auto, const Sampler &sampler = Sampler());
	// A render target: width x height, linear, one level, contents undefined until rendered.
	// Renderer::setRenderTarget draws into it; bind() samples it (default sampler: nearest,
	// clamped). The width and height must be the renderer's, the pitch its surfacePitch().
	// tiled: in a tile region of its own (memory bank 0-3), which the RSX draws into and reads
	// much faster than linear memory; falls back to linear when no tile region is free or the
	// pitch is not one the tile unit supports.
	Result createRenderTarget(u32 width, u32 height, u32 pitch, bool tiled = false, u8 bank = 0);
	bool tiled() const { return tile_ >= 0; }
	// A texture in RSX-visible main memory (Renderer::allocHostMemory), for pixels the PPU or the
	// SPUs write: width x height, linear, one level, A8R8G8B8 words (0xAARRGGBB) at data(), rows
	// of pitch() bytes. width a multiple of 16. Contents undefined until written. The RSX reads
	// main memory more slowly than its local memory. Call Renderer::invalidateTextureCache()
	// after rewriting it, before the GPU samples it again.
	Result createInHostMemory(Renderer &renderer, u32 width, u32 height);
	bool inHostMemory() const { return host_ != nullptr; }
	void *data() const { return host_ ? data_ : nullptr; }	// host textures only
	void release();

	bool valid() const { return data_ != nullptr; }
	u32 offset() const { return offset_; }	// RSX local memory offset of level 0
	u32 pitch() const { return swizzled_ ? width_ * 4 : pitch_; }	// bytes per row
	u32 width() const { return width_; }
	u32 height() const { return height_; }
	u32 levels() const { return levels_; }
	bool swizzled() const { return swizzled_; }
	u32 sizeInBytes() const { return size_; }

	Sampler &sampler() { return sampler_; }
	const Sampler &sampler() const { return sampler_; }

	// Binds the texture to a fragment texture unit (ShaderProgram::textureUnit). Skipped when
	// the unit already holds this texture with the same sampler.
	void bind(Renderer &renderer, u32 unit) const;

private:
	Result allocate(u32 width, u32 height, u32 levelCount, bool swizzled);
	void writeLevel(u32 level, const u32 *pixels);

	void *data_ = nullptr;
	u32 offset_ = 0;
	u32 size_ = 0;
	u32 width_ = 0;
	u32 height_ = 0;
	u32 pitch_ = 0;			// linear: bytes per row (all levels)
	u32 levels_ = 0;
	u32 levelOffset_[kMaxLevels] = {};
	u32 id_ = 0;			// unique per create, for the renderer's binding cache
	bool swizzled_ = false;
	s8 tile_ = -1;			// render target: its tile region, or -1
	Renderer *host_ = nullptr;	// in host memory: the renderer that allocated it
	Sampler sampler_;
};

// Procedural textures, for tests and placeholders.
namespace Textures {

// size x size (power of two), cells x cells squares alternating a and b.
Result createChecker(Texture &texture, u32 size, u32 cells, const Color &a, const Color &b,
					 const TextureOptions &options = TextureOptions());
// width x height, background with lines every spacing pixels, lineWidth wide.
Result createGrid(Texture &texture, u32 width, u32 height, u32 spacing, u32 lineWidth, const Color &background,
				  const Color &line, const TextureOptions &options = TextureOptions());
// Decodes a PNG or JPEG (see Image) and creates the texture from it.
Result load(Texture &texture, const void *data, u32 size, const TextureOptions &options = TextureOptions());
Result loadFile(Texture &texture, const char *path, const TextureOptions &options = TextureOptions());
// width x height with every mip level a different solid colour: red, orange, yellow, green,
// cyan, blue, purple, magenta, white, then grey. Shows which level RSX samples.
Result createMipLevelTest(Texture &texture, u32 width, u32 height, TextureLayout layout = TextureLayout::Auto,
						  const Sampler &sampler = Sampler());

} // namespace Textures

} // namespace nucleus

#endif
