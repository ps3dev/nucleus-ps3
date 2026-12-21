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

// What a texel holds. Textures created from pixels are always Argb8; render targets and host
// memory textures may be Half4.
enum class TextureFormat : u8 {
	Argb8,	// u32 0xAARRGGBB, 8 bits a channel, sampled as 0..1
	Half4,	// 4 half floats (16 bits each, 8 bytes a texel), sampled as they are: x, y, z, w
			// as r, g, b, a. In memory x first, each half big-endian.
	// Depth (24 bits) and stencil (8 bits), render targets only (Renderer::setDepthTarget):
	// a shadow map. Sampled with tex2Dproj(map, p): 1 where p.z / p.w is at most the stored
	// depth, 0 where it is behind it; with a bilinear filter the 4 nearest texels' results
	// are blended (soft edges).
	Depth24,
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
	// format Half4: the pitch at least width * 8 (the renderer's surfacePitch() is for Argb8;
	// gcmGetTiledPitchSize(width * 8) gives one the tile unit supports). format Depth24: any
	// size up to 4096, the pitch at least width * 4 (gcmGetTiledPitchSize(width * 4) for a
	// tiled one).
	Result createRenderTarget(u32 width, u32 height, u32 pitch, bool tiled = false, u8 bank = 0,
							  TextureFormat format = TextureFormat::Argb8);
	bool tiled() const { return tile_ >= 0; }
	// A texture in RSX-visible main memory (Renderer::allocHostMemory), for pixels the PPU or the
	// SPUs write: width x height, linear, one level, texels of format at data() (Argb8: words
	// 0xAARRGGBB), rows of pitch() bytes (width * bytesPerTexel()). width a multiple of 16.
	// Contents undefined until written. The RSX reads main memory more slowly than its local
	// memory. Call Renderer::invalidateTextureCache() after rewriting it, before the GPU samples
	// it again.
	Result createInHostMemory(Renderer &renderer, u32 width, u32 height,
							  TextureFormat format = TextureFormat::Argb8);
	bool inHostMemory() const { return host_ != nullptr; }
	void *data() const { return host_ ? data_ : nullptr; }	// host textures only
	// Copies a linear texture's level 0 to out: height rows of width * bytesPerTexel() bytes,
	// top to bottom, without padding. For debugging: the PPU reads RSX local memory slowly. Call
	// it when the GPU no longer writes the texture (Renderer::finish()). False when swizzled, and
	// in builds without NUCLEUS_DEBUG (nucleus/debug.hpp).
	bool readTexels(void *out) const;
	void release();

	bool valid() const { return data_ != nullptr; }
	u32 offset() const { return offset_; }	// RSX local memory offset of level 0
	u32 pitch() const { return swizzled_ ? width_ * 4 : pitch_; }	// bytes per row
	u32 width() const { return width_; }
	u32 height() const { return height_; }
	u32 levels() const { return levels_; }
	bool swizzled() const { return swizzled_; }
	TextureFormat format() const { return format_; }
	u32 bytesPerTexel() const { return format_ == TextureFormat::Half4 ? 8 : 4; }
	u32 sizeInBytes() const { return size_; }

	Sampler &sampler() { return sampler_; }
	const Sampler &sampler() const { return sampler_; }

	// Binds the texture to a fragment texture unit (ShaderProgram::textureUnit). Skipped when
	// the unit already holds this texture with the same sampler. biased: the shader reads each
	// 8-bit channel c as 2c - 1, from -1 to 1 (the texture unit's biased remap; normal maps).
	void bind(Renderer &renderer, u32 unit, bool biased = false) const;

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
	TextureFormat format_ = TextureFormat::Argb8;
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
// A normal map (Material::normalMap: rgb = n * 0.5 + 0.5, green up the image) from a height
// field: heights holds width x height values, row by row from the top, and wraps around at the
// edges. strength: the slope of a height step of 1 between neighbouring pixels.
Result createNormalMap(Texture &texture, const f32 *heights, u32 width, u32 height, f32 strength,
					   const TextureOptions &options = TextureOptions());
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
