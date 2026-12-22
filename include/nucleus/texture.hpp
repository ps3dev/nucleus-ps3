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

// What a texel holds. Textures created from pixels are Argb8, or Dxt1 / Dxt5 when compressed
// (TextureOptions::compression); render targets and host memory textures may be Half4.
enum class TextureFormat : u8 {
	Argb8,	// u32 0xAARRGGBB, 8 bits a channel, sampled as 0..1
	Half4,	// 4 half floats (16 bits each, 8 bytes a texel), sampled as they are: x, y, z, w
			// as r, g, b, a. In memory x first, each half big-endian.
	// Depth (24 bits) and stencil (8 bits), render targets only (Renderer::setDepthTarget):
	// a shadow map. Sampled with tex2Dproj(map, p): 1 where p.z / p.w is at most the stored
	// depth, 0 where it is behind it; with a bilinear filter the 4 nearest texels' results
	// are blended (soft edges).
	Depth24,
	// Block compressed (S3TC, also called BC1-BC3): 4x4 texel blocks, decoded by the texture
	// unit as it samples. Blocks in the byte order of DDS files (little-endian words).
	Dxt1,	// 8 bytes a block (1/8 of Argb8): rgb, alpha 1
	Dxt3,	// 16 bytes a block (1/4): rgb and 4-bit alpha a texel
	Dxt5,	// 16 bytes a block (1/4): rgb and interpolated alpha (smooth edges)
};

// Whether textures created from pixels are compressed, by the PPU as they are created. The
// encoder is fast: 256 x 256 with its mip levels took 15 ms compressed against 18 ms for
// Argb8 (debug build; writing RSX memory costs more than encoding). Compressed textures take
// less memory and less bandwidth when sampled, at some loss of quality: each 4x4 block holds
// at most 4 colours on a line between two endpoints. Hard edges and noise suffer most. For
// normal maps keep None.
enum class TextureCompression : u8 {
	None,	// Argb8
	Dxt1,	// alpha is dropped
	Dxt5,
	Auto,	// Dxt5 when any pixel has alpha below 0xff, else Dxt1
};

struct TextureOptions {
	bool mipmaps = true;	// build the full mip chain (box filtered)
	TextureLayout layout = TextureLayout::Auto;
	TextureCompression compression = TextureCompression::None;
	Sampler sampler;
};

// A 2D texture in RSX local memory: A8R8G8B8, or block compressed (TextureFormat::Dxt1-Dxt5).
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
							TextureLayout layout = TextureLayout::Auto, const Sampler &sampler = Sampler(),
							TextureCompression compression = TextureCompression::None);
	// From compressed blocks (format Dxt1, Dxt3 or Dxt5), e.g. a DDS file's: levels[i] holds
	// level i, max(1, width >> i) x max(1, height >> i) texels, as rows of 4x4 blocks from the
	// top, each row ceil(w / 4) blocks, without padding. Layout as createWithLevels.
	Result createCompressed(TextureFormat format, const void *const *levels, u32 levelCount, u32 width, u32 height,
							TextureLayout layout = TextureLayout::Auto, const Sampler &sampler = Sampler());
	// A cube map (a samplerCUBE in the shader, sampled with texCUBE(map, direction)): six square
	// faces of size x size pixels (a power of two), in the order +X, -X, +Y, -Y, +Z, -Z, each laid
	// out as OpenGL's cube maps are: rows top to bottom, +X seen from the centre with -Z to the
	// right and +Y up, +Z with +X to the right, +Y with +X to the right and +Z down. Swizzled
	// (layout Linear is refused); mipmaps and compression as create(). Wrap modes do not
	// apply: a cube map clamps at its faces' edges.
	Result createCube(const u32 *const faces[6], u32 size, const TextureOptions &options = TextureOptions());
	// The same with float texels (Half4: values beyond 1, a sky with a bright sun): each face
	// size x size texels of 4 floats, r, g, b, a.
	Result createCubeHalf(const f32 *const faces[6], u32 size, bool mipmaps = true,
						  const Sampler &sampler = Sampler());
	bool cube() const { return faces_ == 6; }
	// A render target: width x height, linear, one level, all zero until rendered.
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
	// False for compressed textures too.
	bool readTexels(void *out) const;
	void release();

	bool valid() const { return data_ != nullptr; }
	u32 offset() const { return offset_; }	// RSX local memory offset of level 0
	// Bytes per row of level 0; of block rows (4 texel rows) when compressed.
	u32 pitch() const { return pitch_; }
	u32 width() const { return width_; }
	u32 height() const { return height_; }
	u32 levels() const { return levels_; }
	bool swizzled() const { return swizzled_; }
	TextureFormat format() const { return format_; }
	bool compressed() const { return isCompressed(format_); }
	// 0 for compressed formats.
	u32 bytesPerTexel() const
	{
		return format_ == TextureFormat::Half4 ? 8 : format_ == TextureFormat::Argb8 || format_ == TextureFormat::Depth24 ? 4 : 0;
	}
	static bool isCompressed(TextureFormat f)
	{
		return f == TextureFormat::Dxt1 || f == TextureFormat::Dxt3 || f == TextureFormat::Dxt5;
	}
	u32 sizeInBytes() const { return size_; }

	Sampler &sampler() { return sampler_; }
	const Sampler &sampler() const { return sampler_; }

	// Binds the texture to a fragment texture unit (ShaderProgram::textureUnit). Skipped when
	// the unit already holds this texture with the same sampler. biased: the shader reads each
	// 8-bit channel c as 2c - 1, from -1 to 1 (the texture unit's biased remap; normal maps).
	void bind(Renderer &renderer, u32 unit, bool biased = false) const;

private:
	Result allocate(u32 width, u32 height, u32 levelCount, bool swizzled, TextureFormat format, u32 faces = 1);
	Result pickLayout(TextureLayout layout, u32 width, u32 height, bool &swizzled) const;
	// Writes level's pixels, compressing them when the texture is compressed.
	void writeLevel(u32 level, const u32 *pixels, u32 face = 0);
	void writeHalfLevel(u32 level, const f32 *texels, u32 face);
	// Writes level 0 and builds the levels below it from it.
	Result writeChain(u32 face, const u32 *pixels);
	Result writeHalfChain(u32 face, const f32 *texels);
	void writeBlocks(u32 level, const void *blocks);

	void *data_ = nullptr;
	u32 offset_ = 0;
	u32 size_ = 0;
	u32 width_ = 0;
	u32 height_ = 0;
	u32 pitch_ = 0;			// bytes per (block) row of level 0; linear: of all levels
	u32 levels_ = 0;
	u32 levelOffset_[kMaxLevels] = {};	// within a face
	u32 faceStride_ = 0;	// bytes from one cube face to the next
	u8 faces_ = 1;			// 6 for a cube map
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
// A particle sprite (ParticleSystem): size x size (power of two), white, its alpha 1 out to
// hardness of the radius (0 to 0.95), then falling smoothly to 0 at the edge.
Result createParticle(Texture &texture, u32 size, f32 hardness = 0.0f,
					  const TextureOptions &options = TextureOptions());
// A normal map (Material::normalMap: rgb = n * 0.5 + 0.5, green up the image) from a height
// field: heights holds width x height values, row by row from the top, and wraps around at the
// edges. strength: the slope of a height step of 1 between neighbouring pixels.
Result createNormalMap(Texture &texture, const f32 *heights, u32 width, u32 height, f32 strength,
					   const TextureOptions &options = TextureOptions());
// Decodes a PNG or JPEG (see Image) and creates the texture from it, or creates it from a DDS
// file's compressed blocks (DXT1, DXT3 or DXT5, with the mip levels the file has: none are
// built; options.mipmaps false keeps only level 0; options.compression does not apply). The
// format is told by the data's signature.
Result load(Texture &texture, const void *data, u32 size, const TextureOptions &options = TextureOptions());
// The same from a file, e.g. "/dev_hdd0/game/<id>/USRDIR/stone.dds": PNG, JPEG or DDS (up to
// 64 MB), told by its first bytes.
Result loadFile(Texture &texture, const char *path, const TextureOptions &options = TextureOptions());
// A sky cube map (Texture::createCubeHalf, mipmapped; Scene::setSky, Scene::setEnvironment): a
// gradient from the horizon to the zenith above, to the ground below, and a sun with a glow
// around it.
struct SkyDesc {
	Color zenith = Color(0.10f, 0.22f, 0.55f);
	Color horizon = Color(0.62f, 0.70f, 0.82f);
	Color ground = Color(0.18f, 0.17f, 0.16f);
	f32 sunDirection[3] = { -0.35f, 0.6f, -0.7f };	// towards the sun, world space; all 0: no sun
	Color sun = Color(1.0f, 0.95f, 0.85f);
	f32 sunIntensity = 16.0f;	// the disc's brightness: well above 1, it blooms
	f32 sunRadius = 1.5f;		// degrees
	f32 glow = 0.4f;			// the glow around the sun, at its edge
	f32 glowFalloff = 24.0f;	// how quickly the glow fades with the angle (larger: smaller)
	// Half floats: the sun stays brighter than 1 and blooms. false: A8R8G8B8, everything clamped
	// to 1, for reflections (Scene::setEnvironment): a quarter of the cost per texel fetched.
	bool halfFloat = true;
};
Result createSky(Texture &texture, u32 size, const SkyDesc &desc = SkyDesc());
// width x height with every mip level a different solid colour: red, orange, yellow, green,
// cyan, blue, purple, magenta, white, then grey. Shows which level RSX samples.
Result createMipLevelTest(Texture &texture, u32 width, u32 height, TextureLayout layout = TextureLayout::Auto,
						  const Sampler &sampler = Sampler(),
						  TextureCompression compression = TextureCompression::None);
// Compresses width x height pixels into blocks of format (Dxt1 or Dxt5) as Texture::
// createCompressed takes them: rows of ceil(width / 4) blocks; out holds
// ceil(width / 4) * ceil(height / 4) * (8 or 16) bytes. Edge blocks repeat the last texels.
void compress(const u32 *pixels, u32 width, u32 height, TextureFormat format, void *out);

} // namespace Textures

} // namespace nucleus

#endif
