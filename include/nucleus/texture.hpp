/*! \file nucleus/texture.hpp
\brief Textures, cube maps and render targets.
*/

#ifndef NUCLEUS_TEXTURE_HPP
#define NUCLEUS_TEXTURE_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

class Image;
class Renderer;

/*! \brief How texels are blended when a texture is sampled. */
enum class TextureFilter : u8 {
	Nearest,	/*!< \brief The nearest texel of the nearest mip level. */
	Bilinear,	/*!< \brief Blends 4 texels of the nearest mip level. */
	Trilinear,	/*!< \brief Blends 4 texels in each of the two nearest mip levels (the default). */
};

/*! \brief What lies beyond a texture's edges. */
enum class TextureWrap : u8 {
	Repeat,	/*!< \brief The texture again. */
	Mirror,	/*!< \brief The texture again, mirrored. */
	Clamp,	/*!< \brief The edge texel. */
};

/*! \brief How a texture is sampled.

Change it freely; the next bind applies it.
*/
struct Sampler {
	TextureFilter filter = TextureFilter::Trilinear;	/*!< \brief How texels are blended. */
	TextureWrap wrapU = TextureWrap::Repeat;	/*!< \brief What lies beyond the left and right edges. */
	TextureWrap wrapV = TextureWrap::Repeat;	/*!< \brief What lies beyond the top and bottom edges. */
	u8 maxAnisotropy = 1;	/*!< \brief 1 (off), 2, 4, 6, 8, 10, 12 or 16; rounded down to one of these. */
};

/*! \brief How a texture's texels are ordered in memory. */
enum class TextureLayout : u8 {
	Auto,		/*!< \brief Swizzled when both sizes are powers of two, otherwise linear. Use this. */
	Swizzled,	/*!< \brief Texels in Z order: better texture cache use. Power-of-two sizes only. */
	Linear,		/*!< \brief Texels row by row, any size. Mip levels sit below each other at the base pitch. */
};

/*! \brief What a texel holds.

Textures created from pixels are Argb8, or Dxt1 / Dxt5 when compressed
(TextureOptions::compression); render targets and host memory textures may be Half4.
*/
enum class TextureFormat : u8 {
	Argb8,	/*!< \brief u32 0xAARRGGBB, 8 bits a channel, sampled as 0..1. */

	/*! \brief 4 half floats (16 bits each, 8 bytes a texel), sampled as they are: x, y, z, w as r,
	g, b, a.

	In memory x first, each half big-endian.
	*/
	Half4,

	/*! \brief Depth (24 bits) and stencil (8 bits), render targets only (Renderer::setDepthTarget):
	a shadow map.

	Sampled with tex2Dproj(map, p): 1 where p.z / p.w is at most the stored depth, 0 where it is
	behind it; with a bilinear filter the 4 nearest texels' results are blended (soft edges).
	*/
	Depth24,

	/*! \brief Block compressed, 8 bytes a block (1/8 of Argb8): rgb, alpha 1.

	This and the two below (S3TC, also called BC1 to BC3) hold 4x4 texel blocks, decoded by the
	texture unit as it samples. Blocks are in the byte order of DDS files (little-endian words).
	*/
	Dxt1,
	Dxt3,	/*!< \brief Block compressed, 16 bytes a block (1/4 of Argb8): rgb and 4-bit alpha a texel. */

	/*! \brief Block compressed, 16 bytes a block (1/4 of Argb8): rgb and interpolated alpha (smooth
	edges).
	*/
	Dxt5,
};

/*! \brief Whether textures created from pixels are compressed, by the PPU as they are created.

The encoder is fast: 256 x 256 with its mip levels took 15 ms compressed against 18 ms for Argb8
(profile build; writing RSX memory costs more than encoding). Compressed textures take less memory and
less bandwidth when sampled, at some loss of quality: each 4x4 block holds at most 4 colours on a
line between two endpoints. Hard edges and noise suffer most. For normal maps keep None.
*/
enum class TextureCompression : u8 {
	None,	/*!< \brief Not compressed: Argb8. */
	Dxt1,	/*!< \brief TextureFormat::Dxt1; alpha is dropped. */
	Dxt5,	/*!< \brief TextureFormat::Dxt5. */
	Auto,	/*!< \brief Dxt5 when any pixel has alpha below 0xff, else Dxt1. */
};

/*! \brief How a texture is created from pixels. */
struct TextureOptions {
	bool mipmaps = true;	/*!< \brief Build the full mip chain (box filtered). */
	TextureLayout layout = TextureLayout::Auto;	/*!< \brief The texels' order in memory. */
	TextureCompression compression = TextureCompression::None;	/*!< \brief Whether it is compressed. */
	Sampler sampler;	/*!< \brief How it is sampled at first (Texture::sampler() changes it). */
};

/*! \brief A 2D texture or cube map in RSX local memory: A8R8G8B8, half floats, or block compressed.

Pixels are u32 0xAARRGGBB (in memory A, R, G, B: the RSX texture format, and what the system PNG /
JPEG decoders write). Creating writes the texels with the PPU; textures are load-time objects, not
per-frame ones. Release a texture only when the GPU no longer reads it: after Renderer::finish(), or
in Application::onShutdown (the GPU is idle by then).
*/
class Texture {
public:
	static constexpr u32 kMaxSize = 4096;	/*!< \brief Texels per side at most. */
	static constexpr u32 kMaxLevels = 13;	/*!< \brief Mip levels at most: 4096 down to 1. */

	/*! \brief Creates an empty object. */
	Texture() = default;
	/*! \brief Frees the memory, as release(). */
	~Texture();

	Texture(const Texture &) = delete;				/*!< \brief Not copyable. */
	Texture &operator=(const Texture &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates a texture from pixels, which may be freed afterwards.

	\param pixels width x height pixels 0xAARRGGBB, rows top to bottom.
	\param width The width, up to kMaxSize.
	\param height The height, up to kMaxSize.
	\param options Mip levels, layout, compression and sampler.
	\return Result::Ok, ErrInvalidArgument, ErrRsxAlloc or ErrOutOfMemory.
	*/
	Result create(const u32 *pixels, u32 width, u32 height, const TextureOptions &options = TextureOptions());

	/*! \brief Creates a texture from a decoded image, which may be released afterwards.

	\param image The image.
	\param options Mip levels, layout, compression and sampler.
	\return As the other create().
	*/
	Result create(const Image &image, const TextureOptions &options = TextureOptions());

	/*! \brief Creates a texture with every mip level given.

	\param levels levels[i] is max(1, width >> i) x max(1, height >> i) pixels 0xAARRGGBB.
	\param levelCount 1 to kMaxLevels.
	\param width The width of level 0.
	\param height The height of level 0.
	\param layout Auto picks swizzled for power-of-two sizes.
	\param sampler How it is sampled.
	\param compression Whether it is compressed.
	\return Result::Ok, ErrInvalidArgument or ErrRsxAlloc.
	*/
	Result createWithLevels(const u32 *const *levels, u32 levelCount, u32 width, u32 height,
							TextureLayout layout = TextureLayout::Auto, const Sampler &sampler = Sampler(),
							TextureCompression compression = TextureCompression::None);

	/*! \brief Creates a texture from compressed blocks, e.g. a DDS file's.

	\param format Dxt1, Dxt3 or Dxt5.
	\param levels levels[i] holds level i, max(1, width >> i) x max(1, height >> i) texels, as rows
	of 4x4 blocks from the top, each row ceil(w / 4) blocks, without padding.
	\param levelCount 1 to kMaxLevels.
	\param width The width of level 0 in texels.
	\param height The height of level 0 in texels.
	\param layout As for createWithLevels().
	\param sampler How it is sampled.
	\return Result::Ok, ErrInvalidArgument or ErrRsxAlloc.
	*/
	Result createCompressed(TextureFormat format, const void *const *levels, u32 levelCount, u32 width, u32 height,
							TextureLayout layout = TextureLayout::Auto, const Sampler &sampler = Sampler());

	/*! \brief Creates a cube map: a samplerCUBE in the shader, sampled with texCUBE(map,
	direction).

	Each face is laid out as OpenGL's cube maps are: rows top to bottom, +X seen from the centre
	with -Z to the right and +Y up, +Z with +X to the right, +Y with +X to the right and +Z down.
	Swizzled. Wrap modes do not apply: a cube map clamps at its faces' edges.

	\param faces Six square faces of pixels 0xAARRGGBB, in the order +X, -X, +Y, -Y, +Z, -Z.
	\param size The faces' width and height, a power of two.
	\param options As for create(); layout Linear is refused.
	\return Result::Ok, ErrInvalidArgument, ErrRsxAlloc or ErrOutOfMemory.
	*/
	Result createCube(const u32 *const faces[6], u32 size, const TextureOptions &options = TextureOptions());

	/*! \brief Creates a cube map with float texels (Half4: values beyond 1, a sky with a bright
	sun).

	\param faces As for createCube(), each face size x size texels of 4 floats, r, g, b, a.
	\param size The faces' width and height, a power of two.
	\param mipmaps Build the full mip chain.
	\param sampler How it is sampled.
	\return As createCube().
	*/
	Result createCubeHalf(const f32 *const faces[6], u32 size, bool mipmaps = true,
						  const Sampler &sampler = Sampler());
	/*! \brief Returns whether it is a cube map. */
	bool cube() const { return faces_ == 6; }

	/*! \brief Creates a render target: linear, one level, all zero until rendered.

	Renderer::setRenderTarget draws into it; bind() samples it (default sampler: nearest, clamped).

	\param width The width: the renderer's, or as Renderer::setRenderTarget allows. Depth24: any
	size up to 4096.
	\param height The height, as the width.
	\param pitch Bytes per row: Argb8 the renderer's surfacePitch(); Half4 at least width * 8,
	Depth24 at least width * 4 (gcmGetTiledPitchSize() of that gives one the tile unit supports).
	\param tiled In a tile region of its own, which the RSX draws into and reads much faster than
	linear memory; falls back to linear when no tile region is free or the pitch is not one the tile
	unit supports.
	\param bank The tile region's memory bank, 0 to 3.
	\param format Argb8, Half4 or Depth24.
	\return Result::Ok, ErrInvalidArgument or ErrRsxAlloc.
	*/
	Result createRenderTarget(u32 width, u32 height, u32 pitch, bool tiled = false, u8 bank = 0,
							  TextureFormat format = TextureFormat::Argb8);
	/*! \brief Returns whether it is a render target in a tile region. */
	bool tiled() const { return tile_ >= 0; }

	/*! \brief Creates a texture in RSX-visible main memory (Renderer::allocHostMemory), for pixels
	the PPU or the SPUs write.

	Linear, one level, texels at data() in rows of pitch() bytes (width * bytesPerTexel());
	undefined until written. The RSX reads main memory more slowly than its local memory. Call
	Renderer::invalidateTextureCache() after rewriting it, before the GPU samples it again.

	\param renderer The renderer whose host memory is used; it must outlive the texture.
	\param width The width, a multiple of 16.
	\param height The height.
	\param format What a texel holds (Argb8: words 0xAARRGGBB).
	\return Result::Ok, ErrInvalidArgument or ErrHostAlloc.
	*/
	Result createInHostMemory(Renderer &renderer, u32 width, u32 height,
							  TextureFormat format = TextureFormat::Argb8);
	/*! \brief Returns whether it is in main memory (createInHostMemory()). */
	bool inHostMemory() const { return host_ != nullptr; }
	/*! \brief Returns the texels of a texture in main memory; nullptr for the others. */
	void *data() const { return host_ ? data_ : nullptr; }

	/*! \brief Copies a linear texture's level 0, for debugging: the PPU reads RSX local memory
	slowly.

	Call it when the GPU no longer writes the texture (Renderer::finish()).

	\param out Receives height rows of width * bytesPerTexel() bytes, top to bottom, without
	padding.
	\return False for swizzled and compressed textures, and in builds without NUCLEUS_PROFILE
	(profile.hpp).
	*/
	bool readTexels(void *out) const;

	/*! \brief Frees the memory. The GPU must no longer read it. */
	void release();

	/*! \brief Returns whether a texture was created. */
	bool valid() const { return data_ != nullptr; }
	/*! \brief Returns level 0's offset in RSX local memory. */
	u32 offset() const { return offset_; }
	/*! \brief Returns the bytes per row of level 0; of block rows (4 texel rows) when compressed. */
	u32 pitch() const { return pitch_; }
	/*! \brief Returns the width in texels. */
	u32 width() const { return width_; }
	/*! \brief Returns the height in texels. */
	u32 height() const { return height_; }
	/*! \brief Returns the number of mip levels. */
	u32 levels() const { return levels_; }
	/*! \brief Returns whether its texels are in Z order. */
	bool swizzled() const { return swizzled_; }
	/*! \brief Returns what a texel holds. */
	TextureFormat format() const { return format_; }
	/*! \brief Returns whether it is block compressed. */
	bool compressed() const { return isCompressed(format_); }
	/*! \brief Returns the size of a texel in bytes; 0 for compressed formats. */
	u32 bytesPerTexel() const
	{
		return format_ == TextureFormat::Half4 ? 8 : format_ == TextureFormat::Argb8 || format_ == TextureFormat::Depth24 ? 4 : 0;
	}

	/*! \brief Whether a format is block compressed.

	\param f The format.
	\return True for Dxt1, Dxt3 and Dxt5.
	*/
	static bool isCompressed(TextureFormat f)
	{
		return f == TextureFormat::Dxt1 || f == TextureFormat::Dxt3 || f == TextureFormat::Dxt5;
	}
	/*! \brief Returns the memory it takes, all levels and faces. */
	u32 sizeInBytes() const { return size_; }

	/*! \brief Returns how it is sampled, to be changed freely; the next bind() applies it. */
	Sampler &sampler() { return sampler_; }
	/*! \brief Returns how it is sampled. */
	const Sampler &sampler() const { return sampler_; }

	/*! \brief Binds the texture to a fragment texture unit.

	Skipped when the unit already holds this texture with the same sampler.

	\param renderer The renderer, inside a frame.
	\param unit The unit (ShaderProgram::textureUnit).
	\param biased The shader reads each 8-bit channel c as 2c - 1, from -1 to 1 (the texture unit's
	biased remap; normal maps).
	*/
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

/*! \brief Texture files, and procedural textures for tests and placeholders.

Those that create a texture return Result::Ok, ErrInvalidArgument, ErrOutOfMemory or ErrRsxAlloc.
*/
namespace Textures {

/*! \brief Creates a checkerboard.

\param texture Receives it.
\param size Pixels per side, a power of two.
\param cells Squares per side.
\param a The first square's colour.
\param b The other colour.
\param options As for Texture::create.
\return Result::Ok or an error, as above.
*/
Result createChecker(Texture &texture, u32 size, u32 cells, const Color &a, const Color &b,
					 const TextureOptions &options = TextureOptions());

/*! \brief Creates a grid of lines.

\param texture Receives it.
\param width The width in pixels.
\param height The height in pixels.
\param spacing Pixels from one line to the next.
\param lineWidth The lines' width in pixels.
\param background The colour between the lines.
\param line The lines' colour.
\param options As for Texture::create.
\return Result::Ok or an error, as above.
*/
Result createGrid(Texture &texture, u32 width, u32 height, u32 spacing, u32 lineWidth, const Color &background,
				  const Color &line, const TextureOptions &options = TextureOptions());

/*! \brief Creates a particle sprite (ParticleSystem): white, with alpha falling off towards the
edge.

\param texture Receives it.
\param size Pixels per side, a power of two.
\param hardness The part of the radius with alpha 1, 0 to 0.95; from there it falls smoothly to 0 at
the edge.
\param options As for Texture::create.
\return Result::Ok or an error, as above.
*/
Result createParticle(Texture &texture, u32 size, f32 hardness = 0.0f,
					  const TextureOptions &options = TextureOptions());

/*! \brief Creates a normal map (Material::normalMap: rgb = n * 0.5 + 0.5, green up the image) from
a height field.

\param texture Receives it.
\param heights width x height values, row by row from the top; they wrap around at the edges.
\param width The width in pixels.
\param height The height in pixels.
\param strength The slope of a height step of 1 between neighbouring pixels.
\param options As for Texture::create.
\return Result::Ok or an error, as above.
*/
Result createNormalMap(Texture &texture, const f32 *heights, u32 width, u32 height, f32 strength,
					   const TextureOptions &options = TextureOptions());

/*! \brief Creates a texture from a PNG, JPEG or DDS file in memory; the format is told by the
data's signature.

PNG and JPEG are decoded (see Image). A DDS file's compressed blocks (DXT1, DXT3 or DXT5) are taken
as they are, with the mip levels the file has: none are built, TextureOptions::mipmaps false keeps
only level 0, and TextureOptions::compression does not apply.

\param texture Receives it.
\param data The file's contents.
\param size Its size in bytes.
\param options As for Texture::create.
\return Result::Ok, or an error of Image::load, Texture::create or Texture::createCompressed;
ErrInvalidData for a DDS file it cannot use.
*/
Result load(Texture &texture, const void *data, u32 size, const TextureOptions &options = TextureOptions());

/*! \brief Creates a texture from a PNG, JPEG or DDS file, as load().

\param texture Receives it.
\param path The file (up to 64 MB), e.g. "/dev_hdd0/game/\<id\>/USRDIR/stone.dds".
\param options As for Texture::create.
\return As load(), or ErrFileRead.
*/
Result loadFile(Texture &texture, const char *path, const TextureOptions &options = TextureOptions());

/*! \brief What createSky() paints. */
struct SkyDesc {
	Color zenith = Color(0.10f, 0.22f, 0.55f);	/*!< \brief The colour straight up. */
	Color horizon = Color(0.62f, 0.70f, 0.82f);	/*!< \brief The colour at the horizon. */
	Color ground = Color(0.18f, 0.17f, 0.16f);	/*!< \brief The colour straight down. */
	/*! \brief Towards the sun, in world space; all 0: no sun. */
	f32 sunDirection[3] = { -0.35f, 0.6f, -0.7f };
	Color sun = Color(1.0f, 0.95f, 0.85f);	/*!< \brief The sun's colour. */
	f32 sunIntensity = 16.0f;				/*!< \brief The disc's brightness: well above 1, it blooms. */
	f32 sunRadius = 1.5f;					/*!< \brief The disc's radius in degrees. */
	f32 glow = 0.4f;						/*!< \brief The glow around the sun, at the disc's edge. */
	/*! \brief How quickly the glow fades with the angle (larger: a smaller glow). */
	f32 glowFalloff = 24.0f;

	/*! \brief Half floats: the sun stays brighter than 1 and blooms.

	False: A8R8G8B8, everything clamped to 1, for reflections (Scene::setEnvironment): a quarter of
	the cost per texel fetched.
	*/
	bool halfFloat = true;
};

/*! \brief Creates a sky cube map (Scene::setSky, Scene::setEnvironment), with mip levels.

A gradient from the horizon to the zenith above, to the ground below, and a sun with a glow around
it.

\param texture Receives it.
\param size The faces' width and height, a power of two.
\param desc The sky's colours and sun.
\return Result::Ok or an error, as above.
*/
Result createSky(Texture &texture, u32 size, const SkyDesc &desc = SkyDesc());

/*! \brief Creates a texture with every mip level a different solid colour, which shows the level
the RSX samples.

Red, orange, yellow, green, cyan, blue, purple, magenta, white, then grey.

\param texture Receives it.
\param width The width of level 0.
\param height The height of level 0.
\param layout The texels' order in memory.
\param sampler How it is sampled.
\param compression Whether it is compressed.
\return Result::Ok or an error, as above.
*/
Result createMipLevelTest(Texture &texture, u32 width, u32 height, TextureLayout layout = TextureLayout::Auto,
						  const Sampler &sampler = Sampler(),
						  TextureCompression compression = TextureCompression::None);

/*! \brief Compresses pixels into blocks, as Texture::createCompressed takes them.

\param pixels width x height pixels 0xAARRGGBB.
\param width The width in pixels.
\param height The height in pixels.
\param format Dxt1 or Dxt5.
\param out Receives rows of ceil(width / 4) blocks: ceil(width / 4) * ceil(height / 4) * (8 or 16)
bytes. Edge blocks repeat the last texels.
*/
void compress(const u32 *pixels, u32 width, u32 height, TextureFormat format, void *out);

} // namespace Textures

} // namespace nucleus

#endif
