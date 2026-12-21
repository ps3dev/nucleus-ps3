#include <nucleus/texture.hpp>

#include <rsx/rsx.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <nucleus/image.hpp>
#include <nucleus/renderer.hpp>

namespace nucleus {

namespace {

constexpr u32 kTextureAlignment = 128;
constexpr u32 kLinearPitchAlignment = 64;

bool isPowerOfTwo(u32 v) { return v && !(v & (v - 1)); }

u32 log2u(u32 v)
{
	u32 r = 0;
	while (v >>= 1)
		++r;
	return r;
}

u32 levelSize(u32 size, u32 level)
{
	const u32 s = size >> level;
	return s ? s : 1;
}

// Levels in a full chain: down to 1 x 1.
u32 fullLevelCount(u32 width, u32 height)
{
	return log2u(width > height ? width : height) + 1;
}

// Index of texel (x, y) in a swizzled (Z order) level of 2^lw x 2^lh texels: x and y bits
// interleave from bit 0 (x first) while both have bits left, then the larger side's bits follow.
u32 swizzleIndex(u32 x, u32 y, u32 lw, u32 lh)
{
	const u32 common = lw < lh ? lw : lh;
	u32 index = 0;
	u32 bit = 0;
	for (u32 i = 0; i < common; ++i) {
		index |= ((x >> i) & 1u) << bit++;
		index |= ((y >> i) & 1u) << bit++;
	}
	for (u32 i = common; i < lw; ++i)
		index |= ((x >> i) & 1u) << bit++;
	for (u32 i = common; i < lh; ++i)
		index |= ((y >> i) & 1u) << bit++;
	return index;
}

u32 average4(u32 a, u32 b, u32 c, u32 d)
{
	u32 out = 0;
	for (u32 shift = 0; shift < 32; shift += 8) {
		const u32 sum = ((a >> shift) & 0xff) + ((b >> shift) & 0xff) + ((c >> shift) & 0xff) + ((d >> shift) & 0xff);
		out |= ((sum + 2) >> 2) << shift;
	}
	return out;
}

// Next mip level: each texel averages the 2 x 2 texels above it (2 x 1 or 1 x 2 once a side is 1).
void downsample(const u32 *src, u32 sw, u32 sh, u32 *dst)
{
	const u32 dw = sw > 1 ? sw / 2 : 1;
	const u32 dh = sh > 1 ? sh / 2 : 1;
	for (u32 y = 0; y < dh; ++y) {
		const u32 y0 = sh > 1 ? 2 * y : 0;
		const u32 y1 = sh > 1 ? 2 * y + 1 : 0;
		for (u32 x = 0; x < dw; ++x) {
			const u32 x0 = sw > 1 ? 2 * x : 0;
			const u32 x1 = sw > 1 ? 2 * x + 1 : 0;
			dst[y * dw + x] = average4(src[y0 * sw + x0], src[y0 * sw + x1], src[y1 * sw + x0], src[y1 * sw + x1]);
		}
	}
}

u32 toARGB(const Color &c)
{
	return (u32(Color::toByte(c.a)) << 24) | (u32(Color::toByte(c.r)) << 16) | (u32(Color::toByte(c.g)) << 8) |
		   u32(Color::toByte(c.b));
}

u8 gcmFilterMin(TextureFilter f)
{
	switch (f) {
	case TextureFilter::Nearest:	return GCM_TEXTURE_NEAREST_MIPMAP_NEAREST;
	case TextureFilter::Bilinear:	return GCM_TEXTURE_LINEAR_MIPMAP_NEAREST;
	case TextureFilter::Trilinear:	return GCM_TEXTURE_LINEAR_MIPMAP_LINEAR;
	}
	return GCM_TEXTURE_LINEAR_MIPMAP_LINEAR;
}

u8 gcmWrap(TextureWrap w)
{
	switch (w) {
	case TextureWrap::Repeat:	return GCM_TEXTURE_REPEAT;
	case TextureWrap::Mirror:	return GCM_TEXTURE_MIRRORED_REPEAT;
	case TextureWrap::Clamp:	return GCM_TEXTURE_CLAMP_TO_EDGE;
	}
	return GCM_TEXTURE_REPEAT;
}

u8 gcmAniso(u8 a)
{
	if (a >= 16) return GCM_TEXTURE_MAX_ANISO_16;
	if (a >= 12) return GCM_TEXTURE_MAX_ANISO_12;
	if (a >= 10) return GCM_TEXTURE_MAX_ANISO_10;
	if (a >= 8) return GCM_TEXTURE_MAX_ANISO_8;
	if (a >= 6) return GCM_TEXTURE_MAX_ANISO_6;
	if (a >= 4) return GCM_TEXTURE_MAX_ANISO_4;
	if (a >= 2) return GCM_TEXTURE_MAX_ANISO_2;
	return GCM_TEXTURE_MAX_ANISO_1;
}

u32 samplerBits(const Sampler &s)
{
	return u32(s.filter) | (u32(s.wrapU) << 4) | (u32(s.wrapV) << 8) | (u32(gcmAniso(s.maxAnisotropy)) << 12);
}

u32 nextTextureId()
{
	static u32 next = 1;
	const u32 id = next++;
	if (next == 0)
		next = 1;
	return id;
}

// R, G, B, A in Color order -> identity remap of the A8R8G8B8 texel into the shader's rgba.
constexpr u32 kIdentityRemap =
	(GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_B_SHIFT) |
	(GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_G_SHIFT) |
	(GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_R_SHIFT) |
	(GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_A_SHIFT) |
	(GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_B_SHIFT) |
	(GCM_TEXTURE_REMAP_COLOR_G << GCM_TEXTURE_REMAP_COLOR_G_SHIFT) |
	(GCM_TEXTURE_REMAP_COLOR_R << GCM_TEXTURE_REMAP_COLOR_R_SHIFT) |
	(GCM_TEXTURE_REMAP_COLOR_A << GCM_TEXTURE_REMAP_COLOR_A_SHIFT);

} // namespace

Texture::~Texture()
{
	release();
}

void Texture::release()
{
	if (tile_ >= 0) {
		gcmUnbindTile(static_cast<u8>(tile_));
		Renderer::releaseTile(tile_);
		tile_ = -1;
	}
	if (data_ && host_)
		host_->freeHostMemory(data_);
	else if (data_)
		rsxFree(data_);
	data_ = nullptr;
	host_ = nullptr;
	offset_ = 0;
	size_ = 0;
	width_ = height_ = pitch_ = levels_ = 0;
	id_ = 0;
	swizzled_ = false;
	format_ = TextureFormat::Argb8;
}

Result Texture::allocate(u32 width, u32 height, u32 levelCount, bool swizzled)
{
	release();

	u32 size = 0;
	u32 pitch = 0;
	if (swizzled) {
		// Levels packed one after the other.
		for (u32 i = 0; i < levelCount; ++i) {
			levelOffset_[i] = size;
			size += levelSize(width, i) * levelSize(height, i) * 4;
		}
	} else {
		// Every level at the base pitch, each starting below the previous one.
		pitch = (width * 4 + kLinearPitchAlignment - 1) & ~(kLinearPitchAlignment - 1);
		u32 rows = 0;
		for (u32 i = 0; i < levelCount; ++i) {
			levelOffset_[i] = rows * pitch;
			rows += levelSize(height, i);
		}
		size = rows * pitch;
	}

	data_ = rsxMemalign(kTextureAlignment, size);
	if (!data_)
		return Result::ErrRsxAlloc;
	if (rsxAddressToOffset(data_, &offset_) != 0) {
		rsxFree(data_);
		data_ = nullptr;
		return Result::ErrRsxAlloc;
	}

	size_ = size;
	width_ = width;
	height_ = height;
	pitch_ = pitch;
	levels_ = levelCount;
	swizzled_ = swizzled;
	id_ = nextTextureId();
	return Result::Ok;
}

void Texture::writeLevel(u32 level, const u32 *pixels)
{
	const u32 w = levelSize(width_, level);
	const u32 h = levelSize(height_, level);
	u8 *base = static_cast<u8 *>(data_) + levelOffset_[level];

	if (swizzled_) {
		u32 *dst = reinterpret_cast<u32 *>(base);
		const u32 lw = log2u(w), lh = log2u(h);
		for (u32 y = 0; y < h; ++y)
			for (u32 x = 0; x < w; ++x)
				dst[swizzleIndex(x, y, lw, lh)] = pixels[y * w + x];
	} else {
		for (u32 y = 0; y < h; ++y)
			memcpy(base + y * pitch_, pixels + y * w, w * 4);
	}
}

Result Texture::create(const u32 *pixels, u32 width, u32 height, const TextureOptions &options)
{
	if (!pixels || width == 0 || height == 0 || width > kMaxSize || height > kMaxSize)
		return Result::ErrInvalidArgument;

	const bool pot = isPowerOfTwo(width) && isPowerOfTwo(height);
	bool swizzled;
	switch (options.layout) {
	case TextureLayout::Swizzled:
		if (!pot)
			return Result::ErrInvalidArgument;
		swizzled = true;
		break;
	case TextureLayout::Linear:
		swizzled = false;
		break;
	case TextureLayout::Auto:
	default:
		swizzled = pot;
		break;
	}

	const u32 levelCount = options.mipmaps ? fullLevelCount(width, height) : 1;
	Result r = allocate(width, height, levelCount, swizzled);
	if (!ok(r))
		return r;
	sampler_ = options.sampler;

	writeLevel(0, pixels);
	if (levelCount > 1) {
		// Two scratch levels, ping-ponged: each level is built from the one above it.
		const u32 halfBytes = levelSize(width, 1) * levelSize(height, 1) * 4;
		u32 *a = static_cast<u32 *>(malloc(halfBytes));
		u32 *b = static_cast<u32 *>(malloc(halfBytes));
		if (!a || !b) {
			free(a);
			free(b);
			release();
			return Result::ErrOutOfMemory;
		}
		const u32 *src = pixels;
		u32 *dst = a;
		for (u32 i = 1; i < levelCount; ++i) {
			downsample(src, levelSize(width, i - 1), levelSize(height, i - 1), dst);
			writeLevel(i, dst);
			src = dst;
			dst = dst == a ? b : a;
		}
		free(a);
		free(b);
	}
	return Result::Ok;
}

Result Texture::create(const Image &image, const TextureOptions &options)
{
	if (!image.valid())
		return Result::ErrInvalidArgument;
	return create(image.pixels(), image.width(), image.height(), options);
}

Result Texture::createWithLevels(const u32 *const *levels, u32 levelCount, u32 width, u32 height,
								 TextureLayout layout, const Sampler &sampler)
{
	if (!levels || levelCount == 0 || levelCount > kMaxLevels || width == 0 || height == 0 || width > kMaxSize ||
		height > kMaxSize || levelCount > fullLevelCount(width, height))
		return Result::ErrInvalidArgument;
	for (u32 i = 0; i < levelCount; ++i)
		if (!levels[i])
			return Result::ErrInvalidArgument;

	const bool pot = isPowerOfTwo(width) && isPowerOfTwo(height);
	const bool swizzled = layout == TextureLayout::Swizzled || (layout == TextureLayout::Auto && pot);
	if (swizzled && !pot)
		return Result::ErrInvalidArgument;

	Result r = allocate(width, height, levelCount, swizzled);
	if (!ok(r))
		return r;
	sampler_ = sampler;
	for (u32 i = 0; i < levelCount; ++i)
		writeLevel(i, levels[i]);
	return Result::Ok;
}

Result Texture::createRenderTarget(u32 width, u32 height, u32 pitch, bool tiled, u8 bank, TextureFormat format)
{
	const u32 texel = format == TextureFormat::Half4 ? 8 : 4;
	if (width == 0 || height == 0 || width > kMaxSize || height > kMaxSize || pitch < width * texel ||
		pitch % 64 != 0 || bank > 3)
		return Result::ErrInvalidArgument;
	release();
	s32 tile = tiled && gcmGetTiledPitchSize(pitch) == pitch ? Renderer::acquireTile() : -1;
	// A tile region starts on a 64 KiB boundary and covers whole 64 KiB blocks, and the RSX
	// draws into it in groups of 32 lines: its size is pitch x the height rounded up to 32
	// lines, or the last group writes past the end.
	const u32 tiledRows = (height + 31) & ~31u;
	const u32 size = tile >= 0 ? (pitch * tiledRows + GCM_TILE_ALIGN_OFFSET - 1) / GCM_TILE_ALIGN_OFFSET *
									 GCM_TILE_ALIGN_OFFSET
							   : pitch * height;
	data_ = rsxMemalign(tile >= 0 ? GCM_TILE_ALIGN_OFFSET : kTextureAlignment, size);
	if (!data_ || rsxAddressToOffset(data_, &offset_) != 0) {
		if (data_)
			rsxFree(data_);
		data_ = nullptr;
		Renderer::releaseTile(tile);
		return Result::ErrRsxAlloc;
	}
	if (tile >= 0) {
		if (gcmSetTileInfo(static_cast<u8>(tile), GCM_LOCATION_RSX, offset_, size, pitch, GCM_COMPMODE_DISABLED, 0,
						   bank) == 0 &&
			gcmBindTile(static_cast<u8>(tile)) == 0) {
			tile_ = static_cast<s8>(tile);
		} else {
			Renderer::releaseTile(tile);	// stays linear
		}
	}
	size_ = size;
	width_ = width;
	height_ = height;
	pitch_ = pitch;
	levels_ = 1;
	levelOffset_[0] = 0;
	swizzled_ = false;
	format_ = format;
	id_ = nextTextureId();
	sampler_ = Sampler();
	sampler_.filter = TextureFilter::Nearest;
	sampler_.wrapU = sampler_.wrapV = TextureWrap::Clamp;
	return Result::Ok;
}

Result Texture::createInHostMemory(Renderer &renderer, u32 width, u32 height, TextureFormat format)
{
	release();
	if (width == 0 || height == 0 || width > kMaxSize || height > kMaxSize || (width & 15))
		return Result::ErrInvalidArgument;
	const u32 pitch = width * (format == TextureFormat::Half4 ? 8 : 4);
	const u32 size = pitch * height;
	data_ = renderer.allocHostMemory(size, 128);
	if (!data_)
		return Result::ErrHostAlloc;
	if (rsxAddressToOffset(data_, &offset_) != 0) {
		renderer.freeHostMemory(data_);
		data_ = nullptr;
		return Result::ErrHostAlloc;
	}
	host_ = &renderer;
	size_ = size;
	width_ = width;
	height_ = height;
	pitch_ = pitch;
	levels_ = 1;
	levelOffset_[0] = 0;
	swizzled_ = false;
	format_ = format;
	id_ = nextTextureId();
	sampler_ = Sampler();
	sampler_.filter = TextureFilter::Bilinear;
	sampler_.wrapU = sampler_.wrapV = TextureWrap::Clamp;
	return Result::Ok;
}

bool Texture::readTexels(void *out) const
{
#ifdef NUCLEUS_DEBUG
	if (!data_ || swizzled_ || !out)
		return false;
	const u32 row = width_ * bytesPerTexel();
	for (u32 y = 0; y < height_; ++y)
		memcpy(static_cast<u8 *>(out) + y * row, static_cast<const u8 *>(data_) + y * pitch_, row);
	return true;
#else
	(void)out;
	return false;
#endif
}

void Texture::bind(Renderer &renderer, u32 unit, bool biased) const
{
	if (!data_ || unit >= Renderer::kTextureUnits)
		return;
	const u64 key = (u64(id_) << 32) | samplerBits(sampler_) | (biased ? 1u << 31 : 0u);
	if (renderer.textureBindingMatches(unit, key))
		return;

	gcmContextData *ctx = renderer.context();
	const u8 u = static_cast<u8>(unit);

	gcmTexture tex = {};
	tex.format = (format_ == TextureFormat::Half4	  ? GCM_TEXTURE_FORMAT_W16_Z16_Y16_X16_FLOAT
				  : format_ == TextureFormat::Depth24 ? GCM_TEXTURE_FORMAT_DEPTH24_D8
													  : GCM_TEXTURE_FORMAT_A8R8G8B8) |
				 (swizzled_ ? GCM_TEXTURE_FORMAT_SWZ : GCM_TEXTURE_FORMAT_LIN);
	tex.mipmap = static_cast<u8>(levels_);
	tex.dimension = GCM_TEXTURE_DIMS_2D;
	tex.cubemap = GCM_FALSE;
	tex.remap = kIdentityRemap;
	tex.width = static_cast<u16>(width_);
	tex.height = static_cast<u16>(height_);
	tex.depth = 1;
	tex.location = host_ ? GCM_LOCATION_CELL : GCM_LOCATION_RSX;
	tex.pitch = swizzled_ ? width_ * 4 : pitch_;
	tex.offset = offset_;
	rsxLoadTexture(ctx, u, &tex);

	// LOD in 4.8 fixed point: all levels the texture has.
	rsxTextureControl(ctx, u, GCM_TRUE, 0, static_cast<u16>((levels_ - 1) << 8), gcmAniso(sampler_.maxAnisotropy));
	const u8 mag = sampler_.filter == TextureFilter::Nearest ? GCM_TEXTURE_NEAREST : GCM_TEXTURE_LINEAR;
	rsxTextureFilter(ctx, u, 0, gcmFilterMin(sampler_.filter), mag, GCM_TEXTURE_CONVOLUTION_QUINCUNX);
	// A depth texture compares: lit (1) where the reference is at most the stored depth. The
	// RSX tests "stored FUNC reference" (measured), hence GEQUAL.
	rsxTextureWrapMode(ctx, u, gcmWrap(sampler_.wrapU), gcmWrap(sampler_.wrapV), GCM_TEXTURE_CLAMP_TO_EDGE,
					   biased ? GCM_TEXTURE_UNSIGNED_REMAP_BIASED : GCM_TEXTURE_UNSIGNED_REMAP_NORMAL,
					   format_ == TextureFormat::Depth24 ? GCM_TEXTURE_ZFUNC_GEQUAL : GCM_TEXTURE_ZFUNC_LESS, 0);

	renderer.setTextureBinding(unit, key);
}

namespace Textures {

namespace {

// Allocates width x height scratch pixels, fills them, creates the texture.
template <typename Fill>
Result createFilled(Texture &texture, u32 width, u32 height, const TextureOptions &options, Fill fill)
{
	if (width == 0 || height == 0 || width > Texture::kMaxSize || height > Texture::kMaxSize)
		return Result::ErrInvalidArgument;
	u32 *pixels = static_cast<u32 *>(malloc(width * height * 4));
	if (!pixels)
		return Result::ErrOutOfMemory;
	for (u32 y = 0; y < height; ++y)
		for (u32 x = 0; x < width; ++x)
			pixels[y * width + x] = fill(x, y);
	const Result r = texture.create(pixels, width, height, options);
	free(pixels);
	return r;
}

} // namespace

Result createChecker(Texture &texture, u32 size, u32 cells, const Color &a, const Color &b,
					 const TextureOptions &options)
{
	if (!isPowerOfTwo(size) || cells == 0 || cells > size)
		return Result::ErrInvalidArgument;
	const u32 ca = toARGB(a), cb = toARGB(b);
	const u32 cell = size / cells;
	return createFilled(texture, size, size, options,
						[=](u32 x, u32 y) { return ((x / cell) + (y / cell)) & 1 ? cb : ca; });
}

Result createGrid(Texture &texture, u32 width, u32 height, u32 spacing, u32 lineWidth, const Color &background,
				  const Color &line, const TextureOptions &options)
{
	if (spacing == 0 || lineWidth == 0 || lineWidth >= spacing)
		return Result::ErrInvalidArgument;
	const u32 bg = toARGB(background), fg = toARGB(line);
	return createFilled(texture, width, height, options,
						[=](u32 x, u32 y) { return (x % spacing) < lineWidth || (y % spacing) < lineWidth ? fg : bg; });
}

Result createNormalMap(Texture &texture, const f32 *heights, u32 width, u32 height, f32 strength,
					   const TextureOptions &options)
{
	if (!heights)
		return Result::ErrInvalidArgument;
	const auto at = [=](u32 x, u32 y) { return heights[(y % height) * width + x % width]; };
	return createFilled(texture, width, height, options, [=](u32 x, u32 y) {
		// Central differences; y grows down the image, the normal's y points up it.
		const f32 dx = (at(x + 1, y) - at(x + width - 1, y)) * 0.5f * strength;
		const f32 dy = (at(x, y + 1) - at(x, y + height - 1)) * 0.5f * strength;
		const f32 inv = 1.0f / sqrtf(dx * dx + dy * dy + 1.0f);
		const auto channel = [](f32 c) { return static_cast<u32>((c * 0.5f + 0.5f) * 255.0f + 0.5f); };
		return 0xff000000u | channel(-dx * inv) << 16 | channel(dy * inv) << 8 | channel(inv);
	});
}

Result load(Texture &texture, const void *data, u32 size, const TextureOptions &options)
{
	Image image;
	const Result r = image.load(data, size);
	return ok(r) ? texture.create(image, options) : r;
}

Result loadFile(Texture &texture, const char *path, const TextureOptions &options)
{
	Image image;
	const Result r = image.loadFile(path);
	return ok(r) ? texture.create(image, options) : r;
}

Result createMipLevelTest(Texture &texture, u32 width, u32 height, TextureLayout layout, const Sampler &sampler)
{
	static const Color kLevelColors[] = {
		Color(1.0f, 0.0f, 0.0f), Color(1.0f, 0.5f, 0.0f), Color(1.0f, 1.0f, 0.0f), Color(0.0f, 1.0f, 0.0f),
		Color(0.0f, 1.0f, 1.0f), Color(0.0f, 0.0f, 1.0f), Color(0.5f, 0.0f, 1.0f), Color(1.0f, 0.0f, 1.0f),
		Color(1.0f, 1.0f, 1.0f),
	};
	constexpr u32 kColorCount = sizeof(kLevelColors) / sizeof(kLevelColors[0]);

	if (width == 0 || height == 0 || width > Texture::kMaxSize || height > Texture::kMaxSize)
		return Result::ErrInvalidArgument;
	const u32 levelCount = fullLevelCount(width, height);
	u32 *storage = static_cast<u32 *>(malloc(width * height * 4 * 2));	// all levels fit in 2 x level 0
	if (!storage)
		return Result::ErrOutOfMemory;

	const u32 *levels[Texture::kMaxLevels];
	u32 *p = storage;
	for (u32 i = 0; i < levelCount; ++i) {
		const u32 n = levelSize(width, i) * levelSize(height, i);
		const u32 c = toARGB(i < kColorCount ? kLevelColors[i] : Color(0.5f, 0.5f, 0.5f));
		for (u32 t = 0; t < n; ++t)
			p[t] = c;
		levels[i] = p;
		p += n;
	}
	const Result r = texture.createWithLevels(levels, levelCount, width, height, layout, sampler);
	free(storage);
	return r;
}

} // namespace Textures

} // namespace nucleus
