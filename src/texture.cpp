#include <nucleus/texture.hpp>

#include <rsx/rsx.h>

#include <math.h>
#include <stdio.h>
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

// Float to half, rounded to nearest; out of range to infinity, tiny values to zero.
u16 toHalf(f32 f)
{
	u32 x;
	memcpy(&x, &f, 4);
	const u32 sign = (x >> 16) & 0x8000u;
	const s32 exp = static_cast<s32>((x >> 23) & 0xff) - 127 + 15;
	u32 mant = x & 0x7fffffu;
	if (((x >> 23) & 0xff) == 0xff)
		return static_cast<u16>(sign | 0x7c00u | (mant ? 0x200u : 0u));
	if (exp >= 31)
		return static_cast<u16>(sign | 0x7c00u);
	if (exp <= 0) {
		if (exp < -10)
			return static_cast<u16>(sign);
		mant |= 0x800000u;
		const u32 shift = static_cast<u32>(14 - exp);
		return static_cast<u16>(sign | ((mant + (1u << (shift - 1))) >> shift));
	}
	return static_cast<u16>(sign | ((static_cast<u32>(exp) << 10) + ((mant + 0x1000u) >> 13)));
}

// Next mip level of float RGBA texels, as downsample().
void downsampleFloat(const f32 *src, u32 sw, u32 sh, f32 *dst)
{
	const u32 dw = sw > 1 ? sw / 2 : 1;
	const u32 dh = sh > 1 ? sh / 2 : 1;
	for (u32 y = 0; y < dh; ++y) {
		const u32 y0 = sh > 1 ? 2 * y : 0, y1 = sh > 1 ? 2 * y + 1 : 0;
		for (u32 x = 0; x < dw; ++x) {
			const u32 x0 = sw > 1 ? 2 * x : 0, x1 = sw > 1 ? 2 * x + 1 : 0;
			for (u32 c = 0; c < 4; ++c)
				dst[(y * dw + x) * 4 + c] = 0.25f * (src[(y0 * sw + x0) * 4 + c] + src[(y0 * sw + x1) * 4 + c] +
													 src[(y1 * sw + x0) * 4 + c] + src[(y1 * sw + x1) * 4 + c]);
		}
	}
}

u32 blockBytes(TextureFormat f) { return f == TextureFormat::Dxt1 ? 8 : 16; }

// Bytes in one row of a level w texels wide without padding (a row of blocks when compressed),
// and its rows (of blocks when compressed).
u32 rowBytes(TextureFormat f, u32 w)
{
	return Texture::isCompressed(f) ? (w + 3) / 4 * blockBytes(f) : w * (f == TextureFormat::Half4 ? 8 : 4);
}

u32 rowCount(TextureFormat f, u32 h) { return Texture::isCompressed(f) ? (h + 3) / 4 : h; }

// --- DXT encoder: per block, the endpoints span the colours' bounding box (inset by 1/16 of
// it, which lowers the error of the mid points), along the diagonal that follows the colours'
// correlation; each texel takes the nearest of the 4 colours. Alpha likewise (min, max, 8
// steps).

u16 to565(s32 r, s32 g, s32 b) { return static_cast<u16>(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)); }

void from565(u16 c, s32 &r, s32 &g, s32 &b)
{
	r = (c >> 11) & 31;
	g = (c >> 5) & 63;
	b = c & 31;
	r = (r << 3) | (r >> 2);
	g = (g << 2) | (g >> 4);
	b = (b << 3) | (b >> 2);
}

void put16(u8 *p, u32 v)
{
	p[0] = static_cast<u8>(v);
	p[1] = static_cast<u8>(v >> 8);
}

void encodeColor(const u32 px[16], u8 *out)
{
	s32 lo[3] = {255, 255, 255}, hi[3] = {0, 0, 0};
	for (u32 i = 0; i < 16; ++i) {
		for (u32 c = 0; c < 3; ++c) {
			const s32 v = (px[i] >> (16 - 8 * c)) & 0xff;
			lo[c] = v < lo[c] ? v : lo[c];
			hi[c] = v > hi[c] ? v : hi[c];
		}
	}
	// Red and blue run against green: swap their ends.
	s32 cov[3] = {0, 0, 0};
	const s32 mid[3] = {(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2};
	for (u32 i = 0; i < 16; ++i) {
		const s32 g = static_cast<s32>((px[i] >> 8) & 0xff) - mid[1];
		cov[0] += (static_cast<s32>((px[i] >> 16) & 0xff) - mid[0]) * g;
		cov[2] += (static_cast<s32>(px[i] & 0xff) - mid[2]) * g;
	}
	s32 e0[3], e1[3];
	for (u32 c = 0; c < 3; ++c) {
		const s32 inset = (hi[c] - lo[c]) >> 4;
		e0[c] = hi[c] - inset;
		e1[c] = lo[c] + inset;
	}
	for (u32 c = 0; c < 3; c += 2) {
		if (cov[c] < 0) {
			const s32 t = e0[c];
			e0[c] = e1[c];
			e1[c] = t;
		}
	}
	u16 c0 = to565(e0[0], e0[1], e0[2]);
	u16 c1 = to565(e1[0], e1[1], e1[2]);
	if (c0 < c1) {		// c0 > c1: the 4-colour mode
		const u16 t = c0;
		c0 = c1;
		c1 = t;
	}
	u32 indices = 0;
	if (c0 != c1) {
		s32 pal[4][3];
		from565(c0, pal[0][0], pal[0][1], pal[0][2]);
		from565(c1, pal[1][0], pal[1][1], pal[1][2]);
		for (u32 c = 0; c < 3; ++c) {
			pal[2][c] = (2 * pal[0][c] + pal[1][c]) / 3;
			pal[3][c] = (pal[0][c] + 2 * pal[1][c]) / 3;
		}
		for (u32 i = 0; i < 16; ++i) {
			const s32 r = (px[i] >> 16) & 0xff, g = (px[i] >> 8) & 0xff, b = px[i] & 0xff;
			u32 best = 0;
			s32 bestDist = 0x7fffffff;
			for (u32 k = 0; k < 4; ++k) {
				const s32 dr = r - pal[k][0], dg = g - pal[k][1], db = b - pal[k][2];
				const s32 d = dr * dr + dg * dg + db * db;
				if (d < bestDist) {
					bestDist = d;
					best = k;
				}
			}
			indices |= best << (2 * i);
		}
	}
	put16(out, c0);
	put16(out + 2, c1);
	put16(out + 4, indices & 0xffff);
	put16(out + 6, indices >> 16);
}

void encodeAlpha(const u32 px[16], u8 *out)
{
	s32 lo = 255, hi = 0;
	for (u32 i = 0; i < 16; ++i) {
		const s32 a = px[i] >> 24;
		lo = a < lo ? a : lo;
		hi = a > hi ? a : hi;
	}
	u64 indices = 0;
	if (hi != lo) {		// a0 > a1: 8 steps, codes 0 (a0), 1 (a1), 2-7 between them
		s32 pal[8] = {hi, lo};
		for (s32 k = 1; k < 7; ++k)
			pal[k + 1] = ((7 - k) * hi + k * lo) / 7;
		for (u32 i = 0; i < 16; ++i) {
			const s32 a = px[i] >> 24;
			u32 best = 0;
			s32 bestDist = 0x7fffffff;
			for (u32 k = 0; k < 8; ++k) {
				const s32 d = (a - pal[k]) * (a - pal[k]);
				if (d < bestDist) {
					bestDist = d;
					best = k;
				}
			}
			indices |= u64(best) << (3 * i);
		}
	}
	out[0] = static_cast<u8>(hi);
	out[1] = static_cast<u8>(lo);
	for (u32 k = 0; k < 6; ++k)
		out[2 + k] = static_cast<u8>(indices >> (8 * k));
}

// Compresses w x h pixels into rows of blocks rowPitch bytes apart.
void compressLevel(const u32 *pixels, u32 w, u32 h, TextureFormat format, u8 *out, u32 rowPitch)
{
	const u32 bb = blockBytes(format);
	u32 px[16];
	for (u32 by = 0; by < (h + 3) / 4; ++by) {
		u8 *row = out + by * rowPitch;
		for (u32 bx = 0; bx < (w + 3) / 4; ++bx) {
			for (u32 i = 0; i < 16; ++i) {
				u32 x = bx * 4 + (i & 3), y = by * 4 + (i >> 2);
				x = x < w ? x : w - 1;
				y = y < h ? y : h - 1;
				px[i] = pixels[y * w + x];
			}
			u8 *block = row + bx * bb;
			if (format == TextureFormat::Dxt5) {
				encodeAlpha(px, block);
				block += 8;
			}
			encodeColor(px, block);
		}
	}
}

TextureFormat compressedFormat(TextureCompression c, const u32 *pixels, u32 count)
{
	switch (c) {
	case TextureCompression::Dxt1:	return TextureFormat::Dxt1;
	case TextureCompression::Dxt5:	return TextureFormat::Dxt5;
	case TextureCompression::Auto:
		for (u32 i = 0; i < count; ++i)
			if ((pixels[i] >> 24) != 0xff)
				return TextureFormat::Dxt5;
		return TextureFormat::Dxt1;
	case TextureCompression::None:
	default:
		return TextureFormat::Argb8;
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
	faces_ = 1;
	faceStride_ = 0;
}

Result Texture::allocate(u32 width, u32 height, u32 levelCount, bool swizzled, TextureFormat format, u32 faces)
{
	release();

	u32 size = 0;
	u32 pitch = 0;
	if (swizzled) {
		// Levels packed one after the other. Compressed: rows of blocks, not in Z order (the
		// swizzle flag only tells the RSX that the rows are packed).
		pitch = rowBytes(format, width);
		for (u32 i = 0; i < levelCount; ++i) {
			levelOffset_[i] = size;
			size += rowBytes(format, levelSize(width, i)) * rowCount(format, levelSize(height, i));
		}
	} else {
		// Every level at the base pitch, each starting below the previous one.
		pitch = (rowBytes(format, width) + kLinearPitchAlignment - 1) & ~(kLinearPitchAlignment - 1);
		u32 rows = 0;
		for (u32 i = 0; i < levelCount; ++i) {
			levelOffset_[i] = rows * pitch;
			rows += rowCount(format, levelSize(height, i));
		}
		size = rows * pitch;
	}
	// A cube map's faces follow each other, each with its levels, 128-byte aligned.
	const u32 faceStride = (size + kTextureAlignment - 1) & ~(kTextureAlignment - 1);
	size = faces > 1 ? faceStride * faces : size;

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
	format_ = format;
	faces_ = static_cast<u8>(faces);
	faceStride_ = faceStride;
	id_ = nextTextureId();
	return Result::Ok;
}

Result Texture::pickLayout(TextureLayout layout, u32 width, u32 height, bool &swizzled) const
{
	const bool pot = isPowerOfTwo(width) && isPowerOfTwo(height);
	switch (layout) {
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
	return Result::Ok;
}

void Texture::writeLevel(u32 level, const u32 *pixels, u32 face)
{
	const u32 w = levelSize(width_, level);
	const u32 h = levelSize(height_, level);
	u8 *base = static_cast<u8 *>(data_) + face * faceStride_ + levelOffset_[level];

	if (compressed()) {
		compressLevel(pixels, w, h, format_, base, swizzled_ ? rowBytes(format_, w) : pitch_);
	} else if (swizzled_) {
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

void Texture::writeHalfLevel(u32 level, const f32 *texels, u32 face)
{
	const u32 w = levelSize(width_, level);
	const u32 h = levelSize(height_, level);
	u8 *base = static_cast<u8 *>(data_) + face * faceStride_ + levelOffset_[level];
	const u32 lw = log2u(w), lh = log2u(h);
	for (u32 y = 0; y < h; ++y)
		for (u32 x = 0; x < w; ++x) {
			const f32 *t = texels + (y * w + x) * 4;
			const u32 index = swizzled_ ? swizzleIndex(x, y, lw, lh) : 0;
			u16 *dst = swizzled_ ? reinterpret_cast<u16 *>(base) + index * 4
								 : reinterpret_cast<u16 *>(base + y * pitch_) + x * 4;
			for (u32 c = 0; c < 4; ++c)
				dst[c] = toHalf(t[c]);
		}
}

Result Texture::writeChain(u32 face, const u32 *pixels)
{
	writeLevel(0, pixels, face);
	if (levels_ <= 1)
		return Result::Ok;
	// Two scratch levels, ping-ponged: each level is built from the one above it.
	const u32 halfBytes = levelSize(width_, 1) * levelSize(height_, 1) * 4;
	u32 *a = static_cast<u32 *>(malloc(halfBytes));
	u32 *b = static_cast<u32 *>(malloc(halfBytes));
	if (!a || !b) {
		free(a);
		free(b);
		return Result::ErrOutOfMemory;
	}
	const u32 *src = pixels;
	u32 *dst = a;
	for (u32 i = 1; i < levels_; ++i) {
		downsample(src, levelSize(width_, i - 1), levelSize(height_, i - 1), dst);
		writeLevel(i, dst, face);
		src = dst;
		dst = dst == a ? b : a;
	}
	free(a);
	free(b);
	return Result::Ok;
}

Result Texture::writeHalfChain(u32 face, const f32 *texels)
{
	writeHalfLevel(0, texels, face);
	if (levels_ <= 1)
		return Result::Ok;
	const u32 halfBytes = levelSize(width_, 1) * levelSize(height_, 1) * 16;
	f32 *a = static_cast<f32 *>(malloc(halfBytes));
	f32 *b = static_cast<f32 *>(malloc(halfBytes));
	if (!a || !b) {
		free(a);
		free(b);
		return Result::ErrOutOfMemory;
	}
	const f32 *src = texels;
	f32 *dst = a;
	for (u32 i = 1; i < levels_; ++i) {
		downsampleFloat(src, levelSize(width_, i - 1), levelSize(height_, i - 1), dst);
		writeHalfLevel(i, dst, face);
		src = dst;
		dst = dst == a ? b : a;
	}
	free(a);
	free(b);
	return Result::Ok;
}

void Texture::writeBlocks(u32 level, const void *blocks)
{
	const u32 row = rowBytes(format_, levelSize(width_, level));
	const u32 rows = rowCount(format_, levelSize(height_, level));
	u8 *base = static_cast<u8 *>(data_) + levelOffset_[level];
	if (swizzled_) {
		memcpy(base, blocks, row * rows);
	} else {
		for (u32 y = 0; y < rows; ++y)
			memcpy(base + y * pitch_, static_cast<const u8 *>(blocks) + y * row, row);
	}
}

Result Texture::create(const u32 *pixels, u32 width, u32 height, const TextureOptions &options)
{
	if (!pixels || width == 0 || height == 0 || width > kMaxSize || height > kMaxSize)
		return Result::ErrInvalidArgument;

	bool swizzled;
	Result r = pickLayout(options.layout, width, height, swizzled);
	if (!ok(r))
		return r;
	const u32 levelCount = options.mipmaps ? fullLevelCount(width, height) : 1;
	r = allocate(width, height, levelCount, swizzled, compressedFormat(options.compression, pixels, width * height));
	if (!ok(r))
		return r;
	sampler_ = options.sampler;
	r = writeChain(0, pixels);
	if (!ok(r))
		release();
	return r;
}

Result Texture::createCube(const u32 *const faces[6], u32 size, const TextureOptions &options)
{
	if (!faces || !isPowerOfTwo(size) || size > kMaxSize || options.layout == TextureLayout::Linear)
		return Result::ErrInvalidArgument;
	TextureFormat format = TextureFormat::Argb8;
	for (u32 f = 0; f < 6; ++f) {
		if (!faces[f])
			return Result::ErrInvalidArgument;
		const TextureFormat ff = compressedFormat(options.compression, faces[f], size * size);
		if (f == 0 || ff == TextureFormat::Dxt5)
			format = ff;	// Auto: Dxt5 when any face has alpha
	}
	// The faces as OpenGL lays them out are what the RSX samples (measured).
	Result r = allocate(size, size, options.mipmaps ? fullLevelCount(size, size) : 1, true, format, 6);
	sampler_ = options.sampler;
	for (u32 f = 0; f < 6 && ok(r); ++f)
		r = writeChain(f, faces[f]);
	if (!ok(r))
		release();
	return r;
}

Result Texture::createCubeHalf(const f32 *const faces[6], u32 size, bool mipmaps, const Sampler &sampler)
{
	if (!faces || !isPowerOfTwo(size) || size > kMaxSize)
		return Result::ErrInvalidArgument;
	for (u32 f = 0; f < 6; ++f)
		if (!faces[f])
			return Result::ErrInvalidArgument;
	// Swizzled 8-byte texels the RSX reads transposed against swizzleIndex()'s order (measured
	// on cube faces: y bits first): the square faces are written transposed.
	f32 *t = static_cast<f32 *>(malloc(size * size * 16));
	if (!t)
		return Result::ErrOutOfMemory;
	Result r = allocate(size, size, mipmaps ? fullLevelCount(size, size) : 1, true, TextureFormat::Half4, 6);
	sampler_ = sampler;
	for (u32 f = 0; f < 6 && ok(r); ++f) {
		for (u32 y = 0; y < size; ++y)
			for (u32 x = 0; x < size; ++x)
				memcpy(t + (x * size + y) * 4, faces[f] + (y * size + x) * 4, 16);
		r = writeHalfChain(f, t);
	}
	free(t);
	if (!ok(r))
		release();
	return r;
}

Result Texture::create(const Image &image, const TextureOptions &options)
{
	if (!image.valid())
		return Result::ErrInvalidArgument;
	return create(image.pixels(), image.width(), image.height(), options);
}

Result Texture::createWithLevels(const u32 *const *levels, u32 levelCount, u32 width, u32 height,
								 TextureLayout layout, const Sampler &sampler, TextureCompression compression)
{
	if (!levels || levelCount == 0 || levelCount > kMaxLevels || width == 0 || height == 0 || width > kMaxSize ||
		height > kMaxSize || levelCount > fullLevelCount(width, height))
		return Result::ErrInvalidArgument;
	for (u32 i = 0; i < levelCount; ++i)
		if (!levels[i])
			return Result::ErrInvalidArgument;

	bool swizzled;
	Result r = pickLayout(layout, width, height, swizzled);
	if (!ok(r))
		return r;
	r = allocate(width, height, levelCount, swizzled, compressedFormat(compression, levels[0], width * height));
	if (!ok(r))
		return r;
	sampler_ = sampler;
	for (u32 i = 0; i < levelCount; ++i)
		writeLevel(i, levels[i]);
	return Result::Ok;
}

Result Texture::createCompressed(TextureFormat format, const void *const *levels, u32 levelCount, u32 width,
								 u32 height, TextureLayout layout, const Sampler &sampler)
{
	if (!isCompressed(format) || !levels || levelCount == 0 || levelCount > kMaxLevels || width == 0 ||
		height == 0 || width > kMaxSize || height > kMaxSize || levelCount > fullLevelCount(width, height))
		return Result::ErrInvalidArgument;
	for (u32 i = 0; i < levelCount; ++i)
		if (!levels[i])
			return Result::ErrInvalidArgument;
	bool swizzled;
	Result r = pickLayout(layout, width, height, swizzled);
	if (!ok(r))
		return r;
	r = allocate(width, height, levelCount, swizzled, format);
	if (!ok(r))
		return r;
	sampler_ = sampler;
	for (u32 i = 0; i < levelCount; ++i)
		writeBlocks(i, levels[i]);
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
	memset(data_, 0, size);	// all zero, not whatever the memory held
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
	if (!data_ || swizzled_ || compressed() || !out)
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
	u8 format;
	switch (format_) {
	case TextureFormat::Half4:		format = GCM_TEXTURE_FORMAT_W16_Z16_Y16_X16_FLOAT; break;
	case TextureFormat::Depth24:	format = GCM_TEXTURE_FORMAT_DEPTH24_D8; break;
	case TextureFormat::Dxt1:		format = GCM_TEXTURE_FORMAT_DXT1; break;
	case TextureFormat::Dxt3:		format = GCM_TEXTURE_FORMAT_DXT23; break;
	case TextureFormat::Dxt5:		format = GCM_TEXTURE_FORMAT_DXT45; break;
	case TextureFormat::Argb8:
	default:						format = GCM_TEXTURE_FORMAT_A8R8G8B8; break;
	}
	tex.format = format | (swizzled_ ? GCM_TEXTURE_FORMAT_SWZ : GCM_TEXTURE_FORMAT_LIN);
	tex.mipmap = static_cast<u8>(levels_);
	tex.dimension = GCM_TEXTURE_DIMS_2D;
	tex.cubemap = faces_ == 6 ? GCM_TRUE : GCM_FALSE;
	tex.remap = kIdentityRemap;
	tex.width = static_cast<u16>(width_);
	tex.height = static_cast<u16>(height_);
	tex.depth = 1;
	tex.location = host_ ? GCM_LOCATION_CELL : GCM_LOCATION_RSX;
	tex.pitch = pitch_;
	tex.offset = offset_;
	rsxLoadTexture(ctx, u, &tex);

	// LOD in 4.8 fixed point: all levels the texture has.
	rsxTextureControl(ctx, u, GCM_TRUE, 0, static_cast<u16>((levels_ - 1) << 8), gcmAniso(sampler_.maxAnisotropy));
	const u8 mag = sampler_.filter == TextureFilter::Nearest ? GCM_TEXTURE_NEAREST : GCM_TEXTURE_LINEAR;
	rsxTextureFilter(ctx, u, 0, gcmFilterMin(sampler_.filter), mag, GCM_TEXTURE_CONVOLUTION_QUINCUNX);
	// A depth texture compares: lit (1) where the reference is at most the stored depth. The
	// RSX tests "stored FUNC reference" (measured), hence GEQUAL.
	// A cube map clamps at its faces' edges, whatever the sampler says.
	const bool cube = faces_ == 6;
	rsxTextureWrapMode(ctx, u, cube ? GCM_TEXTURE_CLAMP_TO_EDGE : gcmWrap(sampler_.wrapU),
					   cube ? GCM_TEXTURE_CLAMP_TO_EDGE : gcmWrap(sampler_.wrapV), GCM_TEXTURE_CLAMP_TO_EDGE,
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

Result createParticle(Texture &texture, u32 size, f32 hardness, const TextureOptions &options)
{
	if (!isPowerOfTwo(size) || size < 4)
		return Result::ErrInvalidArgument;
	const f32 h = hardness < 0.0f ? 0.0f : hardness > 0.95f ? 0.95f : hardness;
	return createFilled(texture, size, size, options, [=](u32 x, u32 y) {
		// distance from the centre, 0 to 1 at the edge; full alpha out to h, then (1 - t^2)^2
		const f32 dx = (static_cast<f32>(x) + 0.5f) / static_cast<f32>(size) * 2.0f - 1.0f;
		const f32 dy = (static_cast<f32>(y) + 0.5f) / static_cast<f32>(size) * 2.0f - 1.0f;
		const f32 r = sqrtf(dx * dx + dy * dy);
		f32 t = r <= h ? 0.0f : (r - h) / (1.0f - h);
		t = t > 1.0f ? 1.0f : t;
		const f32 a = (1.0f - t * t) * (1.0f - t * t);
		return (static_cast<u32>(a * 255.0f + 0.5f) << 24) | 0x00ffffffu;
	});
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

namespace {

constexpr u32 kMaxDdsFileSize = 64u << 20;

u32 le32(const u8 *p) { return u32(p[0]) | u32(p[1]) << 8 | u32(p[2]) << 16 | u32(p[3]) << 24; }

bool isDds(const void *data, u32 size) { return data && size >= 4 && memcmp(data, "DDS ", 4) == 0; }

// A DDS file: "DDS ", a 124-byte header (little-endian), then every level's blocks.
Result loadDds(Texture &texture, const u8 *p, u32 size, const TextureOptions &options)
{
	constexpr u32 kHeader = 128;
	constexpr u32 kMipMapCount = 0x20000;	// header flag: the mip count is valid
	constexpr u32 kFourCC = 0x4;			// pixel format flag: compressed, named by fourCC
	if (size < kHeader || le32(p + 4) != 124 || le32(p + 76) != 32) {
		printf("nucleus: Textures::load: bad DDS header\n");
		return Result::ErrInvalidData;
	}
	const u32 height = le32(p + 12), width = le32(p + 16);
	u32 levels = (le32(p + 8) & kMipMapCount) ? le32(p + 28) : 1;
	TextureFormat format;
	const u8 *fourCC = p + 84;
	if (!(le32(p + 80) & kFourCC)) {
		format = TextureFormat::Argb8;
	} else if (memcmp(fourCC, "DXT1", 4) == 0) {
		format = TextureFormat::Dxt1;
	} else if (memcmp(fourCC, "DXT3", 4) == 0) {
		format = TextureFormat::Dxt3;
	} else if (memcmp(fourCC, "DXT5", 4) == 0) {
		format = TextureFormat::Dxt5;
	} else {
		format = TextureFormat::Argb8;
	}
	if (format == TextureFormat::Argb8) {
		printf("nucleus: Textures::load: DDS not DXT1, DXT3 or DXT5\n");
		return Result::ErrInvalidData;
	}
	if (width == 0 || height == 0 || width > Texture::kMaxSize || height > Texture::kMaxSize) {
		printf("nucleus: Textures::load: DDS size %u x %u\n", width, height);
		return Result::ErrInvalidData;
	}
	if (levels == 0)
		levels = 1;
	if (levels > fullLevelCount(width, height)) {
		printf("nucleus: Textures::load: DDS with %u levels\n", levels);
		return Result::ErrInvalidData;
	}
	if (!options.mipmaps)
		levels = 1;
	const void *data[Texture::kMaxLevels];
	u32 at = kHeader;
	for (u32 i = 0; i < levels; ++i) {
		const u32 bytes = rowBytes(format, levelSize(width, i)) * rowCount(format, levelSize(height, i));
		if (bytes > size - at) {
			printf("nucleus: Textures::load: DDS data ends in level %u\n", i);
			return Result::ErrInvalidData;
		}
		data[i] = p + at;
		at += bytes;
	}
	return texture.createCompressed(format, data, levels, width, height, options.layout, options.sampler);
}

} // namespace

Result load(Texture &texture, const void *data, u32 size, const TextureOptions &options)
{
	if (isDds(data, size))
		return loadDds(texture, static_cast<const u8 *>(data), size, options);
	Image image;
	const Result r = image.load(data, size);
	return ok(r) ? texture.create(image, options) : r;
}

Result loadFile(Texture &texture, const char *path, const TextureOptions &options)
{
	if (!path)
		return Result::ErrInvalidArgument;
	FILE *f = fopen(path, "rb");
	if (!f) {
		printf("nucleus: cannot open %s\n", path);
		return Result::ErrFileRead;
	}
	char magic[4] = {};
	const bool dds = fread(magic, 1, 4, f) == 4 && isDds(magic, 4);
	if (!dds) {
		fclose(f);
		Image image;
		const Result r = image.loadFile(path);
		return ok(r) ? texture.create(image, options) : r;
	}
	Result r = Result::ErrFileRead;
	void *data = nullptr;
	long size = -1;
	if (fseek(f, 0, SEEK_END) == 0)
		size = ftell(f);
	if (size > 0 && static_cast<unsigned long>(size) <= kMaxDdsFileSize && fseek(f, 0, SEEK_SET) == 0) {
		data = malloc(static_cast<size_t>(size));
		if (!data)
			r = Result::ErrOutOfMemory;
		else if (fread(data, 1, static_cast<size_t>(size), f) == static_cast<size_t>(size))
			r = Result::Ok;
	}
	fclose(f);
	if (ok(r))
		r = loadDds(texture, static_cast<const u8 *>(data), static_cast<u32>(size), options);
	else
		printf("nucleus: cannot read %s\n", path);
	free(data);
	return r;
}

void compress(const u32 *pixels, u32 width, u32 height, TextureFormat format, void *out)
{
	if (!pixels || !out || width == 0 || height == 0 || (format != TextureFormat::Dxt1 && format != TextureFormat::Dxt5))
		return;
	compressLevel(pixels, width, height, format, static_cast<u8 *>(out), rowBytes(format, width));
}

Result createSky(Texture &texture, u32 size, const SkyDesc &desc)
{
	if (!isPowerOfTwo(size) || size > Texture::kMaxSize)
		return Result::ErrInvalidArgument;
	f32 *faces[6] = {};
	f32 *all = static_cast<f32 *>(malloc(size * size * 16 * 6));
	if (!all)
		return Result::ErrOutOfMemory;
	for (u32 f = 0; f < 6; ++f)
		faces[f] = all + f * size * size * 4;

	const f32 *sd = desc.sunDirection;
	const f32 sl = sqrtf(sd[0] * sd[0] + sd[1] * sd[1] + sd[2] * sd[2]);
	const f32 sun[3] = { sl > 0.0f ? sd[0] / sl : 0.0f, sl > 0.0f ? sd[1] / sl : 0.0f, sl > 0.0f ? sd[2] / sl : 0.0f };
	const f32 radius = desc.sunRadius * 3.14159265f / 180.0f;
	const f32 edge = 0.25f * 3.14159265f / 180.0f;	// the disc's edge, smoothed over a quarter degree
	for (u32 f = 0; f < 6; ++f)
		for (u32 y = 0; y < size; ++y)
			for (u32 x = 0; x < size; ++x) {
				// The direction through the texel's centre (OpenGL's cube map faces).
				const f32 u = 2.0f * (x + 0.5f) / size - 1.0f, v = 2.0f * (y + 0.5f) / size - 1.0f;
				f32 d[3];
				switch (f) {
				case 0: d[0] = 1.0f; d[1] = -v; d[2] = -u; break;
				case 1: d[0] = -1.0f; d[1] = -v; d[2] = u; break;
				case 2: d[0] = u; d[1] = 1.0f; d[2] = v; break;
				case 3: d[0] = u; d[1] = -1.0f; d[2] = -v; break;
				case 4: d[0] = u; d[1] = -v; d[2] = 1.0f; break;
				default: d[0] = -u; d[1] = -v; d[2] = -1.0f; break;
				}
				const f32 len = sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
				const f32 e = d[1] / len;	// sine of the elevation
				// Above: the horizon's colour rising quickly into the zenith's; below: into the
				// ground's over about 20 degrees (a hazy distance where a floor ends short of it).
				const Color &to = e >= 0.0f ? desc.zenith : desc.ground;
				f32 t = e >= 0.0f ? powf(e, 0.45f) : -e * 3.0f;
				t = t > 1.0f ? 1.0f : t;
				f32 c[3] = { desc.horizon.r + (to.r - desc.horizon.r) * t, desc.horizon.g + (to.g - desc.horizon.g) * t,
							 desc.horizon.b + (to.b - desc.horizon.b) * t };
				if (sl > 0.0f && e > -0.05f) {
					f32 cosA = (d[0] * sun[0] + d[1] * sun[1] + d[2] * sun[2]) / len;
					cosA = cosA > 1.0f ? 1.0f : cosA < -1.0f ? -1.0f : cosA;
					const f32 a = acosf(cosA);
					f32 disc = (radius + edge - a) / (2.0f * edge);
					disc = disc < 0.0f ? 0.0f : disc > 1.0f ? 1.0f : disc;
					const f32 beyond = a > radius ? a - radius : 0.0f;
					const f32 k = disc * desc.sunIntensity + desc.glow * expf(-desc.glowFalloff * beyond);
					c[0] += desc.sun.r * k;
					c[1] += desc.sun.g * k;
					c[2] += desc.sun.b * k;
				}
				f32 *out = faces[f] + (y * size + x) * 4;
				out[0] = c[0];
				out[1] = c[1];
				out[2] = c[2];
				out[3] = 1.0f;
			}
	// Mipmapped for reflections (Scene::setEnvironment): blurrier levels for duller surfaces.
	Result r;
	if (desc.halfFloat) {
		r = texture.createCubeHalf(faces, size, true, Sampler());
	} else {
		// A8R8G8B8 in place: each texel's four floats become one u32 at the front of its face.
		u32 *argb[6];
		for (u32 f = 0; f < 6; ++f) {
			argb[f] = reinterpret_cast<u32 *>(faces[f]);
			for (u32 i = 0; i < size * size; ++i) {
				u32 c[3];
				for (u32 k = 0; k < 3; ++k) {
					const f32 x = faces[f][i * 4 + k];
					c[k] = x >= 1.0f ? 255u : x <= 0.0f ? 0u : static_cast<u32>(x * 255.0f + 0.5f);
				}
				argb[f][i] = 0xff000000u | (c[0] << 16) | (c[1] << 8) | c[2];
			}
		}
		r = texture.createCube(argb, size);
	}
	free(all);
	return r;
}

Result createMipLevelTest(Texture &texture, u32 width, u32 height, TextureLayout layout, const Sampler &sampler,
						  TextureCompression compression)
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
	const Result r = texture.createWithLevels(levels, levelCount, width, height, layout, sampler, compression);
	free(storage);
	return r;
}

} // namespace Textures

} // namespace nucleus
