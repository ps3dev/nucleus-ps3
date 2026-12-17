#include <nucleus/debug_text.hpp>

#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include <nucleus/renderer.hpp>

namespace nucleus {

namespace {

constexpr u32 kTextureSize = 128;	// 128x128, one byte per texel
constexpr u32 kVertsPerGlyph = 4;	// quads
constexpr u32 kTabWidth = 4;

const u8 kFontData[kTextureSize * kTextureSize] = {
#include "debug_font_data.inc"
};

const char kVertexShader[] = R"(
void main(float2 position : POSITION,
		  float2 texcoord : TEXCOORD0,
		  float4 color : COLOR0,
		  out float4 oPosition : POSITION,
		  out float2 oTexcoord : TEXCOORD0,
		  out float4 oColor : COLOR0)
{
	oPosition = float4(position, 0.0f, 1.0f);
	oTexcoord = texcoord;
	oColor = color;
}
)";

const char kFragmentShader[] = R"(
void main(float2 texcoord : TEXCOORD0,
		  float4 color : COLOR0,
		  uniform sampler2D fontTex,
		  out float4 oColor : COLOR0)
{
	float coverage = tex2D(fontTex, texcoord).w > 0.5f ? 1.0f : 0.0f;
	oColor = float4(color.rgb, color.a * coverage);
}
)";

u8 toByte(f32 v)
{
	if (v <= 0.0f) return 0;
	if (v >= 1.0f) return 255;
	return static_cast<u8>(v * 255.0f + 0.5f);
}

bool printable(u8 c)
{
	return (c & 0x7f) > 31;
}

} // namespace

struct DebugText::Vertex {
	f32 x, y;
	f32 u, v;
	u8 rgba[4];
};

DebugText::~DebugText()
{
	release();
}

Result DebugText::init(Renderer &renderer)
{
	if (renderer_)
		return Result::ErrAlreadyInitialized;
	if (!renderer.initialized())
		return Result::ErrNotInitialized;

	Result r = shader_.compile("debug_text", kVertexShader, kFragmentShader);
	if (!ok(r))
		return r;

	posAttrib_ = shader_.vertexAttrib("position");
	uvAttrib_ = shader_.vertexAttrib("texcoord");
	colorAttrib_ = shader_.vertexAttrib("color");
	texUnit_ = shader_.textureUnit("fontTex");

	texture_ = static_cast<u8 *>(rsxMemalign(128, sizeof(kFontData)));
	if (!texture_) {
		release();
		return Result::ErrRsxAlloc;
	}
	memcpy(texture_, kFontData, sizeof(kFontData));
	rsxAddressToOffset(texture_, &textureOffset_);

	const u32 bytes = kMaxGlyphs * kVertsPerGlyph * sizeof(Vertex);
	for (u32 i = 0; i < 2; ++i) {
		vertices_[i] = static_cast<Vertex *>(rsxMemalign(128, bytes));
		if (!vertices_[i]) {
			release();
			return Result::ErrRsxAlloc;
		}
		rsxAddressToOffset(vertices_[i], &vertexOffset_[i]);
	}

	renderer_ = &renderer;
	scale_ = renderer.height() >= 720 ? 2 : 1;
	glyphCount_ = 0;
	flushedCount_ = 0;
	frame_ = ~0ull;
	return Result::Ok;
}

void DebugText::release()
{
	for (u32 i = 0; i < 2; ++i) {
		if (vertices_[i]) {
			rsxFree(vertices_[i]);
			vertices_[i] = nullptr;
		}
	}
	if (texture_) {
		rsxFree(texture_);
		texture_ = nullptr;
	}
	shader_.release();
	renderer_ = nullptr;
}

void DebugText::setScale(u32 scale)
{
	scale_ = scale ? scale : 1;
}

void DebugText::setSafeArea(f32 fraction)
{
	if (fraction < 0.0f) fraction = 0.0f;
	if (fraction > 0.25f) fraction = 0.25f;
	safeArea_ = fraction;
}

void DebugText::setColor(f32 r, f32 g, f32 b, f32 a)
{
	color_[0] = toByte(r);
	color_[1] = toByte(g);
	color_[2] = toByte(b);
	color_[3] = toByte(a);
}

void DebugText::beginFrameIfNeeded()
{
	// The renderer double-buffers: when frame N is built, frame N-2's flip has completed, so
	// the slot it used is free again.
	const u64 frame = renderer_->frameIndex();
	if (frame != frame_) {
		frame_ = frame;
		slot_ = static_cast<u32>(frame & 1);
		glyphCount_ = 0;
		flushedCount_ = 0;
	}
}

void DebugText::emitGlyph(u8 c, f32 px, f32 py)
{
	if (glyphCount_ >= kMaxGlyphs)
		return;

	const f32 w = static_cast<f32>(renderer_->width());
	const f32 h = static_cast<f32>(renderer_->height());
	const f32 gw = static_cast<f32>(kGlyphWidth * scale_);
	const f32 gh = static_cast<f32>(kGlyphHeight * scale_);

	const f32 x0 = px / w * 2.0f - 1.0f;
	const f32 x1 = (px + gw) / w * 2.0f - 1.0f;
	const f32 y0 = 1.0f - py / h * 2.0f;
	const f32 y1 = 1.0f - (py + gh) / h * 2.0f;

	// Font texture: 16 glyphs per row, rows start at ASCII 32, one texel of padding on top.
	const f32 inv = 1.0f / static_cast<f32>(kTextureSize);
	const f32 s0 = static_cast<f32>((c % 16) * kGlyphWidth) * inv;
	const f32 s1 = s0 + static_cast<f32>(kGlyphWidth) * inv;
	const f32 t0 = static_cast<f32>((c / 16 - 2) * kGlyphHeight + 1) * inv;
	const f32 t1 = t0 + static_cast<f32>(kGlyphHeight) * inv;

	Vertex *v = vertices_[slot_] + glyphCount_ * kVertsPerGlyph;
	const Vertex quad[kVertsPerGlyph] = {
		{ x0, y0, s0, t0, { color_[0], color_[1], color_[2], color_[3] } },
		{ x1, y0, s1, t0, { color_[0], color_[1], color_[2], color_[3] } },
		{ x1, y1, s1, t1, { color_[0], color_[1], color_[2], color_[3] } },
		{ x0, y1, s0, t1, { color_[0], color_[1], color_[2], color_[3] } },
	};
	memcpy(v, quad, sizeof(quad));
	++glyphCount_;
}

s32 DebugText::print(s32 x, s32 y, const char *text)
{
	if (!renderer_ || !text)
		return y;
	beginFrameIfNeeded();

	const s32 left = static_cast<s32>(renderer_->width() * safeArea_);
	const s32 top = static_cast<s32>(renderer_->height() * safeArea_);
	const s32 right = static_cast<s32>(renderer_->width()) - left;
	const s32 advance = charWidth() + static_cast<s32>(scale_);

	s32 cx = x;
	s32 cy = y;
	for (const u8 *p = reinterpret_cast<const u8 *>(text); *p; ++p) {
		const u8 c = *p;
		if (c == '\n') {
			cx = x;
			cy += lineHeight();
			continue;
		}
		if (c == '\t') {
			cx += static_cast<s32>(kTabWidth) * advance;
			continue;
		}
		if (left + cx + advance > right) {	// wrap at the safe area
			cx = x;
			cy += lineHeight();
		}
		if (printable(c) && c != ' ')
			emitGlyph(c, static_cast<f32>(left + cx), static_cast<f32>(top + cy));
		cx += advance;
	}
	return cy + lineHeight();
}

s32 DebugText::printf(s32 x, s32 y, const char *format, ...)
{
	char buffer[512];
	va_list args;
	va_start(args, format);
	vsnprintf(buffer, sizeof(buffer), format, args);
	va_end(args);
	return print(x, y, buffer);
}

void DebugText::flush()
{
	if (!renderer_)
		return;
	beginFrameIfNeeded();
	if (glyphCount_ == flushedCount_)
		return;

	gcmContextData *ctx = renderer_->context();

	rsxSetBlendFunc(ctx, GCM_SRC_ALPHA, GCM_ONE_MINUS_SRC_ALPHA, GCM_SRC_ALPHA, GCM_ONE_MINUS_SRC_ALPHA);
	rsxSetBlendEquation(ctx, GCM_FUNC_ADD, GCM_FUNC_ADD);
	rsxSetBlendEnable(ctx, GCM_TRUE);
	rsxSetDepthTestEnable(ctx, GCM_FALSE);
	rsxSetCullFaceEnable(ctx, GCM_FALSE);

	shader_.bind(ctx);

	gcmTexture tex = {};
	tex.format = GCM_TEXTURE_FORMAT_B8 | GCM_TEXTURE_FORMAT_LIN;
	tex.mipmap = 1;
	tex.dimension = GCM_TEXTURE_DIMS_2D;
	tex.cubemap = GCM_FALSE;
	// Single channel: replicate B into all four outputs, so .w carries the glyph coverage.
	tex.remap = GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_B_SHIFT |
				GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_G_SHIFT |
				GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_R_SHIFT |
				GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_A_SHIFT |
				GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_B_SHIFT |
				GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_G_SHIFT |
				GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_R_SHIFT |
				GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_A_SHIFT;
	tex.width = kTextureSize;
	tex.height = kTextureSize;
	tex.depth = 1;
	tex.pitch = kTextureSize;
	tex.location = GCM_LOCATION_RSX;
	tex.offset = textureOffset_;
	rsxLoadTexture(ctx, static_cast<u8>(texUnit_), &tex);
	rsxTextureControl(ctx, static_cast<u8>(texUnit_), GCM_TRUE, 0 << 8, 12 << 8, GCM_TEXTURE_MAX_ANISO_1);
	rsxTextureFilter(ctx, static_cast<u8>(texUnit_), 0, GCM_TEXTURE_NEAREST, GCM_TEXTURE_NEAREST,
					 GCM_TEXTURE_CONVOLUTION_QUINCUNX);
	rsxTextureWrapMode(ctx, static_cast<u8>(texUnit_), GCM_TEXTURE_CLAMP_TO_EDGE, GCM_TEXTURE_CLAMP_TO_EDGE,
					   GCM_TEXTURE_CLAMP_TO_EDGE, GCM_TEXTURE_UNSIGNED_REMAP_NORMAL, GCM_TEXTURE_ZFUNC_LESS, 0);

	const u32 base = vertexOffset_[slot_];
	const u8 stride = sizeof(Vertex);
	rsxBindVertexArrayAttrib(ctx, static_cast<u8>(posAttrib_), 0, base + offsetof(Vertex, x), stride, 2,
							 GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
	rsxBindVertexArrayAttrib(ctx, static_cast<u8>(uvAttrib_), 0, base + offsetof(Vertex, u), stride, 2,
							 GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
	rsxBindVertexArrayAttrib(ctx, static_cast<u8>(colorAttrib_), 0, base + offsetof(Vertex, rgba), stride, 4,
							 GCM_VERTEX_DATA_TYPE_U8, GCM_LOCATION_RSX);

	rsxInvalidateVertexCache(ctx);
	// Glyphs already drawn this frame stay in the slot (RSX may still read them); a second
	// flush in the same frame draws only the new ones.
	rsxDrawVertexArray(ctx, GCM_TYPE_QUADS, flushedCount_ * kVertsPerGlyph,
					   (glyphCount_ - flushedCount_) * kVertsPerGlyph);

	rsxSetBlendEnable(ctx, GCM_FALSE);
	rsxSetDepthTestEnable(ctx, GCM_TRUE);
	flushedCount_ = glyphCount_;
}

} // namespace nucleus
