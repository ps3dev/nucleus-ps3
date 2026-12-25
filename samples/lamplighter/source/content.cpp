#include "content.hpp"

#include <math.h>
#include <stdlib.h>

#include <nucleus/math.hpp>

namespace lamplighter {

namespace {

constexpr u32 kRate = 48000;

Color mix(const Color &a, const Color &b, f32 t)
{
	return Color(a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t);
}

f32 clamp(f32 v) { return fminf(fmaxf(v, 0.0f), 1.0f); }

// 0 to 1 for a place on a grid; the same again after `period`.
f32 speck(u32 x, u32 y, u32 period)
{
	u32 h = x % period * 374761393u + y % period * 668265263u;
	h = (h ^ (h >> 13)) * 1274126177u;
	return static_cast<f32>((h ^ (h >> 16)) & 0xffff) / 65535.0f;
}

f32 noise(f32 x, f32 y, u32 period)
{
	const f32 fx = floorf(x), fy = floorf(y);
	const f32 tx = x - fx, ty = y - fy, sx = tx * tx * (3.0f - 2.0f * tx), sy = ty * ty * (3.0f - 2.0f * ty);
	const u32 ix = static_cast<u32>(fx), iy = static_cast<u32>(fy);
	const f32 a = speck(ix, iy, period), b = speck(ix, iy + 1, period);
	const f32 top = a + (speck(ix + 1, iy, period) - a) * sx, bottom = b + (speck(ix + 1, iy + 1, period) - b) * sx;
	return top + (bottom - top) * sy;
}

// Fills a texture with color(x, y).
template <typename F> Result paint(Texture &texture, u32 size, F color)
{
	TextureOptions options;
	options.sampler.maxAnisotropy = 4;
	u32 *pixels = static_cast<u32 *>(malloc(size * size * sizeof(u32)));
	if (!pixels)
		return Result::ErrOutOfMemory;
	for (u32 y = 0; y < size; ++y)
		for (u32 x = 0; x < size; ++x)
			pixels[y * size + x] = color(x, y).toARGB32();
	const Result r = texture.create(pixels, size, size, options);
	free(pixels);
	return r;
}

// Fills a sound with wave(t), -1 to 1.
template <typename F> Result record(Sound &sound, f32 seconds, F wave)
{
	const u32 frames = static_cast<u32>(seconds * kRate);
	s16 *samples = static_cast<s16 *>(malloc(frames * sizeof(s16)));
	if (!samples)
		return Result::ErrOutOfMemory;
	for (u32 i = 0; i < frames; ++i) {
		const f32 left = static_cast<f32>(frames - i) / 480.0f;	// the last 10 ms fade out: no click
		const f32 v = wave(static_cast<f32>(i) / kRate) * fminf(left, 1.0f);
		samples[i] = static_cast<s16>(32000.0f * fminf(fmaxf(v, -1.0f), 1.0f));
	}
	const Result r = sound.loadPcm16(samples, frames, 1, kRate);
	free(samples);
	return r;
}

f32 tone(f32 hz, f32 t) { return sinf(2.0f * kPi * fmodf(hz * t, 1.0f)); }

// Hiss with nothing much above hz.
f32 hiss(f32 hz, f32 t) { return 2.0f * noise(2.0f * hz * t, 0.5f, 1u << 20) - 1.0f; }

} // namespace

// Round stones: every pixel belongs to the nearest of a grid of points that are each moved a little.
Result createCobbles(Texture &texture)
{
	constexpr u32 kSize = 512, kStones = 12;
	return paint(texture, kSize, [&](u32 px, u32 py) {
		const f32 x = static_cast<f32>(px * kStones) / kSize, y = static_cast<f32>(py * kStones) / kSize;
		const s32 cx = static_cast<s32>(x), cy = static_cast<s32>(y);
		f32 first = 9.0f, second = 9.0f, tint = 0.0f;
		for (s32 j = cy - 1; j <= cy + 1; ++j)
			for (s32 i = cx - 1; i <= cx + 1; ++i) {
				const u32 u = static_cast<u32>(i + static_cast<s32>(kStones)) % kStones, v = static_cast<u32>(j + static_cast<s32>(kStones)) % kStones;
				const f32 dx = static_cast<f32>(i) + 0.2f + 0.6f * speck(u, v, kStones) - x;
				const f32 dy = static_cast<f32>(j) + 0.2f + 0.6f * speck(u + 31, v + 17, 97) - y;
				const f32 d = sqrtf(dx * dx + dy * dy);
				if (d < first) {
					second = first;
					first = d;
					tint = speck(u + 5, v + 3, 89);
				} else if (d < second) {
					second = d;
				}
			}
		const f32 fine = noise(static_cast<f32>(px) / 4.0f, static_cast<f32>(py) / 4.0f, 128);
		const Color stone = mix(Color(0.36f, 0.35f, 0.35f), Color(0.62f, 0.58f, 0.53f), 0.65f * tint + 0.35f * fine);
		const f32 gap = clamp((second - first) / 0.22f);
		return mix(Color(0.13f, 0.12f, 0.11f), stone, gap * (1.0f - 0.35f * first));
	});
}

Result createBlocks(Texture &texture)
{
	constexpr u32 kSize = 256, kHigh = 64, kWide = 128;
	return paint(texture, kSize, [&](u32 x, u32 y) {
		const u32 row = y / kHigh, u = (x + (row % 2) * kWide / 2) % kSize, block = u / kWide;
		const f32 tint = speck(block * 3 + 1, row * 5 + 2, 64);
		const f32 fine = 0.5f * noise(static_cast<f32>(x) / 4.0f, static_cast<f32>(y) / 4.0f, 64) +
						 0.5f * noise(static_cast<f32>(x) / 16.0f, static_cast<f32>(y) / 16.0f, 16);
		const Color c = mix(Color(0.4f, 0.38f, 0.36f), Color(0.66f, 0.63f, 0.58f), 0.45f * tint + 0.55f * fine);
		return y % kHigh < 3 || u % kWide < 3 ? mix(c, Color(0.16f, 0.15f, 0.14f), 0.75f) : c;
	});
}

Result createPlaster(Texture &texture)
{
	return paint(texture, 256, [](u32 px, u32 py) {
		const f32 x = static_cast<f32>(px), y = static_cast<f32>(py);
		const f32 v = 0.6f * noise(x / 32.0f, y / 32.0f, 8) + 0.25f * noise(x / 8.0f, y / 8.0f, 32) + 0.15f * noise(x / 2.0f, y / 2.0f, 128);
		return mix(Color(0.66f, 0.62f, 0.55f), Color(0.86f, 0.83f, 0.76f), v);
	});
}

Result createTiles(Texture &texture)
{
	constexpr u32 kSize = 256, kHigh = 64, kWide = 32;
	return paint(texture, kSize, [&](u32 x, u32 y) {
		const u32 row = y / kHigh, u = (x + (row % 2) * kWide / 2) % kSize, tile = u / kWide;
		const f32 across = static_cast<f32>(u % kWide) / kWide * 2.0f - 1.0f, down = static_cast<f32>(y % kHigh) / kHigh;
		const f32 tint = speck(tile + 7, row + 3, 61), fine = noise(static_cast<f32>(x) / 3.0f, static_cast<f32>(y) / 3.0f, 1024);
		const Color c = mix(Color(0.42f, 0.16f, 0.1f), Color(0.66f, 0.3f, 0.18f), 0.65f * tint + 0.35f * fine);
		// Round at the lower end, in the shade of the row above at the upper one.
		const f32 shade = 0.35f + 0.65f * clamp(down * 5.0f);
		const f32 edge = clamp((1.0f - fabsf(across)) * 6.0f) * clamp((1.0f - down - 0.18f * across * across) * 16.0f);
		return mix(Color(0.1f, 0.05f, 0.04f), c, shade * (0.3f + 0.7f * edge));
	});
}

Result createWood(Texture &texture)
{
	constexpr u32 kSize = 256, kPlank = 64;
	return paint(texture, kSize, [&](u32 x, u32 y) {
		const u32 plank = x / kPlank;
		const f32 along = static_cast<f32>(y + 40 * plank), across = static_cast<f32>(x);
		const f32 grain = 0.6f * noise(across / 2.0f, along / 32.0f, 1024) + 0.4f * noise(across / 6.0f, along / 10.0f, 1024);
		const Color c = mix(Color(0.24f, 0.15f, 0.09f), Color(0.46f, 0.31f, 0.18f), grain * 0.8f + 0.2f * speck(plank, 4, 31));
		return x % kPlank < 2 ? mix(c, Color(0.05f, 0.03f, 0.02f), 0.7f) : c;
	});
}

Result createStep(Sound &sound)	// metal on stone
{
	return record(sound, 0.14f, [](f32 t) {
		return 0.5f * expf(-45.0f * t) * hiss(1500.0f, t) + 0.16f * expf(-40.0f * t) * tone(920.0f, t) + 0.3f * expf(-50.0f * t) * tone(170.0f, t);
	});
}

Result createAlarm(Sound &sound)	// two rising chirps
{
	return record(sound, 0.36f, [](f32 t) {
		const f32 u = t < 0.18f ? t : t - 0.18f;
		const f32 hz = t < 0.18f ? 620.0f : 830.0f;
		return expf(-9.0f * u) * fminf(u * 200.0f, 1.0f) * (0.35f * tone(hz, t) + 0.16f * tone(2.0f * hz, t) + 0.1f * tone(3.01f * hz, t));
	});
}

Result createCaught(Sound &sound)	// a clank, and a falling tone
{
	return record(sound, 0.9f, [](f32 t) {
		return expf(-14.0f * t) * (0.35f * tone(310.0f, t) + 0.25f * tone(743.0f, t) + 0.3f * hiss(2500.0f, t)) +
			   0.3f * expf(-3.5f * t) * tone(330.0f - 110.0f * t, t);
	});
}

Result createLight(Sound &sound)	// a soft whoosh with a bell in it
{
	return record(sound, 1.0f, [](f32 t) {
		const f32 rise = fminf(t * 14.0f, 1.0f);
		return rise * expf(-7.0f * t) * 0.5f * hiss(500.0f + 900.0f * rise, t) +
			   expf(-4.5f * t) * fminf(t * 300.0f, 1.0f) * (0.16f * tone(784.0f, t) + 0.1f * tone(1174.7f, t) + 0.05f * tone(2349.0f, t));
	});
}

Result createPuff(Sound &sound)
{
	return record(sound, 0.5f, [](f32 t) {
		return fminf(t * 80.0f, 1.0f) * expf(-9.0f * t) * 0.6f * hiss(2600.0f, t) + 0.25f * expf(-16.0f * t) * tone(150.0f - 120.0f * t, t);
	});
}

// Notes one after the other, each ringing on.
static f32 tune(const f32 *hz, u32 count, f32 each, f32 t)
{
	f32 sum = 0.0f;
	for (u32 i = 0; i < count; ++i) {
		const f32 u = t - each * static_cast<f32>(i);
		if (u > 0.0f)
			sum += expf(-3.5f * u) * fminf(u * 200.0f, 1.0f) * (0.2f * tone(hz[i], u) + 0.07f * tone(2.0f * hz[i], u) + 0.03f * tone(3.0f * hz[i], u));
	}
	return sum;
}

Result createWon(Sound &sound)
{
	return record(sound, 2.2f, [](f32 t) {
		const f32 notes[] = {523.25f, 659.25f, 783.99f, 1046.5f, 1318.5f};
		return tune(notes, 5, 0.16f, t);
	});
}

Result createLost(Sound &sound)
{
	return record(sound, 2.0f, [](f32 t) {
		const f32 notes[] = {392.0f, 349.23f, 311.13f, 261.63f};
		return tune(notes, 4, 0.26f, t);
	});
}

Result createLanding(Sound &sound)
{
	return record(sound, 0.3f, [](f32 t) {
		return 0.6f * expf(-18.0f * t) * tone(95.0f - 80.0f * t, t) + 0.35f * expf(-35.0f * t) * hiss(900.0f, t) + 0.1f * expf(-20.0f * t) * tone(640.0f, t);
	});
}

} // namespace lamplighter
