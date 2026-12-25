#include "content.hpp"

#include <math.h>
#include <stdlib.h>

#include "landscape.hpp"

namespace crates {

namespace {

constexpr u32 kRate = 48000;

Color mix(const Color &a, const Color &b, f32 t)
{
	return Color(a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t);
}

// Fills a texture with color(x, y).
template <typename F> Result paint(Texture &texture, u32 size, const TextureOptions &options, F color)
{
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

Result createGround(Texture &texture, const Color &a, const Color &b, f32 fine)
{
	TextureOptions options;
	options.sampler.maxAnisotropy = 4;	// the ground is mostly seen at a flat angle
	return paint(texture, 256, options, [&](u32 x, u32 y) {
		const f32 u = static_cast<f32>(x), v = static_cast<f32>(y);
		return mix(a, b, (1.0f - fine) * noise(u / 16.0f, v / 16.0f, 16) + fine * noise(u / 2.0f, v / 2.0f, 128));
	});
}

Result createWeights(Texture &texture, const HeightField &field)
{
	const auto between = [](f32 from, f32 to, f32 v) { return fminf(fmaxf((v - from) / (to - from), 0.0f), 1.0f); };
	TextureOptions options;
	options.sampler.wrapU = options.sampler.wrapV = TextureWrap::Clamp;	// it lies once over all
	return paint(texture, 256, options, [&](u32 x, u32 z) {
		const f32 u = static_cast<f32>(x), v = static_cast<f32>(z), px = u - 127.5f, pz = v - 127.5f;
		const f32 rough = 0.6f * noise(u / 19.0f, v / 19.0f, 1024) + 0.4f * noise(u / 5.0f, v / 5.0f, 1024);
		// Each takes its share of what the ones before it left: together they make 1.
		const f32 rock = between(0.88f, 0.8f, field.normal(px, pz).getY() + 0.06f * (rough - 0.5f));
		const f32 sand = (1.0f - rock) * between(0.55f, 0.85f, levelPlace(px, pz) + 0.5f * (rough - 0.5f));
		const f32 earth = (1.0f - rock - sand) * 0.8f * between(0.55f, 0.75f, rough);
		return Color(1.0f - rock - sand - earth, rock, sand, earth);
	});
}

Result createCrateSide(Texture &texture)
{
	constexpr u32 kSize = 128, kFrame = 14, kPlank = 25;
	return paint(texture, kSize, TextureOptions(), [&](u32 x, u32 y) {
		const u32 ex = x < kSize / 2 ? x : kSize - 1 - x, ey = y < kSize / 2 ? y : kSize - 1 - y;	// from the edge
		const bool beside = ex < kFrame, frame = beside || ey < kFrame;
		const u32 plank = (y - kFrame) / kPlank;
		// The grain runs along each board.
		const f32 along = static_cast<f32>(beside ? y : x), across = static_cast<f32>(beside ? x : y);
		const f32 grain = 0.6f * noise(along / 24.0f, across / 1.5f, 1024) + 0.4f * noise(along / 7.0f, across / 3.0f, 1024);
		Color c = mix(Color(0.5f, 0.33f, 0.17f), Color(0.74f, 0.54f, 0.31f), grain);
		if (frame) {
			c = mix(c, Color(0.36f, 0.23f, 0.12f), 0.45f);
			const s32 nx = static_cast<s32>(ex) - 7, ny = static_cast<s32>(ey) - 7;
			if (nx * nx + ny * ny < 7)
				c = Color(0.2f, 0.2f, 0.22f);		// a nail in each corner
		} else {
			c = mix(c, Color(0.3f, 0.2f, 0.1f), 0.12f * static_cast<f32>(plank % 3));
			if ((y - kFrame) % kPlank < 2 || ex < kFrame + 3 || ey < kFrame + 3)
				c = mix(c, Color(0.08f, 0.05f, 0.03f), 0.7f);	// the gaps, and the frame's shade
		}
		return c;
	});
}

Result createStone(Texture &texture)
{
	constexpr u32 kSize = 256, kHigh = 64, kWide = 128;
	return paint(texture, kSize, TextureOptions(), [&](u32 x, u32 y) {
		const u32 row = y / kHigh, u = (x + (row % 2) * kWide / 2) % kSize, block = u / kWide;
		const f32 tint = noise(static_cast<f32>(block * 3 + 1), static_cast<f32>(row * 5 + 2), 64);
		const f32 fine = noise(static_cast<f32>(x) / 3.0f, static_cast<f32>(y) / 3.0f, 1024);
		const Color c = mix(Color(0.46f, 0.45f, 0.42f), Color(0.7f, 0.68f, 0.63f), 0.5f * tint + 0.5f * fine);
		return y % kHigh < 3 || u % kWide < 3 ? mix(c, Color(0.2f, 0.19f, 0.18f), 0.75f) : c;
	});
}

Result createThud(Sound &sound)
{
	return record(sound, 0.35f, [](f32 t) {
		return 0.8f * expf(-14.0f * t) * tone(75.0f - 60.0f * t, t) + 0.5f * expf(-30.0f * t) * hiss(500.0f, t);
	});
}

Result createKnock(Sound &sound)
{
	return record(sound, 0.22f, [](f32 t) {
		return 0.5f * expf(-26.0f * t) * tone(310.0f, t) + 0.3f * expf(-38.0f * t) * tone(690.0f, t)
			   + 0.2f * expf(-60.0f * t) * tone(1240.0f, t) + 0.5f * expf(-160.0f * t) * hiss(4000.0f, t);
	});
}

Result createThrow(Sound &sound)
{
	return record(sound, 0.28f, [](f32 t) { return 0.7f * powf(sinf(kPi * t / 0.28f), 2.0f) * hiss(900.0f + 1500.0f * t, t); });
}

Result createStep(Sound &sound)
{
	return record(sound, 0.12f, [](f32 t) { return 0.7f * expf(-35.0f * t) * hiss(1300.0f, t); });
}

Result createTune(Sound &sound, bool won)
{
	static const f32 kUp[4] = {523.3f, 659.3f, 784.0f, 1046.5f}, kDown[4] = {392.0f, 349.2f, 311.1f, 261.6f};
	const f32 *notes = won ? kUp : kDown;
	const f32 each = won ? 0.13f : 0.24f;
	return record(sound, 3.0f * each + 0.7f, [=](f32 t) {
		f32 v = 0.0f;
		for (u32 i = 0; i < 4; ++i) {
			const f32 s = t - each * static_cast<f32>(i);
			if (s > 0.0f)
				v += 0.3f * fminf(s * 200.0f, 1.0f) * expf(-5.0f * s) * (tone(notes[i], s) + 0.3f * tone(2.0f * notes[i], s));
		}
		return v;
	});
}

} // namespace crates
