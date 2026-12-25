#include "landscape.hpp"

#include <math.h>
#include <stdlib.h>

namespace crates {

const Site kSite[kSites] = {
	{0.0f, -17.0f, 2.3f, 0.7f, Stack::Steps},
	{19.0f, -8.0f, 1.1f, 1.1f, Stack::Tower},
	{-21.0f, -5.0f, 1.5f, 1.5f, Stack::Pyramid},
	{33.0f, 17.0f, 2.1f, 0.7f, Stack::Columns},
	{-16.0f, 25.0f, 1.5f, 1.5f, Stack::Block},
	{10.0f, 37.0f, 1.9f, 0.7f, Stack::Wall},
};

namespace {

constexpr f32 kLevel = 5.0f, kBlend = 13.0f;	// a level place's radius, and where the hills go on

f32 smooth(f32 from, f32 to, f32 v)
{
	const f32 t = fminf(fmaxf((v - from) / (to - from), 0.0f), 1.0f);
	return t * t * (3.0f - 2.0f * t);
}

f32 hills(f32 x, f32 z)
{
	f32 h = 0.0f, size = 40.0f, rise = 11.0f;
	for (u32 k = 0; k < 4; ++k, size *= 0.5f, rise *= 0.35f)
		h += rise * noise((x + 200.0f) / size, (z + 200.0f) / size, 1024);
	return h + 34.0f * smooth(60.0f, 125.0f, sqrtf(x * x + z * z));	// mountains all around
}

f32 levelAt(f32 x, f32 z, f32 px, f32 pz)
{
	const f32 dx = x - px, dz = z - pz;
	return 1.0f - smooth(kLevel, kBlend, sqrtf(dx * dx + dz * dz));
}

} // namespace

f32 noise(f32 x, f32 y, u32 period)
{
	const f32 fx = floorf(x), fy = floorf(y);
	const f32 tx = x - fx, ty = y - fy, sx = tx * tx * (3.0f - 2.0f * tx), sy = ty * ty * (3.0f - 2.0f * ty);
	const auto value = [&](u32 dx, u32 dy) {
		u32 h = (static_cast<u32>(fx) + dx) % period * 374761393u + (static_cast<u32>(fy) + dy) % period * 668265263u;
		h = (h ^ (h >> 13)) * 1274126177u;
		return static_cast<f32>((h ^ (h >> 16)) & 0xffff) / 65535.0f;
	};
	const f32 a = value(0, 0) + (value(1, 0) - value(0, 0)) * sx;
	const f32 b = value(0, 1) + (value(1, 1) - value(0, 1)) * sx;
	return a + (b - a) * sy;
}

f32 levelPlace(f32 x, f32 z)
{
	f32 most = 0.0f;
	for (const Site &s : kSite)
		most = fmaxf(most, levelAt(x, z, s.x, s.z));
	return most;
}

Result createHills(HeightField &field)
{
	constexpr u32 kPoints = 257;
	f32 *heights = static_cast<f32 *>(malloc(kPoints * kPoints * sizeof(f32)));
	if (!heights)
		return Result::ErrOutOfMemory;
	f32 level[kSites];
	for (u32 i = 0; i < kSites; ++i)
		level[i] = hills(kSite[i].x, kSite[i].z);
	for (u32 iz = 0; iz < kPoints; ++iz)
		for (u32 ix = 0; ix < kPoints; ++ix) {
			const f32 x = static_cast<f32>(ix) - 128.0f, z = static_cast<f32>(iz) - 128.0f;
			f32 h = hills(x, z);
			for (u32 i = 0; i < kSites; ++i)
				h += (level[i] - h) * levelAt(x, z, kSite[i].x, kSite[i].z);
			heights[iz * kPoints + ix] = h;
		}
	const Result r = field.create(heights, kPoints, kPoints, 1.0f);
	free(heights);
	return r;
}

} // namespace crates
