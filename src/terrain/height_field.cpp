#include <nucleus/height_field.hpp>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace nucleus {

HeightField::~HeightField()
{
	release();
}

Result HeightField::allocate(u32 pointsX, u32 pointsZ, f32 spacing, const Point3 &centre)
{
	if (pointsX < 2 || pointsX > kMaxPoints || pointsZ < 2 || pointsZ > kMaxPoints ||
		!(spacing > 0.0f && spacing < 1e6f))
		return Result::ErrInvalidArgument;
	release();
	// The SPUs fetch 16 bytes at a time, the last ones too.
	heights_ = static_cast<f32 *>(malloc((pointsX * pointsZ * sizeof(f32) + 15) & ~static_cast<size_t>(15)));
	if (!heights_)
		return Result::ErrOutOfMemory;
	pointsX_ = pointsX;
	pointsZ_ = pointsZ;
	spacing_ = spacing;
	origin_ = Point3(centre.getX() - 0.5f * spacing * static_cast<f32>(pointsX - 1), centre.getY(),
					 centre.getZ() - 0.5f * spacing * static_cast<f32>(pointsZ - 1));
	return Result::Ok;
}

Result HeightField::finish()
{
	lowest_ = highest_ = heights_[0];
	for (u32 i = 0; i < pointsX_ * pointsZ_; ++i) {
		const f32 h = heights_[i];
		if (!(fabsf(h) < 1e6f)) {	// also not a number
			release();
			return Result::ErrInvalidArgument;
		}
		lowest_ = h < lowest_ ? h : lowest_;
		highest_ = h > highest_ ? h : highest_;
	}
	return Result::Ok;
}

Result HeightField::create(const f32 *heights, u32 pointsX, u32 pointsZ, f32 spacing, const Point3 &centre)
{
	if (!heights)
		return Result::ErrInvalidArgument;
	const Result r = allocate(pointsX, pointsZ, spacing, centre);
	if (!ok(r))
		return r;
	memcpy(heights_, heights, pointsX * pointsZ * sizeof(f32));
	return finish();
}

Result HeightField::loadRaw16(const char *path, u32 pointsX, u32 pointsZ, f32 spacing, f32 lowest, f32 highest,
							  const Point3 &centre)
{
	if (!path)
		return Result::ErrInvalidArgument;
	Result r = allocate(pointsX, pointsZ, spacing, centre);
	if (!ok(r))
		return r;
	FILE *f = fopen(path, "rb");
	if (!f) {
		printf("nucleus: cannot open %s\n", path);
		release();
		return Result::ErrFileRead;
	}
	// The file into the array's second half: turned into floats from the front, none is
	// overwritten before it was read.
	const u32 count = pointsX * pointsZ;
	u8 *raw = reinterpret_cast<u8 *>(heights_) + count * 2;
	const size_t got = fread(raw, 1, count * 2, f);
	const bool failed = ferror(f) != 0, more = fgetc(f) != EOF;
	fclose(f);
	if (failed || got != count * 2 || more) {
		printf("nucleus: %s: %s\n", path, failed ? "cannot be read" : "not a raw 16-bit file of that many points");
		release();
		return failed ? Result::ErrFileRead : Result::ErrInvalidData;
	}
	const f32 scale = (highest - lowest) / 65535.0f;
	for (u32 i = 0; i < count; ++i) {
		const u32 h = raw[2 * i] | static_cast<u32>(raw[2 * i + 1]) << 8;
		heights_[i] = lowest + scale * static_cast<f32>(h);
	}
	return finish();
}

void HeightField::release()
{
	free(heights_);
	heights_ = nullptr;
	pointsX_ = pointsZ_ = 0;
	spacing_ = lowest_ = highest_ = 0.0f;
	origin_ = Point3(0.0f);
}

bool HeightField::contains(f32 x, f32 z) const
{
	if (!heights_)
		return false;
	const f32 px = (x - origin_.getX()) / spacing_, pz = (z - origin_.getZ()) / spacing_;
	return px >= 0.0f && pz >= 0.0f && px <= static_cast<f32>(pointsX_ - 1) && pz <= static_cast<f32>(pointsZ_ - 1);
}

void HeightField::locate(f32 x, f32 z, u32 &ix, u32 &iz, f32 &fx, f32 &fz) const
{
	const f32 mostX = static_cast<f32>(pointsX_ - 1), mostZ = static_cast<f32>(pointsZ_ - 1);
	f32 px = (x - origin_.getX()) / spacing_, pz = (z - origin_.getZ()) / spacing_;
	px = px > 0.0f ? (px < mostX ? px : mostX) : 0.0f;
	pz = pz > 0.0f ? (pz < mostZ ? pz : mostZ) : 0.0f;
	ix = static_cast<u32>(px);
	iz = static_cast<u32>(pz);
	if (ix > pointsX_ - 2)	// the far edge belongs to the last square
		ix = pointsX_ - 2;
	if (iz > pointsZ_ - 2)
		iz = pointsZ_ - 2;
	fx = px - static_cast<f32>(ix);
	fz = pz - static_cast<f32>(iz);
}

f32 HeightField::height(f32 x, f32 z) const
{
	if (!heights_)
		return 0.0f;
	u32 ix, iz;
	f32 fx, fz;
	locate(x, z, ix, iz, fx, fz);
	const f32 *near = heights_ + iz * pointsX_ + ix, *far = near + pointsX_;
	const f32 h = fx + fz <= 1.0f ? near[0] + (near[1] - near[0]) * fx + (far[0] - near[0]) * fz
								  : far[1] + (far[0] - far[1]) * (1.0f - fx) + (near[1] - far[1]) * (1.0f - fz);
	return origin_.getY() + h;
}

Vector3 HeightField::pointNormal(u32 ix, u32 iz) const
{
	const u32 x0 = ix > 0 ? ix - 1 : 0, x1 = ix + 1 < pointsX_ ? ix + 1 : ix;
	const u32 z0 = iz > 0 ? iz - 1 : 0, z1 = iz + 1 < pointsZ_ ? iz + 1 : iz;
	const f32 *row = heights_ + iz * pointsX_;
	const f32 dx = (row[x1] - row[x0]) / (static_cast<f32>(x1 - x0) * spacing_);
	const f32 dz = (heights_[z1 * pointsX_ + ix] - heights_[z0 * pointsX_ + ix]) / (static_cast<f32>(z1 - z0) * spacing_);
	return normalize(Vector3(-dx, 1.0f, -dz));
}

Vector3 HeightField::normal(f32 x, f32 z) const
{
	if (!heights_)
		return Vector3(0.0f, 1.0f, 0.0f);
	u32 ix, iz;
	f32 fx, fz;
	locate(x, z, ix, iz, fx, fz);
	// The triangle's corners, weighted as the GPU does.
	const bool first = fx + fz <= 1.0f;
	const Vector3 a = first ? pointNormal(ix, iz) : pointNormal(ix + 1, iz + 1);
	const Vector3 b = pointNormal(ix + 1, iz), c = pointNormal(ix, iz + 1);
	const f32 wb = first ? fx : 1.0f - fz, wc = first ? fz : 1.0f - fx, wa = 1.0f - wb - wc;
	return normalize(Vector3(a.getX() * wa + b.getX() * wb + c.getX() * wc, a.getY() * wa + b.getY() * wb + c.getY() * wc,
							 a.getZ() * wa + b.getZ() * wb + c.getZ() * wc));
}

} // namespace nucleus
