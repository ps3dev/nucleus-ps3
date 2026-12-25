#include "village.hpp"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include <initializer_list>

namespace lamplighter {

struct Village::House {
	f32 x, z, halfX, halfZ, height;	// of its walls
	bool ridgeAlongX;
	s8 doorX, doorZ;				// the side its door is on
	f32 base = 0.0f;				// what it stands on
	f32 tint[3] = {1.0f, 1.0f, 1.0f};
};

namespace {

constexpr f32 kPitch = 0.66f;	// of the roofs, radians
constexpr f32 kOver = 0.4f;		// how far they stand out
constexpr f32 kThick = 0.09f;	// half of that

const struct {
	f32 x, z, y;
} kLampAt[kLamps] = {
	{-5.5f, -5.5f, 0}, {5.5f, -5.5f, 0}, {-5.5f, 5.5f, 0}, {5.5f, 5.5f, 0},		// around the square
	{-9.3f, -9.5f, 0}, {-0.25f, -20.7f, 0}, {10.6f, -18.5f, 0}, {20.7f, -20.7f, 0}, {-20.5f, -20.0f, 0},
	{-20.3f, -9.2f, 0}, {-10.6f, 1.0f, 0}, {-20.3f, 1.0f, 0}, {-20.3f, 12.3f, 0}, {-9.8f, 12.5f, 0},
	{-10.5f, 20.6f, 0}, {-1.6f, 20.7f, 0}, {4.5f, 20.2f, 0}, {11.4f, 20.0f, 0}, {20.6f, 20.2f, 0},
	{11.5f, 9.0f, 0}, {20.6f, 9.0f, 0},
	{13.2f, -8.9f, kTerrace}, {13.2f, 4.9f, kTerrace}, {21.0f, 1.5f, kTerrace},
};

// Two on two in the corner by the square, the others about.
const struct {
	f32 x, y, z;
} kCrateAt[kCrates] = {
	{7.6f, 0, -6.6f}, {8.5f, 0, -6.6f}, {8.05f, 1, -6.6f}, {-11.0f, 0, -9.6f}, {-10.1f, 0, 7.0f},
	{-10.1f, 0, 7.9f}, {10.4f, 0, 14.0f}, {10.4f, 0, 14.9f}, {10.4f, 1, 14.45f}, {20.5f, 0, -12.2f},
};

} // namespace

Box &Village::add(const Point3 &centre, const Vector3 &half, Surface surface, bool solid)
{
	if (boxCount_ == kMaxBoxes) {
		printf("lamplighter: too many boxes\n");
		abort();
	}
	Box &b = boxes_[boxCount_++];
	b = Box();
	b.centre = centre;
	b.half = half;
	b.surface = surface;
	b.solid = solid;
	return b;
}

void Village::addHouse(const House &h)
{
	const auto tint = [&h](f32 *t) {
		for (u32 i = 0; i < 3; ++i)
			t[i] = h.tint[i];
	};
	const f32 top = h.base + h.height, middle = h.base + 0.5f * h.height;
	tint(add(Point3(h.x, middle, h.z), Vector3(h.halfX, 0.5f * h.height, h.halfZ), Surface::Plaster).tint);
	add(Point3(h.x, h.base + 0.2f, h.z), Vector3(h.halfX + 0.05f, 0.2f, h.halfZ + 0.05f), Surface::Blocks, false);

	// Beams: at the corners, and around under the roof.
	for (const f32 sx : {-1.0f, 1.0f})
		for (const f32 sz : {-1.0f, 1.0f})
			add(Point3(h.x + sx * (h.halfX - 0.08f), middle, h.z + sz * (h.halfZ - 0.08f)), Vector3(0.12f, 0.5f * h.height - 0.01f, 0.12f),
				Surface::Wood, false);
	add(Point3(h.x, top - 0.12f, h.z), Vector3(h.halfX + 0.03f, 0.11f, h.halfZ + 0.03f), Surface::Wood, false);

	// The roof: two slabs, from the ridge down over the walls.
	const f32 across = h.ridgeAlongX ? h.halfZ : h.halfX, along = (h.ridgeAlongX ? h.halfX : h.halfZ) + kOver;
	const f32 slab = 0.5f * (across + kOver) / cosf(kPitch);
	for (const f32 side : {-1.0f, 1.0f}) {
		const f32 out = side * (0.5f * (across + kOver) + kThick * sinf(kPitch));
		const f32 y = top + across * tanf(kPitch) - slab * sinf(kPitch) + kThick * cosf(kPitch);
		if (h.ridgeAlongX)
			add(Point3(h.x, y, h.z + out), Vector3(along, kThick, slab + kThick), Surface::Roof).tiltX = side * kPitch;
		else
			add(Point3(h.x + out, y, h.z), Vector3(slab + kThick, kThick, along), Surface::Roof).tiltZ = -side * kPitch;
		Gable &g = gables_[gableCount_++];
		const f32 peak = top + across * tanf(kPitch);
		if (h.ridgeAlongX)
			g = {Point3(h.x + side * h.halfX, top, h.z + side * across), Point3(h.x + side * h.halfX, top, h.z - side * across),
				 Point3(h.x + side * h.halfX, peak, h.z)};
		else
			g = {Point3(h.x - side * across, top, h.z + side * h.halfZ), Point3(h.x + side * across, top, h.z + side * h.halfZ),
				 Point3(h.x, peak, h.z + side * h.halfZ)};
		tint(g.tint);
	}

	// Its door, and a window or two on every side.
	for (const s32 dx : {-1, 0, 1})
		for (const s32 dz : {-1, 0, 1}) {
			if ((dx == 0) == (dz == 0))
				continue;
			const f32 x = static_cast<f32>(dx), z = static_cast<f32>(dz);
			const f32 wide = dx ? h.halfZ : h.halfX;	// half of this wall
			const bool door = dx == h.doorX && dz == h.doorZ;
			const auto on = [&](f32 at, f32 y, f32 halfWide, f32 halfHigh, f32 proud, Surface s) {
				const Point3 c(h.x + x * h.halfX + (dx ? 0.0f : at), h.base + y, h.z + z * h.halfZ + (dx ? at : 0.0f));
				add(c, dx ? Vector3(proud, halfHigh, halfWide) : Vector3(halfWide, halfHigh, proud), s, false);
			};
			if (door) {
				on(0.0f, 1.12f, 0.62f, 1.12f, 0.06f, Surface::Wood);
				on(0.0f, 1.02f, 0.48f, 1.0f, 0.09f, Surface::Wood);
			}
			for (const f32 side : {-1.0f, 1.0f}) {
				const f32 at = side * (door ? 0.62f : 0.5f) * wide;
				if (door && wide < 2.6f)
					continue;
				on(at, 1.75f, 0.5f, 0.55f, 0.05f, Surface::Wood);
				on(at, 1.75f, 0.4f, 0.45f, 0.07f, Surface::Window);
				on(at, 1.75f, 0.03f, 0.45f, 0.08f, Surface::Wood);
				on(at, 1.16f, 0.56f, 0.04f, 0.12f, Surface::Wood);
			}
		}
}

void Village::addLamp(const Point3 &foot)
{
	const auto at = [&foot](f32 y) { return foot + Vector3(0.0f, y, 0.0f); };
	add(at(0.12f), Vector3(0.18f, 0.12f, 0.18f), Surface::Blocks);
	add(at(1.2f), Vector3(0.06f, 1.2f, 0.06f), Surface::Wood);
	add(at(2.38f), Vector3(0.14f, 0.03f, 0.14f), Surface::Wood, false);
	add(at(2.74f), Vector3(0.18f, 0.03f, 0.18f), Surface::Wood, false);
	add(at(2.80f), Vector3(0.10f, 0.04f, 0.10f), Surface::Wood, false);
}

void Village::build()
{
	boxCount_ = gableCount_ = 0;
	add(Point3(0.0f, -0.5f, 0.0f), Vector3(kInside + 1.0f, 0.5f, kInside + 1.0f), Surface::Cobbles);

	// The wall around, with the gate in the south.
	for (const f32 side : {-1.0f, 1.0f}) {
		add(Point3(side * (kInside + 0.5f), 2.0f, 0.0f), Vector3(0.5f, 2.0f, kInside + 1.0f), Surface::Blocks);
		add(Point3(0.0f, 2.0f, side * (kInside + 0.5f)), Vector3(kInside, 2.0f, 0.5f), Surface::Blocks);
		add(Point3(side * (kInside + 0.5f), 4.1f, 0.0f), Vector3(0.62f, 0.1f, kInside + 1.1f), Surface::Blocks, false);
		add(Point3(0.0f, 4.1f, side * (kInside + 0.5f)), Vector3(kInside, 0.1f, 0.62f), Surface::Blocks, false);
	}
	add(Point3(0.6f, 1.5f, kInside), Vector3(1.5f, 1.5f, 0.12f), Surface::Wood, false);
	add(Point3(0.6f, 3.15f, kInside), Vector3(1.8f, 0.15f, 0.2f), Surface::Blocks, false);

	// The raised part: a step's height missing from its stairs in the west and the south.
	const f32 west = 12.0f, south = 6.0f, north = -10.0f, half = 0.5f * (kInside - west);
	add(Point3(west + half, 0.5f * kTerrace - 0.05f, 0.5f * (north + south)), Vector3(half, 0.5f * kTerrace - 0.05f, 0.5f * (south - north)),
		Surface::Blocks);
	add(Point3(west + half, kTerrace - 0.05f, 0.5f * (north + south)), Vector3(half + 0.08f, 0.05f, 0.5f * (south - north) + 0.08f),
		Surface::Cobbles);
	constexpr u32 kSteps = 7;
	const f32 rise = kTerrace / static_cast<f32>(kSteps + 1), deep = 0.4f;
	for (u32 i = 0; i < kSteps; ++i) {
		const f32 h = 0.5f * rise * static_cast<f32>(i + 1), out = deep * static_cast<f32>(kSteps - i) - 0.5f * deep;
		add(Point3(west - out, h, 0.0f), Vector3(0.5f * deep, h, 1.5f), Surface::Blocks);
		add(Point3(17.5f, h, south + out), Vector3(1.5f, h, 0.5f * deep), Surface::Blocks);
	}
	// A low wall along its edges, open at the stairs.
	const auto low = [this](f32 x0, f32 z0, f32 x1, f32 z1, f32 y) {
		const Vector3 h(fmaxf(0.5f * fabsf(x1 - x0), 0.18f), 0.45f, fmaxf(0.5f * fabsf(z1 - z0), 0.18f));
		const Point3 c(0.5f * (x0 + x1), y + 0.45f, 0.5f * (z0 + z1));
		add(c, h, Surface::Blocks);
		add(c + Vector3(0.0f, 0.49f, 0.0f), h + Vector3(0.05f, -0.41f, 0.05f), Surface::Blocks, false);
	};
	low(west + 0.2f, north, west + 0.2f, -1.5f, kTerrace);
	low(west + 0.2f, 1.5f, west + 0.2f, south, kTerrace);
	low(west + 0.4f, south - 0.2f, 16.0f, south - 0.2f, kTerrace);
	low(19.0f, south - 0.2f, kInside, south - 0.2f, kTerrace);
	low(west + 0.4f, north + 0.2f, kInside, north + 0.2f, kTerrace);

	// Low walls about the square: one can jump over them.
	low(-8.5f, -7.0f, -8.5f, -2.0f, 0.0f);
	low(-8.5f, 7.6f, -4.5f, 7.6f, 0.0f);
	low(9.0f, 3.5f, 9.0f, 8.5f, 0.0f);
	low(4.0f, -8.3f, 9.0f, -8.3f, 0.0f);

	// The fountain.
	for (const f32 side : {-1.0f, 1.0f}) {
		add(Point3(side * 1.6f, 0.3f, 0.0f), Vector3(0.18f, 0.3f, 1.78f), Surface::Blocks);
		add(Point3(0.0f, 0.3f, side * 1.6f), Vector3(1.42f, 0.3f, 0.18f), Surface::Blocks);
	}
	add(Point3(0.0f, 0.2f, 0.0f), Vector3(1.42f, 0.2f, 1.42f), Surface::Water);
	add(Point3(0.0f, 0.8f, 0.0f), Vector3(0.28f, 0.8f, 0.28f), Surface::Blocks);
	add(Point3(0.0f, 1.65f, 0.0f), Vector3(0.6f, 0.08f, 0.6f), Surface::Blocks);

	static const House kHouses[] = {
		{-14.0f, -14.0f, 4.0f, 3.0f, 3.4f, true, 0, 1, 0.0f, {1.0f, 0.93f, 0.8f}},
		{-4.5f, -13.0f, 3.0f, 4.0f, 3.8f, false, 0, 1, 0.0f, {0.95f, 0.8f, 0.7f}},
		{5.0f, -14.0f, 4.0f, 3.0f, 3.3f, true, 0, 1, 0.0f, {0.85f, 0.9f, 0.88f}},
		{16.0f, -16.0f, 3.5f, 3.0f, 3.4f, true, -1, 0, 0.0f, {1.0f, 0.88f, 0.72f}},
		{-15.0f, -3.5f, 3.0f, 4.0f, 3.6f, false, 1, 0, 0.0f, {0.9f, 0.88f, 0.95f}},
		{-14.5f, 7.0f, 3.5f, 3.5f, 3.4f, true, 1, 0, 0.0f, {1.0f, 0.95f, 0.88f}},
		{-15.0f, 16.5f, 3.0f, 2.5f, 3.0f, true, 1, 0, 0.0f, {0.95f, 0.82f, 0.66f}},
		{-5.0f, 13.5f, 3.5f, 3.5f, 3.8f, false, 0, -1, 0.0f, {0.88f, 0.92f, 0.84f}},
		{5.0f, 14.0f, 4.0f, 3.0f, 3.4f, true, 0, -1, 0.0f, {1.0f, 0.85f, 0.75f}},
		{18.0f, -5.5f, 3.0f, 2.8f, 3.0f, true, 0, 1, kTerrace, {0.96f, 0.92f, 0.86f}},
		{16.0f, 14.0f, 2.5f, 2.5f, 6.5f, false, -1, 0, 0.0f, {0.8f, 0.8f, 0.82f}},		// the tower
	};
	for (const House &h : kHouses)
		addHouse(h);
	for (u32 i = 0; i < kLamps; ++i)
		addLamp(lamp(i));
}

Point3 Village::lamp(u32 i) const { return Point3(kLampAt[i].x, kLampAt[i].y, kLampAt[i].z); }

Point3 Village::crate(u32 i) const
{
	return Point3(kCrateAt[i].x, kCrateHalf * (1.0f + 2.0f * kCrateAt[i].y), kCrateAt[i].z);
}

f32 Village::floor(f32 x, f32 z, f32 from, f32 reach) const
{
	f32 best = -1.0f;
	for (u32 i = 0; i < boxCount_; ++i) {
		const Box &b = boxes_[i];
		if (!b.solid || b.tiltX != 0.0f || b.tiltZ != 0.0f || fabsf(x - b.centre.getX()) > b.half.getX() ||
			fabsf(z - b.centre.getZ()) > b.half.getZ())
			continue;
		const f32 top = b.centre.getY() + b.half.getY();
		if (top <= from + reach && top > best)
			best = top;
	}
	return best;
}

} // namespace lamplighter
