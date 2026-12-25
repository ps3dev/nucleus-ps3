// The village: where everything stands, in metres. The square is in the middle, x runs east, z south;
// a wall goes all around. Nothing here draws: village_view.cpp does.
#pragma once

#include <ppu-types.h>

#include <nucleus/math.hpp>

namespace lamplighter {

using namespace nucleus;

constexpr f32 kInside = 22.0f;		// from the middle to the wall around
constexpr f32 kTerrace = 1.6f;		// the height of the raised part in the east
constexpr f32 kLampHeight = 2.55f;	// of a lamp's light over the ground
constexpr u32 kLamps = 24;
constexpr u32 kCrates = 10;
constexpr f32 kCrateHalf = 0.4f;

enum class Surface : u8 { Cobbles, Blocks, Plaster, Roof, Wood, Water, Window, Iron, Count };

// A box; it may be tilted about one of the level axes, as roofs are.
struct Box {
	Point3 centre;
	Vector3 half;
	Surface surface;
	bool solid;		// stands in the way of people and the camera
	f32 tiltX = 0.0f, tiltZ = 0.0f;		// radians
	f32 tint[3] = {1.0f, 1.0f, 1.0f};
};

// The wall under a roof's end: a triangle, upright, from corner to corner and up to the top.
struct Gable {
	Point3 a, b, top;
	f32 tint[3] = {1.0f, 1.0f, 1.0f};
};

class Village {
public:
	static constexpr u32 kMaxBoxes = 768;
	static constexpr u32 kMaxGables = 32;

	void build();

	u32 boxCount() const { return boxCount_; }
	const Box &box(u32 i) const { return boxes_[i]; }
	u32 gableCount() const { return gableCount_; }
	const Gable &gable(u32 i) const { return gables_[i]; }

	Point3 lamp(u32 i) const;		// the foot of its post
	Point3 crate(u32 i) const;		// the middle of the crate, where it stands at first
	Point3 start() const { return Point3(-0.25f, 0.0f, 19.0f); }	// the player's, looking north

	// The height of what one can stand on at a place: the highest top of a solid box that lies no
	// more than `reach` over `from`. -1: there is none.
	f32 floor(f32 x, f32 z, f32 from, f32 reach) const;

private:
	struct House;
	Box &add(const Point3 &centre, const Vector3 &half, Surface surface, bool solid = true);
	void addHouse(const House &h);
	void addLamp(const Point3 &foot);

	Box boxes_[kMaxBoxes];
	Gable gables_[kMaxGables];
	u32 boxCount_ = 0;
	u32 gableCount_ = 0;
};

} // namespace lamplighter
