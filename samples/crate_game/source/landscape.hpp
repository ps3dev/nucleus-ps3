// The game's landscape: hills with a level place under each platform, and mountains around them.
#pragma once

#include <nucleus/height_field.hpp>
#include <nucleus/result.hpp>

namespace crates {

using namespace nucleus;

// How the crates stand on a platform.
enum class Stack : u8 { Wall, Tower, Pyramid, Columns, Block, Steps };

struct Site {
	f32 x, z;			// its middle
	f32 halfX, halfZ;	// the platform's half width and depth
	Stack stack;
};

constexpr u32 kSites = 6;
extern const Site kSite[kSites];
constexpr f32 kPlatformHeight = 2.4f;	// more than the player can jump, even from a crate
constexpr f32 kEdge = 112.0f;			// the player and all things stay within this of the middle

// Random values at whole numbers, smooth in between; the same again after `period`.
f32 noise(f32 x, f32 y, u32 period);

Result createHills(HeightField &field);

// 1 on the level places, 0 away from them.
f32 levelPlace(f32 x, f32 z);

} // namespace crates
