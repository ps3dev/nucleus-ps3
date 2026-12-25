// Finds ways through the village for the guards: a grid of half-metre cells with the height one
// stands at in each, searched with A*, and the way found pulled straight.
#pragma once

#include <ppu-types.h>

#include <nucleus/math.hpp>

namespace lamplighter {

using namespace nucleus;

class Village;

class Paths {
public:
	static constexpr f32 kCell = 0.5f;
	static constexpr u32 kSide = 88;	// cells
	static constexpr u32 kCells = kSide * kSide;
	static constexpr u32 kMaxCorners = 24;

	// A way: the corners after the start, the last one is where it leads.
	struct Way {
		Point3 corners[kMaxCorners];
		u32 count = 0;
	};

	void build(const Village &village);

	// Things that move (crates, other guards) are gone around where that is not far. Forgotten by
	// clearObstacles().
	void clearObstacles();
	void addObstacle(const Point3 &where, f32 radius);

	// The way between two places; each may lie a bit off the walkable cells. False: there is none.
	bool find(const Point3 &from, const Point3 &to, Way &way);

	// Whether one can walk straight from one place to the other.
	bool straight(const Point3 &from, const Point3 &to) const;

	bool walkable(u32 cell) const { return height_[cell] >= 0; }
	f32 height(u32 cell) const { return 0.01f * static_cast<f32>(height_[cell]); }
	Point3 place(u32 cell) const;
	u32 looked() const { return looked_; }	// cells the last search took up
	f32 cost() const { return 0.1f * kCell * static_cast<f32>(cost_); }	// of the last way, about its metres

private:
	s32 nearest(const Point3 &p) const;
	bool step(u32 from, s32 dx, s32 dz, u32 &to) const;
	static u32 link(s32 dx, s32 dz) { return static_cast<u32>((dz + 1) * 3 + dx + 1); }
	void push(u32 cell, u32 total);
	u32 pop();

	s16 height_[kCells];	// centimetres; -1: nobody can stand there
	u16 links_[kCells];		// to which neighbours one can step: a bit for each, link()
	u8 extra_[kCells];		// for obstacles
	u32 so_[kCells];		// the cost from the start
	u16 from_[kCells];
	u8 state_[kCells];		// 0: not seen, 1: in the heap, 2: done
	struct Entry {
		u32 total;
		u16 cell;
	};
	Entry heap_[kCells * 4];
	u32 heapCount_ = 0, looked_ = 0, cost_ = 0;
	u16 cells_[kCells];		// the way, cell by cell
};

} // namespace lamplighter
