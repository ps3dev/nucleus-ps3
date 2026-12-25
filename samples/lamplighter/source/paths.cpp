#include "paths.hpp"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "village.hpp"

namespace lamplighter {

namespace {

constexpr f32 kEdge = 0.5f * Paths::kCell * static_cast<f32>(Paths::kSide);
constexpr f32 kRoom = 0.36f;	// from a cell's middle to what stands in the way
constexpr f32 kHead = 1.85f;
constexpr s32 kStep = 45;		// centimetres up or down to the next cell at most: two of the stairs' steps

u32 column(f32 x)
{
	const s32 c = static_cast<s32>(floorf((x + kEdge) / Paths::kCell));
	return static_cast<u32>(c < 0 ? 0 : c >= static_cast<s32>(Paths::kSide) ? static_cast<s32>(Paths::kSide) - 1 : c);
}

} // namespace

Point3 Paths::place(u32 cell) const
{
	return Point3((static_cast<f32>(cell % kSide) + 0.5f) * kCell - kEdge, height(cell), (static_cast<f32>(cell / kSide) + 0.5f) * kCell - kEdge);
}

void Paths::build(const Village &village)
{
	clearObstacles();
	for (u32 cell = 0; cell < kCells; ++cell) {
		height_[cell] = 0;
		const Point3 p = place(cell);
		const f32 floor = village.floor(p.getX(), p.getZ(), 0.0f, kTerrace + 0.1f);
		height_[cell] = static_cast<s16>(floor * 100.0f + 0.5f);
		for (u32 i = 0; i < village.boxCount(); ++i) {
			const Box &b = village.box(i);
			if (!b.solid || b.tiltX != 0.0f || b.tiltZ != 0.0f || b.centre.getY() + b.half.getY() < floor + 0.01f * kStep ||
				b.centre.getY() - b.half.getY() > floor + kHead)
				continue;
			const f32 dx = fmaxf(fabsf(p.getX() - b.centre.getX()) - b.half.getX(), 0.0f);
			const f32 dz = fmaxf(fabsf(p.getZ() - b.centre.getZ()) - b.half.getZ(), 0.0f);
			if (dx * dx + dz * dz < kRoom * kRoom) {
				height_[cell] = -1;
				break;
			}
		}
	}
	for (u32 cell = 0; cell < kCells; ++cell) {
		links_[cell] = 0;
		u32 to;
		for (s32 dz = -1; dz <= 1 && walkable(cell); ++dz)
			for (s32 dx = -1; dx <= 1; ++dx)
				if ((dx || dz) && step(cell, dx, dz, to))
					links_[cell] = static_cast<u16>(links_[cell] | 1u << link(dx, dz));
	}

	// What cannot be reached from the start (the fountain, the tops of the walls) is left out: a
	// search for it would go through all the rest first.
	memset(state_, 0, sizeof(state_));
	const s32 start = nearest(village.start());
	u32 count = 0;
	if (start >= 0) {
		state_[start] = 1;
		cells_[count++] = static_cast<u16>(start);
	}
	for (u32 i = 0; i < count; ++i)
		for (s32 dz = -1; dz <= 1; ++dz)
			for (s32 dx = -1; dx <= 1; ++dx) {
				const u32 next = cells_[i] + static_cast<u32>(dz * static_cast<s32>(kSide) + dx);
				if ((links_[cells_[i]] >> link(dx, dz) & 1) && !state_[next]) {
					state_[next] = 1;
					cells_[count++] = static_cast<u16>(next);
				}
			}
	for (u32 cell = 0; cell < kCells; ++cell)
		if (!state_[cell])
			height_[cell] = -1;
}

// To a neighbour, by the heights. Across a corner only where both ways around it are free.
bool Paths::step(u32 from, s32 dx, s32 dz, u32 &to) const
{
	const s32 x = static_cast<s32>(from % kSide) + dx, z = static_cast<s32>(from / kSide) + dz;
	if (x < 0 || z < 0 || x >= static_cast<s32>(kSide) || z >= static_cast<s32>(kSide))
		return false;
	to = static_cast<u32>(z) * kSide + static_cast<u32>(x);
	if (!walkable(to) || abs(height_[to] - height_[from]) > kStep)
		return false;
	u32 side;
	return !dx || !dz || (step(from, dx, 0, side) && step(from, 0, dz, side));
}

void Paths::clearObstacles() { memset(extra_, 0, sizeof(extra_)); }

void Paths::addObstacle(const Point3 &where, f32 radius)
{
	const f32 around = radius + kRoom;
	const u32 x0 = column(where.getX() - around), x1 = column(where.getX() + around);
	const u32 z0 = column(where.getZ() - around), z1 = column(where.getZ() + around);
	for (u32 z = z0; z <= z1; ++z)
		for (u32 x = x0; x <= x1; ++x) {
			const Vector3 d = place(z * kSide + x) - where;
			if (d.getX() * d.getX() + d.getZ() * d.getZ() < around * around)
				extra_[z * kSide + x] = 60;		// as far as three metres
		}
}

// The walkable cell closest to a place, no more than two metres off.
s32 Paths::nearest(const Point3 &p) const
{
	const s32 cx = static_cast<s32>(column(p.getX())), cz = static_cast<s32>(column(p.getZ()));
	s32 best = -1;
	f32 bestFar = 1e9f;
	for (s32 z = cz - 4; z <= cz + 4; ++z)
		for (s32 x = cx - 4; x <= cx + 4; ++x) {
			if (x < 0 || z < 0 || x >= static_cast<s32>(kSide) || z >= static_cast<s32>(kSide))
				continue;
			const u32 cell = static_cast<u32>(z) * kSide + static_cast<u32>(x);
			if (!walkable(cell))
				continue;
			const Vector3 d = place(cell) - p;
			const f32 dx = d.getX(), dy = d.getY(), dz = d.getZ();
			const f32 far = dx * dx + dz * dz + 4.0f * dy * dy;		// rather on the same level
			if (far < bestFar) {
				bestFar = far;
				best = static_cast<s32>(cell);
			}
		}
	return best;
}

void Paths::push(u32 cell, u32 total)
{
	if (heapCount_ == kCells * 4)
		return;
	u32 i = heapCount_++;
	for (; i && heap_[(i - 1) / 2].total > total; i = (i - 1) / 2)
		heap_[i] = heap_[(i - 1) / 2];
	heap_[i].total = total;
	heap_[i].cell = static_cast<u16>(cell);
}

u32 Paths::pop()
{
	const u32 cell = heap_[0].cell;
	const Entry last = heap_[--heapCount_];
	u32 i = 0;
	for (u32 child; (child = 2 * i + 1) < heapCount_; i = child) {
		if (child + 1 < heapCount_ && heap_[child + 1].total < heap_[child].total)
			++child;
		if (heap_[child].total >= last.total)
			break;
		heap_[i] = heap_[child];
	}
	heap_[i] = last;
	return cell;
}

bool Paths::find(const Point3 &from, const Point3 &to, Way &way)
{
	way.count = 0;
	looked_ = cost_ = 0;
	const s32 start = nearest(from), goal = nearest(to);
	if (start < 0 || goal < 0)
		return false;
	const s32 gx = goal % static_cast<s32>(kSide), gz = goal / static_cast<s32>(kSide);
	const auto left = [gx, gz](u32 cell) {	// at least: 10 a cell, 14 across a corner
		const s32 dx = abs(static_cast<s32>(cell % kSide) - gx), dz = abs(static_cast<s32>(cell / kSide) - gz);
		return static_cast<u32>(dx > dz ? 10 * dx + 4 * dz : 10 * dz + 4 * dx);
	};
	memset(state_, 0, sizeof(state_));
	heapCount_ = 0;
	so_[start] = 0;
	state_[start] = 1;
	push(static_cast<u32>(start), left(static_cast<u32>(start)));
	bool found = false;
	while (heapCount_) {
		const u32 cell = pop();
		if (state_[cell] == 2)
			continue;	// an older entry: it was reached a shorter way since
		state_[cell] = 2;
		++looked_;
		if (cell == static_cast<u32>(goal)) {
			found = true;
			break;
		}
		for (s32 dz = -1; dz <= 1; ++dz)
			for (s32 dx = -1; dx <= 1; ++dx) {
				const u32 next = cell + static_cast<u32>(dz * static_cast<s32>(kSide) + dx);
				if (!(links_[cell] >> link(dx, dz) & 1) || state_[next] == 2)
					continue;
				const u32 so = so_[cell] + (dx && dz ? 14 : 10) + extra_[next];
				if (state_[next] == 1 && so >= so_[next])
					continue;
				so_[next] = so;
				from_[next] = static_cast<u16>(cell);
				state_[next] = 1;
				push(next, so + left(next));
			}
	}
	if (!found)
		return false;
	cost_ = so_[goal];

	u32 count = 0;
	for (u32 cell = static_cast<u32>(goal); cell != static_cast<u32>(start); cell = from_[cell])
		cells_[count++] = static_cast<u16>(cell);
	// From the back of the list, the start: always on to the last cell one can walk straight to.
	Point3 at = place(static_cast<u32>(start));
	for (u32 i = count; i && way.count < kMaxCorners;) {
		u32 next = i - 1;
		while (next && straight(at, place(cells_[next - 1])))
			--next;
		at = place(cells_[next]);
		way.corners[way.count++] = at;
		i = next;
	}
	if (!count)
		way.corners[way.count++] = at;
	return true;
}

// Every cell the line crosses: walkable, reached with a step, and free of obstacles.
bool Paths::straight(const Point3 &from, const Point3 &to) const
{
	u32 x = column(from.getX()), z = column(from.getZ());
	const u32 endX = column(to.getX()), endZ = column(to.getZ());
	const Vector3 d = to - from;
	const f32 dx = d.getX(), dz = d.getZ();
	const s32 sx = dx > 0.0f ? 1 : -1, sz = dz > 0.0f ? 1 : -1;
	// Of the way: to the next line between columns and between rows, and from one to the next.
	const f32 stepX = fabsf(dx) > 1e-6f ? kCell / fabsf(dx) : 1e9f, stepZ = fabsf(dz) > 1e-6f ? kCell / fabsf(dz) : 1e9f;
	const f32 inX = (static_cast<f32>(from.getX()) + kEdge) / kCell - static_cast<f32>(x), inZ = (static_cast<f32>(from.getZ()) + kEdge) / kCell - static_cast<f32>(z);
	f32 nextX = stepX * (sx > 0 ? 1.0f - inX : inX), nextZ = stepZ * (sz > 0 ? 1.0f - inZ : inZ);
	u32 cell = z * kSide + x;
	if (!walkable(cell))
		return false;
	for (u32 guard = 0; (x != endX || z != endZ) && guard < 2 * kSide; ++guard) {
		s32 mx = 0, mz = 0;
		if (fabsf(nextX - nextZ) < 1e-4f) {		// through a corner
			mx = sx;
			mz = sz;
		} else if (nextX < nextZ) {
			mx = sx;
		} else {
			mz = sz;
		}
		if (mx) nextX += stepX;
		if (mz) nextZ += stepZ;
		const u32 next = cell + static_cast<u32>(mz * static_cast<s32>(kSide) + mx);
		if (!(links_[cell] >> link(mx, mz) & 1) || (extra_[next] && !extra_[cell]))
			return false;
		cell = next;
		x = cell % kSide;
		z = cell / kSide;
	}
	return x == endX && z == endZ;
}

} // namespace lamplighter
