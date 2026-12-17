#ifndef NUCLEUS_FRUSTUM_HPP
#define NUCLEUS_FRUSTUM_HPP

#include <ppu-types.h>

#include <nucleus/math.hpp>

namespace nucleus {

// View frustum as six inward-facing planes (xyz = unit normal, w = distance), extracted from a
// view-projection matrix (Gribb / Hartmann, OpenGL clip space z in [-w, w]).
class Frustum {
public:
	enum Plane { Left, Right, Bottom, Top, Near, Far, PlaneCount };

	Frustum() = default;
	explicit Frustum(const Matrix4 &viewProjection) { set(viewProjection); }

	void set(const Matrix4 &viewProjection);

	// True if the sphere is at least partly inside.
	bool intersectsSphere(const Point3 &centre, float radius) const;

	const Vector4 &plane(Plane p) const { return planes_[p]; }

private:
	Vector4 planes_[PlaneCount];
};

} // namespace nucleus

#endif
