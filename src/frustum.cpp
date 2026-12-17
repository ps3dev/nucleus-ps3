#include <nucleus/frustum.hpp>

namespace nucleus {

namespace {

Vector4 normalizePlane(const Vector4 &p)
{
	const float len = length(p.getXYZ());
	return len > 0.0f ? p / len : p;
}

} // namespace

void Frustum::set(const Matrix4 &m)
{
	// Rows of m are the columns of its transpose.
	const Matrix4 t = transpose(m);
	const Vector4 r0 = t.getCol0(), r1 = t.getCol1(), r2 = t.getCol2(), r3 = t.getCol3();

	planes_[Left] = normalizePlane(r3 + r0);
	planes_[Right] = normalizePlane(r3 - r0);
	planes_[Bottom] = normalizePlane(r3 + r1);
	planes_[Top] = normalizePlane(r3 - r1);
	planes_[Near] = normalizePlane(r3 + r2);
	planes_[Far] = normalizePlane(r3 - r2);
}

bool Frustum::intersectsSphere(const Point3 &centre, float radius) const
{
	const Vector4 c(Vector3(centre), 1.0f);
	for (u32 i = 0; i < PlaneCount; ++i) {
		if (dot(planes_[i], c) < -radius)
			return false;
	}
	return true;
}

} // namespace nucleus
