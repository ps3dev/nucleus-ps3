/*! \file nucleus/frustum.hpp
\brief View frustum culling.
*/

#ifndef NUCLEUS_FRUSTUM_HPP
#define NUCLEUS_FRUSTUM_HPP

#include <ppu-types.h>

#include <nucleus/math.hpp>

namespace nucleus {

/*! \brief A view frustum as six inward-facing planes.

Each plane holds its unit normal in xyz and its distance in w. They are extracted from a
view-projection matrix (Gribb / Hartmann, OpenGL clip space with z in [-w, w]).
*/
class Frustum {
public:
	/*! \brief The planes, as indices for plane(). */
	enum Plane {
		Left,			/*!< \brief The left plane. */
		Right,			/*!< \brief The right plane. */
		Bottom,			/*!< \brief The bottom plane. */
		Top,			/*!< \brief The top plane. */
		Near,			/*!< \brief The near plane. */
		Far,			/*!< \brief The far plane. */
		PlaneCount		/*!< \brief The number of planes. */
	};

	/*! \brief Creates a frustum without planes: call set() before using it. */
	Frustum() = default;

	/*! \brief Creates the frustum of a view-projection matrix, as set().

	\param viewProjection Projection times view (Camera::viewProjection()).
	*/
	explicit Frustum(const Matrix4 &viewProjection) { set(viewProjection); }

	/*! \brief Takes the planes from a view-projection matrix.

	\param viewProjection Projection times view (Camera::viewProjection()).
	*/
	void set(const Matrix4 &viewProjection);

	/*! \brief Tests a sphere against the frustum.

	\param centre The sphere's centre, in the space the matrix maps from (world space).
	\param radius The sphere's radius.
	\return True if the sphere is at least partly inside. A sphere near a corner outside may pass
	too.
	*/
	bool intersectsSphere(const Point3 &centre, float radius) const;

	/*! \brief Returns one of the planes.

	\param p Which one.
	\return The normal, pointing inwards, in xyz and the distance in w.
	*/
	const Vector4 &plane(Plane p) const { return planes_[p]; }

private:
	Vector4 planes_[PlaneCount];
};

} // namespace nucleus

#endif
