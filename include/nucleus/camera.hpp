/*! \file nucleus/camera.hpp
\brief The perspective camera.
*/

#ifndef NUCLEUS_CAMERA_HPP
#define NUCLEUS_CAMERA_HPP

#include <nucleus/math.hpp>

namespace nucleus {

/*! \brief A perspective camera: a world position and an orientation.

The camera looks down its local -Z; +Y is up and +X right (the OpenGL and vectormath convention).
*/
class Camera {
public:
	/*! \brief A camera at the origin looking down -Z, with a default projection. */
	Camera();

	/*! \brief Sets the projection.

	\param fovYRadians The vertical field of view, in radians.
	\param aspect Width divided by height (Renderer::aspectRatio()).
	\param zNear Distance of the near plane, above 0.
	\param zFar Distance of the far plane, above zNear.
	*/
	void setPerspective(float fovYRadians, float aspect, float zNear, float zFar);

	/*! \brief Changes only the projection's aspect ratio.

	\param aspect Width divided by height.
	*/
	void setAspect(float aspect) { aspect_ = aspect; }

	/*! \brief Moves the camera.

	\param position Its new place in the world.
	*/
	void setPosition(const Point3 &position) { position_ = position; }

	/*! \brief Turns the camera to an absolute orientation.

	\param orientation Rotation from the camera's axes to the world's; it is normalized.
	*/
	void setOrientation(const Quat &orientation) { orientation_ = normalize(orientation); }

	/*! \brief Turns the camera about its own axes.

	The rotation is applied after the current orientation, so pitch, yaw and roll stay relative to
	where the camera looks.

	\param q The rotation, in the camera's space.
	*/
	void rotateLocal(const Quat &q) { orientation_ = normalize(orientation_ * q); }

	/*! \brief Turns the camera about its x axis.

	\param radians The angle; positive looks up.
	*/
	void pitch(float radians) { rotateLocal(Quat::rotationX(radians)); }

	/*! \brief Turns the camera about its y axis.

	\param radians The angle; positive turns left.
	*/
	void yaw(float radians) { rotateLocal(Quat::rotationY(radians)); }

	/*! \brief Turns the camera about its z axis.

	\param radians The angle; positive tilts left.
	*/
	void roll(float radians) { rotateLocal(Quat::rotationZ(radians)); }

	/*! \brief Moves the camera along its own axes.

	\param offset x to the right, y up, -z forward.
	*/
	void moveLocal(const Vector3 &offset) { position_ += rotate(orientation_, offset); }

	/*! \brief Places the camera at a point, looking at another.

	\param eye Where the camera is.
	\param target What it looks at.
	\param up The direction that is up in the picture; not parallel to the line of sight.
	*/
	void lookAt(const Point3 &eye, const Point3 &target, const Vector3 &up = Vector3::yAxis());

	/*! \brief Returns the camera's position in the world. */
	const Point3 &position() const { return position_; }
	/*! \brief Returns the camera's orientation in the world. */
	const Quat &orientation() const { return orientation_; }

	/*! \brief Returns the direction the camera looks in, in world space. */
	Vector3 forward() const { return rotate(orientation_, -Vector3::zAxis()); }
	/*! \brief Returns the camera's right, in world space. */
	Vector3 right() const { return rotate(orientation_, Vector3::xAxis()); }
	/*! \brief Returns the camera's up, in world space. */
	Vector3 up() const { return rotate(orientation_, Vector3::yAxis()); }

	/*! \brief Returns the matrix from world to view space: the inverse of the camera's rigid
	transform.
	*/
	Matrix4 view() const;

	/*! \brief Returns the matrix from view to clip space. */
	Matrix4 projection() const;
	/*! \brief Returns the matrix from world to clip space: projection() * view(). */
	Matrix4 viewProjection() const { return projection() * view(); }

	/*! \brief Returns the vertical field of view, in radians. */
	float fovY() const { return fovY_; }
	/*! \brief Returns the aspect ratio, width divided by height. */
	float aspect() const { return aspect_; }
	/*! \brief Returns the distance of the near plane. */
	float zNear() const { return near_; }
	/*! \brief Returns the distance of the far plane. */
	float zFar() const { return far_; }

private:
	Point3 position_;
	Quat orientation_;
	float fovY_;
	float aspect_;
	float near_;
	float far_;
};

} // namespace nucleus

#endif
