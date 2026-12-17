#ifndef NUCLEUS_CAMERA_HPP
#define NUCLEUS_CAMERA_HPP

#include <nucleus/math.hpp>

namespace nucleus {

// A perspective camera: world position plus orientation (quaternion).
// The camera looks down its local -Z, +Y is up, +X right (OpenGL / vectormath convention).
class Camera {
public:
	Camera();

	void setPerspective(float fovYRadians, float aspect, float zNear, float zFar);
	void setAspect(float aspect) { aspect_ = aspect; }

	void setPosition(const Point3 &position) { position_ = position; }
	void setOrientation(const Quat &orientation) { orientation_ = normalize(orientation); }
	// Turns the camera about its own axes (local space): q is applied after the current
	// orientation, so pitch / yaw / roll stay relative to where the camera looks.
	void rotateLocal(const Quat &q) { orientation_ = normalize(orientation_ * q); }
	void pitch(float radians) { rotateLocal(Quat::rotationX(radians)); }	// + looks up
	void yaw(float radians) { rotateLocal(Quat::rotationY(radians)); }		// + turns left
	void roll(float radians) { rotateLocal(Quat::rotationZ(radians)); }		// + tilts left
	// Moves along the camera's own axes: x right, y up, -z forward.
	void moveLocal(const Vector3 &offset) { position_ += rotate(orientation_, offset); }

	// Places the camera at eye looking at target.
	void lookAt(const Point3 &eye, const Point3 &target, const Vector3 &up = Vector3::yAxis());

	const Point3 &position() const { return position_; }
	const Quat &orientation() const { return orientation_; }

	// Local axes in world space.
	Vector3 forward() const { return rotate(orientation_, -Vector3::zAxis()); }
	Vector3 right() const { return rotate(orientation_, Vector3::xAxis()); }
	Vector3 up() const { return rotate(orientation_, Vector3::yAxis()); }

	// world -> view: inverse of the camera's rigid transform.
	Matrix4 view() const;
	Matrix4 projection() const;
	Matrix4 viewProjection() const { return projection() * view(); }

	float fovY() const { return fovY_; }
	float aspect() const { return aspect_; }
	float zNear() const { return near_; }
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
