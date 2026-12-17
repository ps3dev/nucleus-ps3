#include <nucleus/camera.hpp>

namespace nucleus {

Camera::Camera()
	: position_(0.0f, 0.0f, 0.0f),
	  orientation_(Quat::identity()),
	  fovY_(degToRad(60.0f)),
	  aspect_(16.0f / 9.0f),
	  near_(0.1f),
	  far_(1000.0f)
{
}

void Camera::setPerspective(float fovYRadians, float aspect, float zNear, float zFar)
{
	fovY_ = fovYRadians;
	aspect_ = aspect;
	near_ = zNear;
	far_ = zFar;
}

void Camera::lookAt(const Point3 &eye, const Point3 &target, const Vector3 &up)
{
	// lookAt yields the view matrix; its rotation part transposed is the camera's orientation.
	const Matrix4 v = Matrix4::lookAt(eye, target, up);
	position_ = eye;
	orientation_ = normalize(Quat(transpose(v.getUpper3x3())));
}

Matrix4 Camera::view() const
{
	return Matrix4(orthoInverse(Transform3(orientation_, Vector3(position_))));
}

Matrix4 Camera::projection() const
{
	return Matrix4::perspective(fovY_, aspect_, near_, far_);
}

} // namespace nucleus
