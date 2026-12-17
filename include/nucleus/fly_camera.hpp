#ifndef NUCLEUS_FLY_CAMERA_HPP
#define NUCLEUS_FLY_CAMERA_HPP

#include <ppu-types.h>

#include <nucleus/math.hpp>

namespace nucleus {

class Camera;
class Input;

// Free-flight (six degrees of freedom) gamepad control of a Camera. Every turn is a quaternion
// increment about the camera's own axes, so there is no gimbal lock and no "up" is forced:
// roll it upside down and the controls stay relative to the view.
//
// Default mapping (pad 0):
//   left stick      move forward / back, strafe left / right
//   right stick     yaw (x), pitch (y)
//   L1 / R1         roll left / right
//   L2 / R2         move down / up
//   L3 (hold)       boost
//   R3              back to the home pose (setHome)
class FlyCameraController {
public:
	struct Settings {
		f32 moveSpeed = 8.0f;					// units per second at full deflection
		f32 boostFactor = 4.0f;					// speed multiplier while L3 is held
		f32 turnSpeed = degToRad(90.0f);		// yaw / pitch, radians per second
		f32 rollSpeed = degToRad(90.0f);		// radians per second
		// Seconds for the velocity to cover ~63% of a change (exponential ease);
		// 0 follows the sticks immediately.
		f32 smoothing = 0.08f;
		bool invertY = false;					// stick up pitches down
		u32 pad = 0;
	};

	FlyCameraController() = default;
	explicit FlyCameraController(const Settings &settings) : settings_(settings) {}

	Settings &settings() { return settings_; }
	const Settings &settings() const { return settings_; }

	// The pose R3 returns to (also used by reset()).
	void setHome(const Point3 &position, const Quat &orientation);
	// Puts camera at the home pose and stops all motion.
	void reset(Camera &camera);

	// Reads the pad and moves camera; call once per update step.
	void update(const Input &input, f32 dt, Camera &camera);

	// Current smoothed velocities, camera space: linear (units/s), angular (rad/s about x, y, z).
	const Vector3 &linearVelocity() const { return linear_; }
	const Vector3 &angularVelocity() const { return angular_; }

private:
	Settings settings_;
	Vector3 linear_ = Vector3(0.0f);
	Vector3 angular_ = Vector3(0.0f);
	Point3 homePosition_ = Point3(0.0f);
	Quat homeOrientation_ = Quat::identity();
};

} // namespace nucleus

#endif
