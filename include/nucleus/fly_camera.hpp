/*! \file nucleus/fly_camera.hpp
\brief Free-flight gamepad control of a camera.
*/

#ifndef NUCLEUS_FLY_CAMERA_HPP
#define NUCLEUS_FLY_CAMERA_HPP

#include <ppu-types.h>

#include <nucleus/math.hpp>

namespace nucleus {

class Camera;
class Input;

/*! \brief Free-flight (six degrees of freedom) gamepad control of a Camera.

Every turn is a quaternion increment about the camera's own axes, so there is no gimbal lock and no
"up" is forced: roll it upside down and the controls stay relative to the view.

Mapping:

 - left stick: move forward and back, strafe left and right
 - right stick: yaw (x) and pitch (y)
 - L1 / R1: roll left / right
 - L2 / R2: move down / up
 - L3 (hold): boost
 - R3: back to the home pose (setHome())
*/
class FlyCameraController {
public:
	/*! \brief Speeds and options of the controls. */
	struct Settings {
		f32 moveSpeed = 8.0f;				/*!< \brief Units per second at full deflection. */
		f32 boostFactor = 4.0f;				/*!< \brief Speed multiplier while L3 is held. */
		f32 turnSpeed = degToRad(90.0f);	/*!< \brief Yaw and pitch, radians per second. */
		f32 rollSpeed = degToRad(90.0f);	/*!< \brief Roll, radians per second. */

		/*! \brief Seconds for the velocity to cover about 63% of a change (exponential ease); 0
		follows the sticks immediately.
		*/
		f32 smoothing = 0.08f;
		bool invertY = false;	/*!< \brief Stick up pitches down. */
		u32 pad = 0;			/*!< \brief Which controller to read, 0 to Input::kMaxPads - 1. */
	};

	/*! \brief A controller with the default settings. */
	FlyCameraController() = default;

	/*! \brief A controller with settings of its own.

	\param settings The settings, copied.
	*/
	explicit FlyCameraController(const Settings &settings) : settings_(settings) {}

	/*! \brief Returns the settings, to be changed at any time. */
	Settings &settings() { return settings_; }
	/*! \brief Returns the settings. */
	const Settings &settings() const { return settings_; }

	/*! \brief Sets the pose R3 and reset() return to.

	\param position The home position in the world.
	\param orientation The home orientation.
	*/
	void setHome(const Point3 &position, const Quat &orientation);

	/*! \brief Puts a camera at the home pose and stops all motion.

	\param camera The camera to place.
	*/
	void reset(Camera &camera);

	/*! \brief Reads the pad and moves the camera; call it once per update step.

	\param input The controllers, updated for this frame.
	\param dt The step's length in seconds.
	\param camera The camera to move.
	*/
	void update(const Input &input, f32 dt, Camera &camera);

	/*! \brief Returns the current smoothed velocity in the camera's space, in units per second. */
	const Vector3 &linearVelocity() const { return linear_; }

	/*! \brief Returns the current smoothed turn rate about the camera's x, y and z axes, in radians
	per second.
	*/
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
