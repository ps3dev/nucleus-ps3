#include <nucleus/fly_camera.hpp>

#include <math.h>

#include <nucleus/camera.hpp>
#include <nucleus/input.hpp>

namespace nucleus {

void FlyCameraController::setHome(const Point3 &position, const Quat &orientation)
{
	homePosition_ = position;
	homeOrientation_ = normalize(orientation);
}

void FlyCameraController::reset(Camera &camera)
{
	camera.setPosition(homePosition_);
	camera.setOrientation(homeOrientation_);
	linear_ = Vector3(0.0f);
	angular_ = Vector3(0.0f);
}

void FlyCameraController::update(const Input &input, f32 dt, Camera &camera)
{
	const Settings &s = settings_;
	const u32 pad = s.pad;

	if (input.pressed(BtnR3, pad)) {
		reset(camera);
		return;
	}

	// Target velocities in camera space. Right-handed, looking down -Z:
	// +X rotation pitches up, +Y rotation yaws left, +Z rotation rolls left.
	const Stick move = input.leftStick(pad);
	const Stick look = input.rightStick(pad);
	const f32 speed = s.moveSpeed * (input.held(BtnL3, pad) ? s.boostFactor : 1.0f);
	f32 rise = 0.0f;
	if (input.held(BtnR2, pad)) rise += 1.0f;
	if (input.held(BtnL2, pad)) rise -= 1.0f;
	f32 rollInput = 0.0f;
	if (input.held(BtnL1, pad)) rollInput += 1.0f;
	if (input.held(BtnR1, pad)) rollInput -= 1.0f;

	const Vector3 targetLinear = Vector3(move.x, rise, -move.y) * speed;
	const Vector3 targetAngular((s.invertY ? -look.y : look.y) * s.turnSpeed,
								-look.x * s.turnSpeed,
								rollInput * s.rollSpeed);

	// Exponential ease towards the target, independent of the step length.
	const f32 blend = s.smoothing > 0.0f ? 1.0f - expf(-dt / s.smoothing) : 1.0f;
	linear_ = lerp(blend, linear_, targetLinear);
	angular_ = lerp(blend, angular_, targetAngular);

	// One rotation about the combined axis: the same result whatever the order of the inputs.
	const f32 angle = length(angular_) * dt;
	if (angle > 1e-6f)
		camera.rotateLocal(Quat::rotation(angle, normalize(angular_)));
	// Move along the axes after this step's turn, so motion follows the view.
	camera.moveLocal(linear_ * dt);
}

} // namespace nucleus
