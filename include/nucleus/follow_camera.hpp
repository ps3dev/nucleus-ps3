/*! \file nucleus/follow_camera.hpp
\brief A camera that follows a character and stays in front of walls.
*/

#ifndef NUCLEUS_FOLLOW_CAMERA_HPP
#define NUCLEUS_FOLLOW_CAMERA_HPP

#include <ppu-types.h>

#include <nucleus/input.hpp>
#include <nucleus/math.hpp>

namespace nucleus {

class Camera;
class PhysicsWorld;

/*! \brief Follows something from behind and above, for third-person games.

The right stick turns the camera around a point above the target's feet. Where a body of the physics
world stands between that point and the camera, the camera comes closer at once, and goes back slowly
when the way is free again. Steps and landings are smoothed.

\code
FollowCamera follow;
follow.settings().ignoredGroups = kPlayer;          // the player's own body is not in the way
follow.reset(0.0f);                                 // looking along -z
...                                                 // each frame:
const Vector3 way = follow.onGround(input.leftStick());   // "up" on the stick: away from the camera
man.move(way * 4.5f, input.pressed(BtnCross), dt);
...                                                 // after the bodies' nodes are placed:
follow.update(input, &world, feet, dt, camera);
\endcode

It takes two PhysicsWorld::ballCast calls each time.
*/
class FollowCamera {
public:
	/*! \brief Sizes, speeds and options. */
	struct Settings {
		f32 distance = 4.0f;		/*!< \brief Metres from the camera to the point it turns around. */
		/*! \brief That point's height over the target's feet, in metres. It should lie within the target's
		body, so that it is never in a wall.
		*/
		f32 height = 1.5f;
		f32 radius = 0.2f;			/*!< \brief How far the camera stays from walls; more than Camera::zNear. */
		f32 lowest = degToRad(-35.0f);	/*!< \brief The camera's angle over the ground at least: below 0 it looks up. */
		f32 highest = degToRad(70.0f);	/*!< \brief And at most; less than a right angle. */
		f32 turnSpeed = degToRad(150.0f);	/*!< \brief At the stick's full deflection, in radians per second. */
		/*! \brief Seconds to cover about 63% of a sideways movement of the target; 0: at once. */
		f32 follow = 0.06f;
		f32 climb = 0.15f;			/*!< \brief The same for up and down, so that stairs do not shake the picture. */
		f32 back = 0.35f;			/*!< \brief The same for going back when a wall is out of the way. */
		bool invertY = false;		/*!< \brief Stick up looks down. */
		u8 ignoredGroups = 0;		/*!< \brief Bodies the camera goes through (PhysicsBody::groups). */
		u32 pad = 0;				/*!< \brief Which controller to read. */
	};

	/*! \brief Returns the settings, to be changed at any time. */
	Settings &settings() { return settings_; }
	/*! \brief Returns the settings. */
	const Settings &settings() const { return settings_; }

	/*! \brief Looks in a direction, at full distance; the next update() starts at its target, without
	a movement there.

	\param yaw The direction in radians: 0 along -z, a quarter turn along -x.
	\param pitch The camera's angle over the ground in radians.
	*/
	void reset(f32 yaw, f32 pitch = degToRad(15.0f));

	/*! \brief Turns the camera around the target.

	\param yaw Radians, positive to the left.
	\param pitch Radians, positive: the camera rises. Kept within the settings' limits.
	*/
	void turn(f32 yaw, f32 pitch);

	/*! \brief Reads the right stick, then does what the other update() does.

	\param input The controllers, updated for this frame.
	\param world The bodies that may be in the way; nullptr: none.
	\param feet The target's feet, where they are drawn.
	\param dt Seconds since the last update.
	\param camera The camera to place.
	*/
	void update(const Input &input, const PhysicsWorld *world, const Point3 &feet, f32 dt, Camera &camera);

	/*! \brief Places the camera for the target; call it once per frame.

	\param world The bodies that may be in the way; nullptr: none.
	\param feet The target's feet, where they are drawn.
	\param dt Seconds since the last update.
	\param camera The camera to place.
	*/
	void update(const PhysicsWorld *world, const Point3 &feet, f32 dt, Camera &camera);

	/*! \brief Turns a stick's deflection into a direction on the ground, as the camera sees it.

	\param stick The deflection: y away from the camera, x to its right.
	\return The direction, with y 0; its length is the deflection's, 1 at most.
	*/
	Vector3 onGround(const Stick &stick) const;

	/*! \brief Returns the direction the camera looks in, as reset() takes it. */
	f32 yaw() const { return yaw_; }

	/*! \brief Returns the camera's angle over the ground, in radians. */
	f32 pitch() const { return pitch_; }

	/*! \brief Returns how far the camera is from the point it turns around, in metres.

	A game may hide its character when a wall pushes the camera this close to it.
	*/
	f32 distance() const { return distance_; }

private:
	Settings settings_;
	f32 yaw_ = 0.0f;
	f32 pitch_ = degToRad(15.0f);
	f32 distance_ = 0.0f;
	Point3 centre_ = Point3(0.0f);
	bool placed_ = false;	// centre_ and distance_ hold
};

} // namespace nucleus

#endif
