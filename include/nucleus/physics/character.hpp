/*! \file nucleus/physics/character.hpp
\brief A character that walks, climbs steps and jumps in a PhysicsWorld.
*/

#ifndef NUCLEUS_PHYSICS_CHARACTER_HPP
#define NUCLEUS_PHYSICS_CHARACTER_HPP

#include <nucleus/physics/physics_world.hpp>

namespace nucleus {

/*! \brief What PhysicsCharacter::init makes a character from. */
struct CharacterConfig {
	f32 height = 1.8f;		/*!< \brief Metres, from the feet to the top of the head. */
	f32 radius = 0.35f;		/*!< \brief Of the upright capsule that is the body. */
	/*! \brief Steps up to this high are walked up and down, in metres.

	The capsule ends this far above the feet: lower things do not stop the character, and touch it
	only as the ground it stands on.
	*/
	f32 stepHeight = 0.35f;
	f32 steepest = 0.8f;	/*!< \brief Slopes up to this are walked on, in radians; it slides down others. */
	f32 mass = 80.0f;		/*!< \brief Kilograms: how hard it pushes things, and weighs on them. */
	f32 jumpSpeed = 4.8f;	/*!< \brief Metres per second: it jumps this squared / 19.6 high. */
	f32 acceleration = 60.0f;	/*!< \brief On the ground, in m/s2: how fast it starts, stops and turns. */
	f32 airAcceleration = 8.0f;	/*!< \brief In the air, in m/s2; 0: it cannot be steered there. */
	/*! \brief For so many seconds after it walked off an edge it can still jump. */
	f32 lateJump = 0.1f;
	u8 groups = 0;			/*!< \brief PhysicsBody::groups. */
	u8 ignores = 0;			/*!< \brief PhysicsBody::ignores; it does not stand on these either. */
	/*! \brief Follows the body; its origin is PhysicsCharacter::centreHeight above the feet. */
	SceneNode *node = nullptr;
	void *user = nullptr;	/*!< \brief PhysicsBody::user. */
};

/*! \brief A character: walks on floors, slopes and landscapes, up and down steps, on what moves,
and jumps.

\code
PhysicsCharacter man;
man.init(world, CharacterConfig(), Point3(0, 0, 0));  // where the feet are
...                                    // Application::onFixedUpdate(dt), before world.step(dt):
man.move(Vector3(x, 0, z) * 5.0f, jumpPressed, dt);   // m/s, along the ground
world.step(dt);
...
camera.setPosition(man.feet() + Vector3(0, 1.65f, 0));
\endcode

It is an upright capsule that floats a step's height above the ground, which a ray looks for. That
costs the PPU a PhysicsWorld::rayCast a step, near an edge up to five, and up to nine more while it
walks against something. Up is y, and gravity points down.

It pushes whatever stands in its way, however heavy: PhysicsBody::mass 0 stops it, and so does
anything that rests against such a body. Landing makes no PhysicsHit, since the capsule does not
touch the ground: see landed().
*/
class PhysicsCharacter {
public:
	/*! \brief Creates an empty object. */
	PhysicsCharacter() = default;
	PhysicsCharacter(const PhysicsCharacter &) = delete;			/*!< \brief Not copyable. */
	PhysicsCharacter &operator=(const PhysicsCharacter &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Adds the character to a world.

	\param world Where it lives; must outlive the character's use.
	\param config Its size and how it moves.
	\param feet Where it stands.
	\return Result::Ok, ErrAlreadyInitialized, ErrInvalidArgument (the height is not more than
	stepHeight + 2 * radius), or ErrOutOfMemory: the world is full.
	*/
	Result init(PhysicsWorld &world, const CharacterConfig &config, const Point3 &feet);

	/*! \brief Removes it from its world. Not needed when the world is released first. */
	void release();

	/*! \brief Says how it moves in the next step: call it before each PhysicsWorld::step.

	\param velocity Where it wants to go, in m/s; only x and z count. On a slope it goes as fast
	across the map as on a floor.
	\param jump Whether it jumps, if it stands on something. Held down, it jumps again on landing.
	\param dt The step's seconds.
	*/
	void move(const Vector3 &velocity, bool jump, f32 dt);

	/*! \brief Puts it somewhere else, at rest.

	\param feet Where it stands then.
	*/
	void place(const Point3 &feet);

	/*! \brief Pushes it off the ground, for launch pads and explosions.

	\param velocity What is added to its velocity, in m/s.
	*/
	void launch(const Vector3 &velocity);

	/*! \brief Returns where its feet are, after the last step. */
	Point3 feet() const;
	/*! \brief Returns how far above the feet the body's centre and its node are. */
	f32 centreHeight() const { return 0.5f * (config_.height + config_.stepHeight); }
	/*! \brief Returns its velocity after the last step, in m/s. */
	Vector3 velocity() const { return world_ ? world_->velocity(body_) : Vector3(0.0f); }
	/*! \brief Whether it stood on something in the last move(). */
	bool onGround() const { return onGround_; }
	/*! \brief What it stands on; kNoBody in the air. */
	BodyId ground() const { return onGround_ ? ground_ : kNoBody; }
	/*! \brief The normal of what it stands on; up in the air. */
	Vector3 groundNormal() const { return onGround_ ? normal_ : Vector3(0.0f, 1.0f, 0.0f); }
	/*! \brief How fast it fell on the ground in the last move(), in m/s; 0 unless it landed then. */
	f32 landed() const { return landed_; }
	/*! \brief Its body in the world. */
	BodyId body() const { return body_; }

private:
	bool findGround(const Point3 &feet, f32 down, PhysicsRayHit &hit) const;
	void stopAtLedges(const Point3 &feet, f32 dt);

	PhysicsWorld *world_ = nullptr;
	CharacterConfig config_;
	BodyId body_ = kNoBody;
	BodyId ground_ = kNoBody;
	Vector3 normal_ = Vector3(0.0f, 1.0f, 0.0f);
	Vector3 walk_ = Vector3(0.0f);	// along the ground, against what it stands on
	Vector3 given_[2] = {Vector3(0.0f), Vector3(0.0f)};	// the velocities of the last steps, the latest first
	f32 flying_ = 0.0f;				// seconds since it left the ground
	f32 rising_ = 0.0f;				// seconds for which it does not look for the ground
	f32 landed_ = 0.0f;
	f32 feeling_ = 0.0f;			// seconds for which it looks for ledges: something touched it
	f32 groundY_ = 0.0f;			// how high the ground was that it stood on
	bool onGround_ = false;
	bool jumped_ = false;			// that is why it is in the air
};

} // namespace nucleus

#endif
