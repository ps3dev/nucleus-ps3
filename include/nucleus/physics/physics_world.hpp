/*! \file nucleus/physics/physics_world.hpp
\brief Rigid body physics.
*/

#ifndef NUCLEUS_PHYSICS_PHYSICS_WORLD_HPP
#define NUCLEUS_PHYSICS_PHYSICS_WORLD_HPP

#include <nucleus/math.hpp>
#include <nucleus/result.hpp>
#include <nucleus/spu_jobs.hpp>

#include <ppu-types.h>

struct PhysBody;
struct PhysChange;
struct PhysFrame;
struct PhysHit;
struct PhysPose;
struct PhysSpheres4;
struct PhysStep;
struct PhysWork;

namespace nucleus {

class HeightField;
class SceneNode;

/*! \brief A body in a PhysicsWorld.

It stays invalid once the body is removed, also when its place is used again.
*/
using BodyId = u32;
constexpr BodyId kNoBody = 0;	/*!< \brief No body. */

/*! \brief A body's shape. */
enum class PhysicsShape : u8 {
	Sphere,		/*!< \brief A ball. */
	Box,		/*!< \brief A box. */
	Plane,		/*!< \brief A plane without end, solid on one side; fixed. */
	Capsule,	/*!< \brief A cylinder with round ends, along its y axis. */
	Ground		/*!< \brief A landscape (HeightField), solid from its surface down; fixed. */
};

/*! \brief What a body starts as (PhysicsWorld::add). */
struct PhysicsBody {
	PhysicsShape shape = PhysicsShape::Box;	/*!< \brief The body's shape. */

	/*! \brief The shape's size.

	Box: half extents. Sphere: x is the radius. Plane: its normal. Capsule: x is the radius, y half
	its length without the round ends. Ground: not used.
	*/
	Vector3 size = Vector3(0.5f);
	const HeightField *heights = nullptr;	/*!< \brief Ground: the landscape; not owned. */

	/*! \brief Kilograms; 0: fixed. It moves by its own velocity only, and nothing stops it. */
	f32 mass = 1.0f;
	Point3 position = Point3(0.0f);	/*!< \brief The centre; Plane: a point on it. */
	Quat rotation = Quat::identity();	/*!< \brief The body's orientation. */
	Vector3 velocity = Vector3(0.0f);	/*!< \brief Metres per second. */
	Vector3 angularVelocity = Vector3(0.0f);	/*!< \brief Radians per second about the world's axes. */
	f32 friction = 0.5f;	/*!< \brief Two bodies' friction is the root of the product of theirs. */
	/*! \brief Slows a ball or capsule that rolls or spins on something; of two bodies the larger counts.
	0: it rolls on and on. A ball loses about 7 m/s times this a second, and stays on slopes whose
	tangent is less: 0.02 on a hard floor, 0.1 on grass. Boxes have none.
	*/
	f32 rollingFriction = 0.0f;
	f32 restitution = 0.0f;	/*!< \brief 0: does not bounce, 1: fully; of two bodies the larger counts. */
	f32 linearDamping = 0.0f;	/*!< \brief Fraction of the velocity lost per second (for small values). */
	/*! \brief Fraction of the angular velocity lost per second (for small values). */
	f32 angularDamping = 0.05f;
	f32 gravityScale = 1.0f;	/*!< \brief Times the world's gravity. */
	bool upright = false;		/*!< \brief Nothing turns it but the game: for characters. */
	/*! \brief What it is: a bit for each of the game's 8 groups that it is in, 0: none.
	The game says what a bit stands for, such as 1 the player, 2 balls.
	*/
	u8 groups = 0;
	/*! \brief The groups that it passes through, their bits: a ball and who throws it, say.
	It is enough that one of two bodies ignores the other. They do not touch, wake or hit each other.
	*/
	u8 ignores = 0;
	/*! \brief Optional: a node without a parent that follows the body; not owned. */
	SceneNode *node = nullptr;
	void *user = nullptr;	/*!< \brief Anything of the game's (PhysicsWorld::user). */

	/*! \brief Describes a box.

	\param halfExtents Half its edge lengths.
	\param mass Kilograms; 0: fixed.
	\return The body, to be placed and added.
	*/
	static PhysicsBody box(const Vector3 &halfExtents, f32 mass);

	/*! \brief Describes a sphere.

	\param radius Its radius.
	\param mass Kilograms; 0: fixed.
	\return The body, to be placed and added.
	*/
	static PhysicsBody sphere(f32 radius, f32 mass);

	/*! \brief Describes a capsule: a cylinder with round ends, along its y axis, 2 * (halfHeight +
	radius) high.

	\param radius The radius of the cylinder and its ends.
	\param halfHeight Half the cylinder's height, without the ends.
	\param mass Kilograms; 0: fixed.
	\return The body, to be placed and added.
	*/
	static PhysicsBody capsule(f32 radius, f32 halfHeight, f32 mass);

	/*! \brief Describes a fixed plane without end, solid on the side the normal points away from.

	\param normal The side bodies stay on.
	\param point Any point on the plane.
	\return The body, to be added.
	*/
	static PhysicsBody plane(const Vector3 &normal, const Point3 &point);

	/*! \brief Describes a landscape, solid from its surface down however deep; beside it is nothing.

	A body touches it in one direction at a time: between two slopes that is up, the middle of
	theirs. Bodies much smaller than its squares or up to 15 squares wide touch it exactly; under
	wider ones only every second point counts, or every fourth. It stays where the HeightField is:
	PhysicsWorld::setTransform does nothing to it.
	\param heights The landscape, the same that Terrain draws. Must outlive the body; on the SPUs also
	the steps queued: after PhysicsWorld::remove call PhysicsWorld::finish before it is released.
	\return The body, to be added.
	*/
	static PhysicsBody ground(const HeightField &heights);
};

/*! \brief Two bodies that met in a step (they did not touch the step before): for sounds, damage. */
struct PhysicsHit {
	BodyId a;			/*!< \brief One of the bodies. */
	BodyId b;			/*!< \brief The other body. */
	Point3 position;	/*!< \brief Where they met, in the world. */
	Vector3 normal;		/*!< \brief From a to b. */
	f32 speed;			/*!< \brief How fast they met, in m/s. */
};

/*! \brief What a line hits first (PhysicsWorld::rayCast). */
struct PhysicsRayHit {
	BodyId body = kNoBody;			/*!< \brief The body hit. */
	Point3 position = Point3(0.0f);	/*!< \brief Where, in the world. */
	Vector3 normal = Vector3(0.0f);	/*!< \brief The surface's normal, towards the line's start. */
	f32 fraction = 1.0f;			/*!< \brief Of the way from the line's start to its end. */
};

/*! \brief What PhysicsWorld::init sets a world up with. */
struct PhysicsConfig {
	/*! \brief Bodies at most, up to PhysicsWorld::kMaxBodies, fixed ones and planes included. */
	u32 maxBodies = 640;
	u32 maxPairs = 4096;	/*!< \brief Pairs of bodies near each other at most: about 6 per body in a pile. */
	Vector3 gravity = Vector3(0.0f, -9.81f, 0.0f);	/*!< \brief Metres per second squared. */
	f32 hitSpeed = 0.5f;	/*!< \brief Slower meetings are not reported as hits, in m/s. */

	/*! \brief A body slower than this (m/s, and radians/s) for half a second sleeps; 0: none does.

	It stays where it is and costs little, until something near it moves or the game changes it.
	*/
	f32 sleepSpeed = 0.1f;

	/*! \brief Runs the steps on the SPUs; nullptr: the PPU does. Must outlive the world's use. */
	SpuJobs *jobs = nullptr;
	u32 group = 0;	/*!< \brief Of the jobs' queue, for this world alone. */
};

/*! \brief What a step did (PhysicsWorld::stats).

The times are measured in NUCLEUS_PROFILE builds; -1 otherwise.
*/
struct PhysicsStats {
	u32 bodies = 0;		/*!< \brief Bodies in the world. */
	u32 asleep = 0;		/*!< \brief Of them asleep. */
	u32 pairs = 0;		/*!< \brief Pairs of bodies near each other. */
	u32 contacts = 0;	/*!< \brief Pairs that touch. */
	/*! \brief Pairs left out for want of PhysicsConfig::maxPairs: these pass through each other. */
	u32 dropped = 0;
	/*! \brief On the SPUs: steps whose results are still to come. 1 after step(), 2 when late. */
	u32 behind = 0;
	f32 ppuMs = -1.0f;		/*!< \brief PhysicsWorld::step's time in ms, waiting for the SPUs included. */
	f32 waitMs = -1.0f;		/*!< \brief Waiting for the SPUs, in ms: two steps were unfinished. */
	f32 spuMs = -1.0f;		/*!< \brief The jobs' SPU time in ms, summed. */
	f32 pairsMs = -1.0f;	/*!< \brief Of it: finding the pairs. */
	f32 contactsMs = -1.0f;	/*!< \brief Of it: finding their contacts. */
	f32 solveMs = -1.0f;	/*!< \brief Of it: solving them, one job. */
};

/*! \brief Rigid bodies that fall, collide, stack and come to rest: spheres, capsules, boxes,
planes and landscapes.

\code
PhysicsWorld world;
world.init();
world.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));  // the floor
PhysicsBody crate = PhysicsBody::box(Vector3(0.5f), 10.0f);     // half extents, kg
crate.position = Point3(0, 5, 0);
crate.node = node;                                              // follows the body
const BodyId id = world.add(crate);
...                          // Application::onFixedUpdate(dt):
world.step(dt);
...                          // Application::onRender(alpha), before scene.render:
world.updateNodes(alpha);
\endcode

On the SPUs (PhysicsConfig::jobs) a step runs beside the frame: step() queues it, and the next
step() takes its result, so all is seen one step later. When it isn't finished by then (the SPUs
were busy), the next one is queued behind it and its result is taken a step later still; only with
two unfinished steps does step() wait. Give it a queue of its own, since on the Scene's its jobs
would wait for the lights':

\code
SpuJobs jobs, physicsJobs;
jobs.init();
physicsJobs.init(jobs, SpuJobsConfig());
PhysicsConfig config;
config.jobs = &physicsJobs;
world.init(config);
\endcode

Units: metres, kilograms, seconds. Bodies of 0.1 to 10 m work best, at up to about 100 m/s.

Changes (add(), remove(), setVelocity(), applyImpulse(), ...) take effect at the next step(), in the
order they were made; what position(), velocity() and the like return is the last step's result
until then. An added or moved body's place is known at once.
*/
class PhysicsWorld {
public:
	static constexpr u32 kMaxBodies = 1024;	/*!< \brief The largest PhysicsConfig::maxBodies. */
	static constexpr u32 kMaxHits = 128;	/*!< \brief Hits reported of a step at most. */

	/*! \brief Creates an empty object. */
	PhysicsWorld() = default;
	/*! \brief Waits for the steps queued and frees the memory, as release(). */
	~PhysicsWorld() { release(); }
	PhysicsWorld(const PhysicsWorld &) = delete;			/*!< \brief Not copyable. */
	PhysicsWorld &operator=(const PhysicsWorld &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates an empty world.

	\param config Sizes, gravity and where it runs.
	\return Result::Ok, ErrAlreadyInitialized, ErrInvalidArgument, ErrOutOfMemory, or an error of
	the jobs' setup.
	*/
	Result init(const PhysicsConfig &config = PhysicsConfig());

	/*! \brief Waits for the steps queued and frees the memory. */
	void release();
	/*! \brief Returns whether init() succeeded. */
	bool valid() const { return memory_ != nullptr; }

	/*! \brief Adds a body.

	\param body Its shape, place and properties, copied.
	\return The body; kNoBody when the world is full or the body makes no sense (a size of 0, a
	moving plane, a landscape without heights).
	*/
	BodyId add(const PhysicsBody &body);

	/*! \brief Removes a body.

	\param id The body.
	*/
	void remove(BodyId id);

	/*! \brief Whether a body is in the world.

	\param id The body.
	\return False for kNoBody and removed bodies.
	*/
	bool contains(BodyId id) const { return find(id) >= 0; }

	/*! \brief Puts a body somewhere else; its velocity stays.

	\param id The body.
	\param position Its new centre.
	\param rotation Its new orientation.
	*/
	void setTransform(BodyId id, const Point3 &position, const Quat &rotation);

	/*! \brief Sets a body's velocity.

	\param id The body.
	\param velocity Metres per second.
	*/
	void setVelocity(BodyId id, const Vector3 &velocity);

	/*! \brief Sets a body's angular velocity.

	\param id The body.
	\param velocity Radians per second about the world's axes.
	*/
	void setAngularVelocity(BodyId id, const Vector3 &velocity);

	/*! \brief Pushes a body at its centre.

	\param id The body.
	\param impulse The push, in kg m/s.
	*/
	void applyImpulse(BodyId id, const Vector3 &impulse);

	/*! \brief Pushes a body at a point, which also turns it.

	\param id The body.
	\param impulse The push, in kg m/s.
	\param point Where, in the world.
	*/
	void applyImpulse(BodyId id, const Vector3 &impulse, const Point3 &point);

	/*! \brief Changes what a body is and what it passes through.

	What rested on it wakes. Bodies that lie in each other when they no longer pass through each other
	are pushed apart.

	\param id The body.
	\param groups Its groups (PhysicsBody::groups).
	\param ignores The groups it passes through (PhysicsBody::ignores).
	*/
	void setGroups(BodyId id, u8 groups, u8 ignores);

	/*! \brief Changes the gravity.

	\param gravity Metres per second squared.
	*/
	void setGravity(const Vector3 &gravity);
	/*! \brief Returns the gravity, in m/s2. */
	Vector3 gravity() const { return gravity_; }

	/*! \brief A body's centre after the last step.

	\param id The body.
	\return The centre; 0 for no body.
	*/
	Point3 position(BodyId id) const;

	/*! \brief A body's orientation after the last step.

	\param id The body.
	\return The orientation; no rotation for no body.
	*/
	Quat rotation(BodyId id) const;

	/*! \brief A body's velocity after the last step.

	\param id The body.
	\return Metres per second; 0 for no body.
	*/
	Vector3 velocity(BodyId id) const;

	/*! \brief A body's angular velocity after the last step.

	\param id The body.
	\return Radians per second about the world's axes; 0 for no body.
	*/
	Vector3 angularVelocity(BodyId id) const;

	/*! \brief A body's mass.

	\param id The body.
	\return Kilograms; 0 for fixed ones and no body.
	*/
	f32 mass(BodyId id) const;

	/*! \brief Whether a body slept in the last step (PhysicsConfig::sleepSpeed).

	\param id The body.
	\return True when it did.
	*/
	bool asleep(BodyId id) const;

	/*! \brief The node that follows a body.

	\param id The body.
	\return PhysicsBody::node; nullptr for no body.
	*/
	SceneNode *node(BodyId id) const;

	/*! \brief The game's pointer of a body.

	\param id The body.
	\return PhysicsBody::user; nullptr for no body.
	*/
	void *user(BodyId id) const;

	/*! \brief Finds the first body on the straight way between two points: for shots, picking, the
	ground under something.

	It is answered at once, by the PPU, for where position() says the bodies are. A body that the
	line starts in is not hit. It wakes none.

	\param from The line's start.
	\param to The line's end.
	\param hit Receives what was hit.
	\param ignore A body that is not hit either (the one asking, say).
	\param ignoredGroups Groups whose bodies are not hit either, their bits (PhysicsBody::groups).
	\return False when nothing is in the way.
	*/
	bool rayCast(const Point3 &from, const Point3 &to, PhysicsRayHit &hit, BodyId ignore = kNoBody,
				 u8 ignoredGroups = 0) const;

	/*! \brief Finds the first body a ball touches on the straight way between two points: for
	cameras, thick shots, whether something fits through.

	As rayCast(); a body that the ball touches at the start is not hit. A Ground body stops the ball's
	lowest point, so on a slope the ball sinks in a little.

	\param from The ball's centre at the start.
	\param to Its centre at the end.
	\param radius Its radius; 0: as rayCast().
	\param hit Receives what was hit: position is where the ball touches it, fraction how far the
	centre came.
	\param ignore A body that is not hit either.
	\param ignoredGroups Groups whose bodies are not hit either, their bits (PhysicsBody::groups).
	\return False when nothing is in the way.
	*/
	bool ballCast(const Point3 &from, const Point3 &to, f32 radius, PhysicsRayHit &hit, BodyId ignore = kNoBody,
				  u8 ignoredGroups = 0) const;

	/*! \brief Moves everything by a step.

	\param dt Seconds: the same each time (Application's fixed step).
	*/
	void step(f32 dt);

	/*! \brief On the SPUs: waits for the steps queued and takes their results now. */
	void finish();

	/*! \brief Places the bodies' nodes between where they were before the last step() and where
	they are.

	\param alpha 0 to 1 (what Application::onRender gets).
	*/
	void updateNodes(f32 alpha);

	/*! \brief Returns the hits of the steps whose results came since step() was called last (mostly
	one), in no order.
	*/
	const PhysicsHit *hits() const { return hits_; }

	/*! \brief Returns the number of hits(). */
	u32 hitCount() const { return hitCount_; }
	/*! \brief Returns what the last step did. */
	const PhysicsStats &stats() const { return stats_; }

private:
	template <bool kBall>
	bool cast(const Point3 &from, const Point3 &to, f32 radius, PhysicsRayHit &hit, BodyId ignore, u8 ignoredGroups) const;

	struct Pose {
		f32 position[3];
		f32 rotation[4];
	};
	// The PPU's side of a body.
	struct Slot {
		Pose last, now;		// before and after step()
		f32 velocity[3];
		f32 angular[3];
		SceneNode *node;
		void *user;
		u16 generation;		// of its BodyId
		bool used;
		bool still;			// a plane or a landscape: has no place of its own
		bool asleep;
		u32 placedStep;		// the step that knows its place: earlier ones' results do not replace it
		u32 addedStep;		// ... that knows the body
	};
	// What a step on the SPUs has for itself: two may be queued.
	struct Queued {
		::PhysFrame *frame;			// the jobs' input, and what they count
		::PhysHit *hits;			// [kMaxHits]
		::PhysPose *poses;			// [maxBodies_]
		::PhysChange *changes;		// [maxChanges_]
		::PhysBody *added;			// [maxBodies_]
		SpuJob *jobs;				// [kStepJobs]
	};

	static constexpr u32 kJobs = 8;	// of a phase at most (PHYS_JOBS_MAX)
	static constexpr u32 kStepJobs = 2 * kJobs + 3;
	static constexpr u32 kHitsRoom = 3 * kMaxHits;	// step() takes two steps at most, finish() one more

	s32 find(BodyId id) const;
	BodyId idOf(u32 index) const { return static_cast<u32>(slots_[index].generation) << 16 | (index + 1); }
	::PhysChange *change(BodyId id, u32 what);
	void placeSphere(u32 index);
	void makeChanges();
	void describe(::PhysStep &s, f32 dt);
	bool queueStep(f32 dt);
	bool takeStep(bool wait);
	void publish(u32 step, const void *poses, u32 stride, u32 count, const ::PhysHit *hits, u32 hitCount);

	void *memory_ = nullptr;		// everything below
	::PhysBody *bodies_ = nullptr;	// [maxBodies_]: with jobs, theirs
	::PhysBody *added_ = nullptr;	// [maxBodies_]: as they were added; their shapes are read here later too
	::PhysSpheres4 *spheres_ = nullptr;	// [(maxBodies_ + 3) / 4]: around where they are now
	::PhysWork *work_ = nullptr;
	Queued queued_[2] = {};			// step n: n % 2; without jobs only hits of the first
	Slot *slots_ = nullptr;			// [maxBodies_]
	::PhysChange *changes_ = nullptr;	// [maxChanges_]: since the last step
	PhysicsHit *hits_ = nullptr;	// [kHitsRoom]
	u32 maxBodies_ = 0;
	u32 maxChanges_ = 0;
	u32 changeCount_ = 0;
	u32 hitCount_ = 0;
	u32 end_ = 0;					// slots in use lie below
	f32 hitSpeed_ = 0.5f;
	f32 sleepSpeed_ = 0.1f;
	bool wake_ = false;				// all: gravity changed since the last step
	bool touched_ = false;			// bodies were removed or placed since
	SpuJobs *jobs_ = nullptr;
	SpuProgram programs_[5];
	SpuFence fences_[2];
	u32 group_ = 0;
	u32 step_ = 0;					// the last one
	u32 running_ = 0;				// steps queued, up to step_, whose results were not taken
	bool stuck_ = false;			// it did not finish: the world stands still
	Vector3 gravity_ = Vector3(0.0f, -9.81f, 0.0f);
	PhysicsStats stats_;
};

} // namespace nucleus

#endif
