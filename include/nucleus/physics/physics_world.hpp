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

class SceneNode;

// Rigid bodies that fall, collide, stack and come to rest: spheres, capsules, boxes and planes.
//
//   PhysicsWorld world;
//   world.init();
//   world.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));	// the floor
//   PhysicsBody crate = PhysicsBody::box(Vector3(0.5f), 10.0f);	// half extents, kg
//   crate.position = Point3(0, 5, 0);
//   crate.node = node;												// follows the body
//   const BodyId id = world.add(crate);
//   ... Application::onFixedUpdate(dt): world.step(dt);
//   ... Application::onRender(alpha):   world.updateNodes(alpha);	// before scene.render
//
// On the SPUs (PhysicsConfig::jobs) a step runs beside the frame: step() queues it, and the next
// step() takes its result, so all is seen one step later. When it isn't finished by then (the SPUs
// were busy), the next one is queued behind it and its result is taken a step later still; only
// with two unfinished steps does step() wait. Give it a queue of its own, since on the
// Scene's its jobs would wait for the lights':
//
//   SpuJobs jobs, physicsJobs;  jobs.init(); physicsJobs.init(jobs, SpuJobsConfig());
//   PhysicsConfig config;       config.jobs = &physicsJobs;
//   world.init(config);
//
// Units: metres, kilograms, seconds. Bodies of 0.1 to 10 m work best. One moving more than its
// own size in a step (1/60 s) can pass through another.
//
// Changes (add, remove, setVelocity, applyImpulse, ...) take effect at the next step(), in the
// order they were made; what position(), velocity() and the like return is the last step's
// result until then. An added or moved body's place is known at once.

// A body in a PhysicsWorld. Stays invalid once removed, also when its place is used again.
using BodyId = u32;
constexpr BodyId kNoBody = 0;

enum class PhysicsShape : u8 { Sphere, Box, Plane, Capsule };

// What a body starts as.
struct PhysicsBody {
	PhysicsShape shape = PhysicsShape::Box;
	Vector3 size = Vector3(0.5f);	// Box: half extents; Sphere: x is the radius; Plane: its normal;
									// Capsule: x is the radius, y half its length without the round ends
	f32 mass = 1.0f;				// 0: fixed. It moves by its own velocity only, and nothing stops it
	Point3 position = Point3(0.0f);	// the centre; Plane: a point on it
	Quat rotation = Quat::identity();
	Vector3 velocity = Vector3(0.0f);
	Vector3 angularVelocity = Vector3(0.0f);	// radians per second about the world's axes
	f32 friction = 0.5f;			// two bodies': the root of the product
	f32 restitution = 0.0f;			// 0: does not bounce, 1: fully; two bodies': the larger
	f32 linearDamping = 0.0f;		// fraction of the velocity lost per second (for small values)
	f32 angularDamping = 0.05f;
	f32 gravityScale = 1.0f;
	bool upright = false;			// nothing turns it but the game: for characters
	SceneNode *node = nullptr;		// follows the body: a node without a parent. Not owned
	void *user = nullptr;

	static PhysicsBody box(const Vector3 &halfExtents, f32 mass);
	static PhysicsBody sphere(f32 radius, f32 mass);
	// A cylinder with round ends, along its y axis: 2 * (halfHeight + radius) high.
	static PhysicsBody capsule(f32 radius, f32 halfHeight, f32 mass);
	// Solid on the side the normal points away from, without end. Fixed.
	static PhysicsBody plane(const Vector3 &normal, const Point3 &point);
};

// Two bodies that met in a step (they did not touch the step before): for sounds, damage.
struct PhysicsHit {
	BodyId a, b;
	Point3 position;
	Vector3 normal;		// from a to b
	f32 speed;			// how fast they met, m/s
};

// What a line hits first.
struct PhysicsRayHit {
	BodyId body = kNoBody;
	Point3 position = Point3(0.0f);
	Vector3 normal = Vector3(0.0f);	// the surface's, towards the line's start
	f32 fraction = 1.0f;			// of the way from its start to its end
};

struct PhysicsConfig {
	u32 maxBodies = 640;		// up to PhysicsWorld::kMaxBodies, fixed ones and planes included
	u32 maxPairs = 4096;		// pairs of bodies near each other: about 6 per body in a pile
	Vector3 gravity = Vector3(0.0f, -9.81f, 0.0f);
	f32 hitSpeed = 0.5f;		// slower meetings are not reported as hits
	// A body slower than this (m/s, and radians/s) for half a second sleeps: it stays where it is and
	// costs little, until something near it moves or the game changes it. 0: none does.
	f32 sleepSpeed = 0.1f;
	SpuJobs *jobs = nullptr;	// runs the steps; nullptr: the PPU does. Must outlive the world's use
	u32 group = 0;				// of the jobs' queue, for this world alone
};

struct PhysicsStats {
	u32 bodies = 0;
	u32 asleep = 0;
	u32 pairs = 0;			// near each other
	u32 contacts = 0;		// touching
	u32 dropped = 0;		// pairs left out for want of maxPairs: these pass through each other
	u32 behind = 0;			// on the SPUs: steps whose results are still to come. 1 after step(), 2 when late
	// NUCLEUS_DEBUG builds:
	f32 ppuMs = -1.0f;		// step()'s time, waiting for the SPUs included
	f32 waitMs = -1.0f;		// waiting for the SPUs: two steps were unfinished
	f32 spuMs = -1.0f;		// the jobs' SPU time, summed
	f32 pairsMs = -1.0f;	// of it: finding the pairs
	f32 contactsMs = -1.0f;	// ... their contacts
	f32 solveMs = -1.0f;	// ... solving them: one job
};

class PhysicsWorld {
public:
	static constexpr u32 kMaxBodies = 1024;
	static constexpr u32 kMaxHits = 128;	// of a step

	PhysicsWorld() = default;
	~PhysicsWorld() { release(); }
	PhysicsWorld(const PhysicsWorld &) = delete;
	PhysicsWorld &operator=(const PhysicsWorld &) = delete;

	Result init(const PhysicsConfig &config = PhysicsConfig());
	void release();
	bool valid() const { return memory_ != nullptr; }

	// kNoBody when the world is full or the body makes no sense (a size of 0, a moving plane).
	BodyId add(const PhysicsBody &body);
	void remove(BodyId id);
	bool contains(BodyId id) const { return find(id) >= 0; }

	// Puts the body somewhere else; its velocity stays.
	void setTransform(BodyId id, const Point3 &position, const Quat &rotation);
	void setVelocity(BodyId id, const Vector3 &velocity);
	void setAngularVelocity(BodyId id, const Vector3 &velocity);
	// A push, in kg m/s: at the centre, or at a point in the world, which also turns the body.
	void applyImpulse(BodyId id, const Vector3 &impulse);
	void applyImpulse(BodyId id, const Vector3 &impulse, const Point3 &point);
	void setGravity(const Vector3 &gravity);

	// The last step's; of no body: 0 and no rotation.
	Point3 position(BodyId id) const;
	Quat rotation(BodyId id) const;
	Vector3 velocity(BodyId id) const;
	Vector3 angularVelocity(BodyId id) const;
	bool asleep(BodyId id) const;
	SceneNode *node(BodyId id) const;
	void *user(BodyId id) const;

	// The first body on the straight way between two points, or false: for shots, picking, the ground
	// under something. It is answered at once, by the PPU, for where position() says the bodies are.
	// One that the line starts in is not hit, and neither is ignore (the one asking, say). Wakes none.
	bool rayCast(const Point3 &from, const Point3 &to, PhysicsRayHit &hit, BodyId ignore = kNoBody) const;

	// Moves everything by dt seconds: call it with the same dt each time (Application's fixed step).
	void step(f32 dt);
	// On the SPUs: waits for the steps queued and takes their results now.
	void finish();
	// Places the bodies' nodes between where they were before the last step() and where they are:
	// alpha 0 to 1 (what Application::onRender gets).
	void updateNodes(f32 alpha);

	// Of the steps whose results came since step() was called last (mostly one), in no order.
	const PhysicsHit *hits() const { return hits_; }
	u32 hitCount() const { return hitCount_; }
	const PhysicsStats &stats() const { return stats_; }

private:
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
		bool plane;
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
