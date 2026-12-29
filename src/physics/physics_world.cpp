#include <nucleus/physics/physics_world.hpp>

#include <malloc.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <new>

#include <nucleus/builtin_jobs.hpp>
#include <nucleus/clock.hpp>
#include <nucleus/profile.hpp>
#include <nucleus/height_field.hpp>
#include <nucleus/scene.hpp>

#include "physics_jobs.h"
#include "physics_rays.h"

namespace nucleus {
namespace {

void store(f32 *p, const Vector3 &v)
{
	p[0] = static_cast<f32>(v.getX());
	p[1] = static_cast<f32>(v.getY());
	p[2] = static_cast<f32>(v.getZ());
}

void store(f32 *p, const Quat &q)
{
	p[0] = static_cast<f32>(q.getX());
	p[1] = static_cast<f32>(q.getY());
	p[2] = static_cast<f32>(q.getZ());
	p[3] = static_cast<f32>(q.getW());
}

Vector3 vector(const f32 *p) { return Vector3(p[0], p[1], p[2]); }

u64 ea(const void *p) { return reinterpret_cast<uintptr_t>(p); }

// The frame, then what the jobs count: PhysCount[2][PHYS_JOBS_MAX], the sleep
// job's PhysCount, PhysResult.
constexpr u32 kFrameBytes = sizeof(PhysFrame) + (2 * PHYS_JOBS_MAX + 1) * sizeof(PhysCount) + sizeof(PhysResult);

PhysCount *counts(PhysFrame *f) { return reinterpret_cast<PhysCount *>(f + 1); }
PhysResult *result(PhysFrame *f) { return reinterpret_cast<PhysResult *>(counts(f) + 2 * PHYS_JOBS_MAX + 1); }

constexpr f32 kTicksPerMs = 79800.0f;	// the SPUs' decrementer

} // namespace

PhysicsBody PhysicsBody::box(const Vector3 &halfExtents, f32 mass)
{
	PhysicsBody b;
	b.size = halfExtents;
	b.mass = mass;
	return b;
}

PhysicsBody PhysicsBody::sphere(f32 radius, f32 mass)
{
	PhysicsBody b;
	b.shape = PhysicsShape::Sphere;
	b.size = Vector3(radius);
	b.mass = mass;
	return b;
}

PhysicsBody PhysicsBody::capsule(f32 radius, f32 halfHeight, f32 mass)
{
	PhysicsBody b;
	b.shape = PhysicsShape::Capsule;
	b.size = Vector3(radius, halfHeight, radius);
	b.mass = mass;
	return b;
}

PhysicsBody PhysicsBody::plane(const Vector3 &normal, const Point3 &point)
{
	PhysicsBody b;
	b.shape = PhysicsShape::Plane;
	b.size = normalize(normal);
	b.mass = 0.0f;
	b.position = point;
	return b;
}

PhysicsBody PhysicsBody::ground(const HeightField &heights)
{
	PhysicsBody b;
	b.shape = PhysicsShape::Ground;
	b.heights = &heights;
	b.mass = 0.0f;
	return b;
}

//---------------------------------------------------------------------------------------------

Result PhysicsWorld::init(const PhysicsConfig &config)
{
	if (memory_)
		return Result::ErrAlreadyInitialized;
	if (config.maxBodies == 0 || config.maxBodies > kMaxBodies || config.maxPairs == 0 || config.maxPairs > 65536)
		return Result::ErrInvalidArgument;

	static_assert(kMaxBodies == PHYS_BODIES_MAX && kMaxHits == PHYS_HITS_MAX && kJobs == PHYS_JOBS_MAX, "as the jobs have them");
	if (config.jobs && (!config.jobs->ready() || config.group > 15))
		return Result::ErrInvalidArgument;

	const u32 bodies = config.maxBodies, pairs = (config.maxPairs + 3) & ~3u, changes = bodies * 5;
	// Laid out one after the other, each on a cache line of its own.
	u32 bytes = 0;
	auto place = [&bytes](u32 count, u32 size) {
		const u32 at = bytes;
		bytes += (count * size + 127) & ~127u;
		return at;
	};
	const u32 atBodies = place(bodies, sizeof(PhysBody)), atAdded = place(bodies, sizeof(PhysBody));
	const u32 atWork = place(1, sizeof(PhysWork)), atBounds = place(PHYS_BOUNDS4(bodies), sizeof(PhysBounds4));
	const u32 atPairs = place(pairs * (config.jobs ? kJobs : 1), sizeof(PhysPair)), atManifolds = place(pairs, sizeof(PhysManifold));
	const u32 atOld = place(pairs, sizeof(PhysManifold)), atSolver = place(bodies, sizeof(PhysSolverBody));
	const u32 atConstraints = place(pairs, sizeof(PhysConstraint)), atSlots = place(bodies, sizeof(Slot));
	const u32 atChanges = place(changes, sizeof(PhysChange)), atHits = place(kHitsRoom, sizeof(PhysicsHit));
	const u32 atFound = place(kMaxHits, sizeof(PhysHit));
	const u32 atParents = place(bodies, sizeof(u16)), atStates = place(bodies, 1);
	const u32 atOpen = place(PHYS_WINDOW + 1, sizeof(PhysBatch)), atIn = place(bodies, sizeof(u16));
	const u32 atSpheres = place((bodies + 3) / 4, sizeof(PhysSpheres4));
	const u32 atQueued = bytes;		// with jobs: twice the same
	if (config.jobs)
		for (u32 i = 0; i < 2; ++i) {
			place(1, kFrameBytes);
			place(kMaxHits, sizeof(PhysHit));
			place(bodies, sizeof(PhysPose));
			place(changes, sizeof(PhysChange));
			place(bodies, sizeof(PhysBody));
			place(kStepJobs, sizeof(SpuJob));
		}

	memory_ = memalign(128, bytes);
	if (!memory_)
		return Result::ErrOutOfMemory;
	memset(memory_, 0, bytes);
	u8 *p = static_cast<u8 *>(memory_);
	bodies_ = reinterpret_cast<PhysBody *>(p + atBodies);
	added_ = reinterpret_cast<PhysBody *>(p + atAdded);
	spheres_ = reinterpret_cast<PhysSpheres4 *>(p + atSpheres);
	for (u32 i = 0; i < (bodies + 3) / 4; ++i)
		spheres_[i].rr = pf4(-1.0f);
	work_ = reinterpret_cast<PhysWork *>(p + atWork);
	work_->bounds = reinterpret_cast<PhysBounds4 *>(p + atBounds);
	work_->pairs = reinterpret_cast<PhysPair *>(p + atPairs);
	work_->manifolds = reinterpret_cast<PhysManifold *>(p + atManifolds);
	work_->old = reinterpret_cast<PhysManifold *>(p + atOld);
	work_->solver_bodies = reinterpret_cast<PhysSolverBody *>(p + atSolver);
	work_->constraints = reinterpret_cast<PhysConstraint *>(p + atConstraints);
	work_->open = reinterpret_cast<PhysBatch *>(p + atOpen);
	work_->in = reinterpret_cast<u16 *>(p + atIn);
	work_->groups.parent = reinterpret_cast<u16 *>(p + atParents);
	work_->groups.state = p + atStates;
	work_->max_pairs = pairs;
	slots_ = reinterpret_cast<Slot *>(p + atSlots);
	changes_ = reinterpret_cast<PhysChange *>(p + atChanges);
	hits_ = reinterpret_cast<PhysicsHit *>(p + atHits);
	for (u32 i = 0; i < kHitsRoom; ++i)
		new (&hits_[i]) PhysicsHit();
	queued_[0].hits = reinterpret_cast<PhysHit *>(p + atFound);
	if (config.jobs) {
		bytes = atQueued;
		for (Queued &q : queued_) {
			q.frame = reinterpret_cast<PhysFrame *>(p + place(1, kFrameBytes));
			q.hits = reinterpret_cast<PhysHit *>(p + place(kMaxHits, sizeof(PhysHit)));
			q.poses = reinterpret_cast<PhysPose *>(p + place(bodies, sizeof(PhysPose)));
			q.changes = reinterpret_cast<PhysChange *>(p + place(changes, sizeof(PhysChange)));
			q.added = reinterpret_cast<PhysBody *>(p + place(bodies, sizeof(PhysBody)));
			q.jobs = reinterpret_cast<SpuJob *>(p + place(kStepJobs, sizeof(SpuJob)));
			for (u32 i = 0; i < kStepJobs; ++i)
				new (&q.jobs[i]) SpuJob();
		}
	}
	maxBodies_ = bodies;
	maxChanges_ = changes;
	changeCount_ = hitCount_ = end_ = step_ = 0;
	hitSpeed_ = config.hitSpeed;
	sleepSpeed_ = config.sleepSpeed > 0.0f ? config.sleepSpeed : 0.0f;
	wake_ = touched_ = false;
	gravity_ = config.gravity;
	stats_ = PhysicsStats();
	jobs_ = config.jobs;
	group_ = config.group;
	if (jobs_) {
		static const BuiltinJobs::Id kIds[5] = {BuiltinJobs::Id::PhysicsChanges, BuiltinJobs::Id::PhysicsPairs,
												BuiltinJobs::Id::PhysicsSleep, BuiltinJobs::Id::PhysicsContacts, BuiltinJobs::Id::PhysicsSolve};
		Result r = fences_[0].init();
		if (ok(r))
			r = fences_[1].init();
		for (u32 i = 0; ok(r) && i < 5; ++i)
			r = BuiltinJobs::load(programs_[i], kIds[i]);
		if (!ok(r)) {
			release();
			return r;
		}
	}
	return Result::Ok;
}

void PhysicsWorld::release()
{
	bool lost = false;
	for (; running_; --running_)
		lost |= !ok(fences_[(step_ - running_ + 1) % 2].wait(1000000));
	if (lost)
		printf("nucleus: PhysicsWorld: its jobs did not finish: its memory stays allocated\n");
	else
		free(memory_);	// else the SPUs may still write to it
	stuck_ = false;
	for (SpuFence &fence : fences_)
		fence.release();
	for (SpuProgram &program : programs_)
		program.release();
	jobs_ = nullptr;
	queued_[0] = queued_[1] = Queued();
	memory_ = nullptr;
	bodies_ = added_ = nullptr;
	spheres_ = nullptr;
	work_ = nullptr;
	slots_ = nullptr;
	changes_ = nullptr;
	hits_ = nullptr;
	maxBodies_ = maxChanges_ = changeCount_ = step_ = hitCount_ = end_ = 0;
	stats_ = PhysicsStats();
}

//---------------------------------------------------------------------------------------------

s32 PhysicsWorld::find(BodyId id) const
{
	const u32 index = (id & 0xffff) - 1;
	return id != kNoBody && index < end_ && slots_[index].used && slots_[index].generation == id >> 16
			   ? static_cast<s32>(index) : -1;
}

// The next change, to the body; nullptr: no such body, or no room.
PhysChange *PhysicsWorld::change(BodyId id, u32 what)
{
	const s32 index = find(id);
	if (index < 0)
		return nullptr;
	// A place stays free for the removal of every body there is: remove() always works.
	if (what != PHYS_ADD && what != PHYS_REMOVE && changeCount_ + stats_.bodies >= maxChanges_) {
		printf("nucleus: PhysicsWorld: more than %u changes between two steps: the rest is lost\n",
			   maxChanges_ - stats_.bodies);
		return nullptr;
	}
	PhysChange *c = &changes_[changeCount_++];
	c->change = what;
	c->index = static_cast<u32>(index);
	return c;
}

BodyId PhysicsWorld::add(const PhysicsBody &body)
{
	if (!memory_)
		return kNoBody;
	const bool plane = body.shape == PhysicsShape::Plane, sphere = body.shape == PhysicsShape::Sphere;
	const bool capsule = body.shape == PhysicsShape::Capsule, box = body.shape == PhysicsShape::Box;
	const bool ground = body.shape == PhysicsShape::Ground;
	f32 size[3];
	store(size, body.size);
	if (ground && (!body.heights || !body.heights->valid()))
		return kNoBody;
	if (body.mass < 0.0f || ((plane || ground) && body.mass != 0.0f) ||
		(!plane && !ground && size[0] <= 0.0f) || (box && (size[1] <= 0.0f || size[2] <= 0.0f)) || (capsule && size[1] < 0.0f))
		return kNoBody;

	u32 index = 0;
	while (index < end_ && slots_[index].used)
		++index;
	if (index == maxBodies_ || changeCount_ + stats_.bodies + 2 > maxChanges_)	// its Add and Remove
		return kNoBody;
	Slot &s = slots_[index];
	s.used = true;
	s.still = plane || ground;
	s.asleep = false;
	s.placedStep = s.addedStep = step_ + 1;
	if (index == end_)
		++end_;

	PhysBody &b = added_[index];
	memset(&b, 0, sizeof(b));
	b.shape = ground ? PHYS_GROUND : plane ? PHYS_PLANE : sphere ? PHYS_SPHERE : capsule ? PHYS_CAPSULE : PHYS_BOX;
	b.flags = PHYS_BODY_ACTIVE | PHYS_BODY_FRESH | PHYS_BODY_FILTER(body.groups, body.ignores);
	memcpy(b.size, size, sizeof(size));
	store(b.rotation, normalize(body.rotation));
	store(b.velocity, body.velocity);
	store(b.angular, body.angularVelocity);
	b.friction = body.friction;
	b.restitution = body.restitution;
	b.linear_damping = body.linearDamping;
	b.angular_damping = body.angularDamping;
	b.gravity_scale = body.gravityScale;
	if (sphere || capsule)
		b.rolling = body.rollingFriction * size[0];
	store(b.position, Vector3(body.position));
	if (plane) {
		// It stays at the origin: its offset says where it is.
		b.size_w = size[0] * b.position[0] + size[1] * b.position[1] + size[2] * b.position[2];
		memset(b.position, 0, sizeof(b.position));
		memset(b.velocity, 0, sizeof(b.velocity));
		memset(b.angular, 0, sizeof(b.angular));
	} else if (ground) {
		const HeightField &h = *body.heights;
		store(b.position, Vector3(h.origin()));
		store(b.rotation, Quat::identity());
		memset(b.velocity, 0, sizeof(b.velocity));
		memset(b.angular, 0, sizeof(b.angular));
		b.size[0] = h.spacing();
		b.size[1] = b.position[1] + h.highest();
		b.points = h.pointsX() | h.pointsZ() << 16;
		b.heights = ea(h.heights());
	} else if (body.mass > 0.0f) {
		b.inv_mass = 1.0f / body.mass;
		if (body.upright) {
			// Its inertia is without end: 0, as it is.
		} else if (capsule) {
			phys_capsule_inertia(b.inv_inertia, size[0], size[1], body.mass);
		} else if (sphere) {
			b.inv_inertia[0] = b.inv_inertia[1] = b.inv_inertia[2] = 2.5f / (body.mass * size[0] * size[0]);
		} else {
			const f32 xx = size[0] * size[0], yy = size[1] * size[1], zz = size[2] * size[2];
			b.inv_inertia[0] = 3.0f / (body.mass * (yy + zz));
			b.inv_inertia[1] = 3.0f / (body.mass * (xx + zz));
			b.inv_inertia[2] = 3.0f / (body.mass * (xx + yy));
		}
	}
	if (ground)
		memcpy(s.now.position, b.position, sizeof(b.position));
	else
		store(s.now.position, Vector3(body.position));
	memcpy(s.now.rotation, b.rotation, sizeof(b.rotation));
	s.last = s.now;
	memcpy(s.velocity, b.velocity, sizeof(b.velocity));
	memcpy(s.angular, b.angular, sizeof(b.angular));
	spheres_[index / 4].rr[index % 4] = phys_ray_reach(&b);
	placeSphere(index);
	s.node = body.node;
	s.user = body.user;
	++stats_.bodies;

	const BodyId id = idOf(index);
	change(id, PHYS_ADD);
	return id;
}

void PhysicsWorld::remove(BodyId id)
{
	PhysChange *c = change(id, PHYS_REMOVE);
	if (!c)
		return;
	Slot &s = slots_[c->index];
	touched_ = true;
	s.used = false;
	spheres_[c->index / 4].rr[c->index % 4] = -1.0f;
	++s.generation;
	s.node = nullptr;
	s.user = nullptr;
	--stats_.bodies;
	while (end_ && !slots_[end_ - 1].used)
		--end_;
}

void PhysicsWorld::setTransform(BodyId id, const Point3 &position, const Quat &rotation)
{
	const s32 index = find(id);
	if (index < 0 || added_[index].shape == PHYS_GROUND)
		return;
	PhysChange *c = change(id, PHYS_PLACE);
	if (!c)
		return;
	Slot &s = slots_[c->index];
	store(c->v, Vector3(position));
	store(c->v + 4, normalize(rotation));
	memcpy(s.now.position, c->v, sizeof(s.now.position));
	memcpy(s.now.rotation, c->v + 4, sizeof(s.now.rotation));
	s.last = s.now;
	placeSphere(c->index);
	s.asleep = false;
	s.placedStep = step_ + 1;
	touched_ = true;
}

void PhysicsWorld::setGroups(BodyId id, u8 groups, u8 ignores)
{
	PhysChange *c = change(id, PHYS_FILTER);
	if (!c)
		return;
	c->filter = PHYS_BODY_FILTER(groups, ignores);
	PhysBody &b = added_[c->index];		// where rayCast() reads them
	b.flags = (b.flags & ((1u << PHYS_BODY_FILTER_SHIFT) - 1)) | c->filter;
	touched_ = true;
}

void PhysicsWorld::setVelocity(BodyId id, const Vector3 &velocity)
{
	if (PhysChange *c = change(id, PHYS_VELOCITY))
		store(c->v, velocity);
}

void PhysicsWorld::setAngularVelocity(BodyId id, const Vector3 &velocity)
{
	if (PhysChange *c = change(id, PHYS_ANGULAR))
		store(c->v, velocity);
}

void PhysicsWorld::applyImpulse(BodyId id, const Vector3 &impulse)
{
	if (PhysChange *c = change(id, PHYS_IMPULSE))
		store(c->v, impulse);
}

void PhysicsWorld::applyImpulse(BodyId id, const Vector3 &impulse, const Point3 &point)
{
	if (PhysChange *c = change(id, PHYS_IMPULSE_AT)) {
		store(c->v, impulse);
		store(c->v + 4, Vector3(point));
	}
}

void PhysicsWorld::setGravity(const Vector3 &gravity)
{
	f32 now[3], next[3];
	store(now, gravity_);
	store(next, gravity);
	wake_ |= memcmp(now, next, sizeof(now)) != 0;
	gravity_ = gravity;
}

Point3 PhysicsWorld::position(BodyId id) const
{
	const s32 i = find(id);
	return i < 0 ? Point3(0.0f) : Point3(vector(slots_[i].now.position));
}

Quat PhysicsWorld::rotation(BodyId id) const
{
	const s32 i = find(id);
	if (i < 0)
		return Quat::identity();
	const f32 *q = slots_[i].now.rotation;
	return Quat(q[0], q[1], q[2], q[3]);
}

Vector3 PhysicsWorld::velocity(BodyId id) const
{
	const s32 i = find(id);
	return i < 0 ? Vector3(0.0f) : vector(slots_[i].velocity);
}

Vector3 PhysicsWorld::angularVelocity(BodyId id) const
{
	const s32 i = find(id);
	return i < 0 ? Vector3(0.0f) : vector(slots_[i].angular);
}

bool PhysicsWorld::asleep(BodyId id) const
{
	const s32 i = find(id);
	return i >= 0 && slots_[i].asleep;
}

SceneNode *PhysicsWorld::node(BodyId id) const
{
	const s32 i = find(id);
	return i < 0 ? nullptr : slots_[i].node;
}

f32 PhysicsWorld::mass(BodyId id) const
{
	const s32 i = find(id);
	return i < 0 || added_[i].inv_mass <= 0.0f ? 0.0f : 1.0f / added_[i].inv_mass;
}

void *PhysicsWorld::user(BodyId id) const
{
	const s32 i = find(id);
	return i < 0 ? nullptr : slots_[i].user;
}

// The sphere around a body, to where it is now.
void PhysicsWorld::placeSphere(u32 index)
{
	PhysSpheres4 &s = spheres_[index / 4];
	const f32 *p = slots_[index].now.position;
	s.x[index % 4] = p[0];
	s.y[index % 4] = p[1];
	s.z[index % 4] = p[2];
}

bool PhysicsWorld::rayCast(const Point3 &from, const Point3 &to, PhysicsRayHit &hit, BodyId ignore, u8 ignoredGroups) const
{
	return cast<false>(from, to, 0.0f, hit, ignore, ignoredGroups);
}

bool PhysicsWorld::ballCast(const Point3 &from, const Point3 &to, f32 radius, PhysicsRayHit &hit, BodyId ignore, u8 ignoredGroups) const
{
	if (!(radius > 0.0f))
		return rayCast(from, to, hit, ignore, ignoredGroups);
	return cast<true>(from, to, radius, hit, ignore, ignoredGroups);
}

// A line, or a ball along it.
template <bool kBall>
bool PhysicsWorld::cast(const Point3 &from, const Point3 &to, f32 radius, PhysicsRayHit &hit, BodyId ignore, u8 ignoredGroups) const
{
	f32 a[3], b[3];
	store(a, Vector3(from));
	store(b, Vector3(to));
	PhysRay ray;
	if (!memory_ || !phys_ray(&ray, pv_load(a), pv_load(b)))
		return false;

	const s32 without = find(ignore);
	const u32 passes = PHYS_BODY_FILTER(ignoredGroups, 0);
	s32 found = -1;
	f32 most = 1.0f;
	PhysV3 normal = pv3(0.0f, 0.0f, 0.0f);
	for (u32 i = 0; i < end_; i += 4)
		for (u32 bits = kBall ? phys_ball_near(&spheres_[i / 4], &ray, radius, most) : phys_ray_near(&spheres_[i / 4], &ray, most); bits;) {
			const s32 lane = __builtin_clz(bits) - 28, k = static_cast<s32>(i) + lane;
			bits &= ~(8u >> lane);
			f32 t;
			PhysV3 n = normal;
			if (k != without && !(added_[k].flags & passes) &&
				(kBall ? phys_ball_body(&ray, radius, &added_[k], slots_[k].now.position, slots_[k].now.rotation, most, &t, &n)
					   : phys_ray_body(&ray, &added_[k], slots_[k].now.position, slots_[k].now.rotation, most, &t, &n))) {
				found = k;
				most = t;
				normal = n;
			}
		}
	if (found < 0)
		return false;
	PhysV3 at = pv_madd(ray.from, ray.along, most);
	if (kBall)	// from the ball's centre to where it touches
		at = added_[found].shape == PHYS_GROUND ? pv3(at.x, at.y - radius, at.z) : pv_madd(at, normal, -radius);
	hit.body = idOf(static_cast<u32>(found));
	hit.position = Point3(at.x, at.y, at.z);
	hit.normal = Vector3(normal.x, normal.y, normal.z);
	hit.fraction = most;
	return true;
}

//---------------------------------------------------------------------------------------------

// The changes made since the last step, in their order (without jobs).
void PhysicsWorld::makeChanges()
{
	for (u32 i = 0; i < changeCount_; ++i) {
		const PhysChange &c = changes_[i];
		if (c.change == PHYS_ADD)
			bodies_[c.index] = added_[c.index];
		else
			phys_change(&bodies_[c.index], &c);
	}
	changeCount_ = 0;
}

// Takes over the results of step: count PhysPose, stride bytes apart. The game may have changed
// things after it was queued.
void PhysicsWorld::publish(u32 step, const void *poses, u32 stride, u32 count, const PhysHit *hits, u32 hitCount)
{
	for (u32 i = 0; i < end_ && i < count; ++i) {
		Slot &s = slots_[i];
		if (!s.used || s.still || static_cast<s32>(s.placedStep - step) > 0)
			continue;
		const PhysPose &p = *reinterpret_cast<const PhysPose *>(static_cast<const u8 *>(poses) + i * stride);
		memcpy(s.now.position, p.position, sizeof(p.position));
		memcpy(s.now.rotation, p.rotation, sizeof(p.rotation));
		placeSphere(i);
		memcpy(s.velocity, p.velocity, sizeof(p.velocity));
		memcpy(s.angular, p.angular, sizeof(p.angular));
		s.asleep = (p.flags & PHYS_BODY_ASLEEP) != 0;
	}
	for (u32 i = 0; i < hitCount && hitCount_ < kHitsRoom; ++i) {
		const PhysHit &f = hits[i];
		const Slot &a = slots_[f.a], &b = slots_[f.b];
		if (!a.used || !b.used || static_cast<s32>(a.addedStep - step) > 0 || static_cast<s32>(b.addedStep - step) > 0)
			continue;	// removed since
		PhysicsHit &h = hits_[hitCount_++];
		h.a = idOf(f.a);
		h.b = idOf(f.b);
		h.position = Point3(vector(f.position));
		h.normal = vector(f.normal);
		h.speed = f.speed;
	}
	stats_.pairs = work_->pair_count;
	stats_.contacts = work_->manifold_count;
	stats_.dropped = work_->dropped;
}

// The step after the changes made until now.
void PhysicsWorld::describe(PhysStep &s, f32 dt)
{
	store(s.gravity, gravity_);
	s.dt = dt;
	s.still_speed = sleepSpeed_;
	s.wake = wake_;
	s.touched = touched_;
	s.pad = 0;
	wake_ = touched_ = false;
}

// Queues the step's jobs, all at once, behind those of the step before: barriers keep the phases
// apart. The step's Queued is free: its last user's results were taken.
bool PhysicsWorld::queueStep(f32 dt)
{
	const u32 which = ++step_ % 2;
	const Queued &q = queued_[which];
	PhysFrame &f = *q.frame;
	const u32 bodies = end_ ? end_ : 1;	// at least an empty slot
	memset(&f, 0, sizeof(f));
	for (u32 i = 0; i < changeCount_; ++i) {
		const PhysChange &c = changes_[i];
		q.changes[i] = c;
		if (c.change == PHYS_ADD)
			q.added[c.index] = added_[c.index];
		if (c.index >= f.change_bodies)
			f.change_bodies = c.index + 1;
	}
	f.change_count = changeCount_;
	changeCount_ = 0;
	f.bodies_ea = ea(bodies_);
	f.pairs_ea = ea(work_->pairs);
	f.manifolds_ea = ea(which ? work_->manifolds : work_->old);
	f.old_ea = ea(which ? work_->old : work_->manifolds);
	f.old_result_ea = ea(result(queued_[1 - which].frame));
	f.constraints_ea = ea(work_->constraints);
	f.pair_counts_ea = ea(counts(&f));
	f.contact_counts_ea = ea(counts(&f) + kJobs);
	f.sleep_count_ea = ea(counts(&f) + 2 * kJobs);
	f.hits_ea = ea(q.hits);
	f.result_ea = ea(result(&f));
	f.poses_ea = ea(q.poses);
	f.changes_ea = ea(q.changes);
	f.added_ea = ea(q.added);
	f.body_count = bodies;
	f.max_pairs = work_->max_pairs;
	// Not more than SPUs: each one reads all bodies.
	const u32 most = jobs_->spuCount() < kJobs ? jobs_->spuCount() : kJobs, some = 1 + (bodies - 1) / 96;
	f.pair_jobs = f.contact_jobs = some < most ? some : most;
	f.hit_speed = hitSpeed_;
	describe(f.step, dt);

	const u32 phases[5] = {f.change_count ? 1u : 0u, f.pair_jobs, sleepSpeed_ > 0.0f ? 1u : 0u, f.contact_jobs, 1};
	const u32 scratch[5] = {static_cast<u32>(PHYS_CHANGES_SCRATCH(f.change_bodies)), static_cast<u32>(PHYS_PAIRS_SCRATCH(bodies)),
							static_cast<u32>(PHYS_SLEEP_SCRATCH(bodies)), static_cast<u32>(PHYS_CONTACTS_SCRATCH(bodies)),
						    static_cast<u32>(PHYS_SOLVE_SCRATCH(bodies))};
	SpuJob *job = q.jobs;
	bool first = running_ == 0;		// nothing to wait for
	++running_;
	for (u32 phase = 0; phase < 5; ++phase) {
		const SpuJob *list[kJobs];
		if (!phases[phase])
			continue;
		for (u32 i = 0; i < phases[phase]; ++i, ++job) {
			job->reset(programs_[phase]);
			job->addInput(&f, sizeof(PhysFrame));
			job->setScratchSize(scratch[phase]);
			PhysJob *p = job->params<PhysJob>();
			if (!p)
				return false;
			memset(p, 0, sizeof(*p));
			p->index = i;
			list[i] = job;
		}
		Result r = first ? Result::Ok : jobs_->barrier(static_cast<u16>(1u << group_));
		if (ok(r))
			r = jobs_->submitList(list, phases[phase], fences_[which], group_);
		if (!ok(r)) {
			printf("nucleus: PhysicsWorld: jobs not queued: %s\n", resultString(r));
			return false;
		}
		first = false;
	}
	return true;
}

// The results of the oldest step queued: false when there is none, or it is unfinished and wait
// is not set.
bool PhysicsWorld::takeStep(bool wait)
{
	if (!running_ || stuck_)
		return false;
	const u32 step = step_ - running_ + 1;
	if (!wait && !fences_[step % 2].done())
		return false;
	if (!ok(fences_[step % 2].wait(1000000))) {
		printf("nucleus: PhysicsWorld: a step did not finish: the world stands still\n");
		stuck_ = true;
		return false;
	}
	--running_;
	const Queued &q = queued_[step % 2];
	const PhysResult &r = *result(q.frame);
	work_->pair_count = r.pairs;
	work_->dropped = r.dropped;
	work_->manifold_count = r.contacts;
	publish(step, q.poses, sizeof(PhysPose), q.frame->body_count, q.hits, r.hits);
	stats_.asleep = r.asleep;
	stats_.behind = running_;
#ifdef NUCLEUS_PROFILE
	const PhysCount *c = counts(q.frame);
	u32 pairTicks = 0, contactTicks = 0;
	for (u32 i = 0; i < q.frame->pair_jobs; ++i)
		pairTicks += c[i].ticks;
	for (u32 i = 0; i < q.frame->contact_jobs; ++i)
		contactTicks += c[kJobs + i].ticks;
	const u32 ticks = r.ticks + c[2 * kJobs].ticks + pairTicks + contactTicks;
	stats_.spuMs = static_cast<f32>(ticks) / kTicksPerMs;
	stats_.pairsMs = static_cast<f32>(pairTicks) / kTicksPerMs;
	stats_.contactsMs = static_cast<f32>(contactTicks) / kTicksPerMs;
	stats_.solveMs = static_cast<f32>(r.ticks) / kTicksPerMs;
#endif
	return true;
}

void PhysicsWorld::finish()
{
	while (takeStep(true)) {
	}
}

void PhysicsWorld::step(f32 dt)
{
	if (!memory_ || dt <= 0.0f || stuck_)
		return;
#ifdef NUCLEUS_PROFILE
	const u64 start = Clock::now();
#endif
	hitCount_ = 0;
	// From what is shown now to the results that come: none, and all stands still; two, and it
	// catches up.
	for (u32 i = 0; i < end_; ++i)
		slots_[i].last = slots_[i].now;
	if (jobs_) {
		while (takeStep(false)) {
		}
#ifdef NUCLEUS_PROFILE
		const u64 waitStart = Clock::now();
#endif
		if (running_ == 2)
			takeStep(true);
#ifdef NUCLEUS_PROFILE
		stats_.waitMs = static_cast<f32>(Clock::toSeconds(Clock::now() - waitStart) * 1000.0);
#endif
		if (stuck_)
			return;
		if (!queueStep(dt))
			stuck_ = true;
		stats_.behind = running_;
	} else {
		makeChanges();
		PhysStep s;
		describe(s, dt);
		phys_step(bodies_, end_, &s, work_);
		stats_.asleep = 0;
		for (u32 i = 0; i < end_; ++i)
			stats_.asleep += bodies_[i].flags & PHYS_BODY_ASLEEP ? 1 : 0;
		PhysHit *found = queued_[0].hits;
		u32 hits = 0;
		for (u32 i = 0; i < work_->manifold_count && hits < kMaxHits; ++i)
			hits += phys_hit(&work_->manifolds[i], hitSpeed_, &found[hits]) ? 1 : 0;
		publish(++step_, bodies_, sizeof(PhysBody), end_, found, hits);
	}
#ifdef NUCLEUS_PROFILE
	stats_.ppuMs = static_cast<f32>(Clock::toSeconds(Clock::now() - start) * 1000.0);
#endif
}

void PhysicsWorld::updateNodes(f32 alpha)
{
	for (u32 i = 0; i < end_; ++i) {
		const Slot &s = slots_[i];
		if (!s.used || !s.node)
			continue;
		const f32 *p = s.last.position, *q = s.now.position, *a = s.last.rotation, *b = s.now.rotation;
		// The shorter way round: a quaternion and its negative are the same rotation.
		const f32 toward = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0.0f ? -alpha : alpha;
		const f32 rest = 1.0f - alpha;
		s.node->setPosition(Vector3(p[0] * rest + q[0] * alpha, p[1] * rest + q[1] * alpha, p[2] * rest + q[2] * alpha));
		s.node->setRotation(Quat(a[0] * rest + b[0] * toward, a[1] * rest + b[1] * toward, a[2] * rest + b[2] * toward,
								 a[3] * rest + b[3] * toward));	// which makes it a unit one
	}
}

} // namespace nucleus
