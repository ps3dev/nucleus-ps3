#include <nucleus/physics/physics_world.hpp>

#include <malloc.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <new>

#include <nucleus/builtin_jobs.hpp>
#include <nucleus/clock.hpp>
#include <nucleus/debug.hpp>
#include <nucleus/scene.hpp>

#include "physics_jobs.h"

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

PhysicsBody PhysicsBody::plane(const Vector3 &normal, const Point3 &point)
{
	PhysicsBody b;
	b.shape = PhysicsShape::Plane;
	b.size = normalize(normal);
	b.mass = 0.0f;
	b.position = point;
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

	const u32 bodies = config.maxBodies, pairs = (config.maxPairs + 3) & ~3u, commands = bodies * 5;
	// Laid out one after the other, each on a cache line of its own.
	u32 bytes = 0;
	auto place = [&bytes](u32 count, u32 size) {
		const u32 at = bytes;
		bytes += (count * size + 127) & ~127u;
		return at;
	};
	const u32 atBodies = place(bodies, sizeof(PhysBody)), atAdded = place(bodies, sizeof(PhysBody));
	const u32 atWork = place(1, sizeof(PhysWork)), atBounds = place(bodies, sizeof(PhysBounds));
	const u32 atPairs = place(pairs * (config.jobs ? kJobs : 1), sizeof(PhysPair)), atManifolds = place(pairs, sizeof(PhysManifold));
	const u32 atOld = place(pairs, sizeof(PhysManifold)), atSolver = place(bodies, sizeof(PhysSolverBody));
	const u32 atConstraints = place(pairs, sizeof(PhysConstraint)), atSlots = place(bodies, sizeof(Slot));
	const u32 atCommands = place(commands, sizeof(Command)), atHits = place(kMaxHits, sizeof(PhysicsHit));
	const u32 atFound = place(kMaxHits, sizeof(PhysHit));
	// The frame, then what the jobs count: PhysCount[2][kJobs], PhysResult.
	const u32 atFrame = place(1, sizeof(PhysFrame));
	place(1, 2 * kJobs * sizeof(PhysCount) + sizeof(PhysResult));
	const u32 atJobs = place(2 * kJobs + 1, sizeof(SpuJob));

	memory_ = memalign(128, bytes);
	if (!memory_)
		return Result::ErrOutOfMemory;
	memset(memory_, 0, bytes);
	u8 *p = static_cast<u8 *>(memory_);
	bodies_ = reinterpret_cast<PhysBody *>(p + atBodies);
	added_ = reinterpret_cast<PhysBody *>(p + atAdded);
	work_ = reinterpret_cast<PhysWork *>(p + atWork);
	work_->bounds = reinterpret_cast<PhysBounds *>(p + atBounds);
	work_->pairs = reinterpret_cast<PhysPair *>(p + atPairs);
	work_->manifolds = reinterpret_cast<PhysManifold *>(p + atManifolds);
	work_->old = reinterpret_cast<PhysManifold *>(p + atOld);
	work_->solver_bodies = reinterpret_cast<PhysSolverBody *>(p + atSolver);
	work_->constraints = reinterpret_cast<PhysConstraint *>(p + atConstraints);
	work_->max_pairs = pairs;
	slots_ = reinterpret_cast<Slot *>(p + atSlots);
	commands_ = reinterpret_cast<Command *>(p + atCommands);
	hits_ = reinterpret_cast<PhysicsHit *>(p + atHits);
	for (u32 i = 0; i < kMaxHits; ++i)
		new (&hits_[i]) PhysicsHit();
	found_ = reinterpret_cast<PhysHit *>(p + atFound);
	frame_ = reinterpret_cast<PhysFrame *>(p + atFrame);
	jobDescs_ = reinterpret_cast<SpuJob *>(p + atJobs);
	for (u32 i = 0; i < 2 * kJobs + 1; ++i)
		new (&jobDescs_[i]) SpuJob();
	maxBodies_ = bodies;
	maxCommands_ = commands;
	commandCount_ = hitCount_ = end_ = 0;
	hitSpeed_ = config.hitSpeed;
	gravity_ = config.gravity;
	stats_ = PhysicsStats();
	jobs_ = config.jobs;
	group_ = config.group;
	if (jobs_) {
		static const BuiltinJobs::Id kIds[3] = {BuiltinJobs::Id::PhysicsPairs, BuiltinJobs::Id::PhysicsContacts,
												BuiltinJobs::Id::PhysicsSolve};
		Result r = fence_.init();
		for (u32 i = 0; ok(r) && i < 3; ++i)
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
	if (running_ && !ok(fence_.wait(1000000)))
		printf("nucleus: PhysicsWorld: its jobs did not finish: its memory stays allocated\n");
	else
		free(memory_);	// else the SPUs may still write to it
	running_ = stuck_ = false;
	fence_.release();
	for (SpuProgram &program : programs_)
		program.release();
	jobs_ = nullptr;
	found_ = nullptr;
	frame_ = nullptr;
	jobDescs_ = nullptr;
	memory_ = nullptr;
	bodies_ = added_ = nullptr;
	work_ = nullptr;
	slots_ = nullptr;
	commands_ = nullptr;
	hits_ = nullptr;
	maxBodies_ = maxCommands_ = commandCount_ = hitCount_ = end_ = 0;
	stats_ = PhysicsStats();
}

//---------------------------------------------------------------------------------------------

s32 PhysicsWorld::find(BodyId id) const
{
	const u32 index = (id & 0xffff) - 1;
	return id != kNoBody && index < end_ && slots_[index].used && slots_[index].generation == id >> 16
			   ? static_cast<s32>(index) : -1;
}

// The next command, for the body; nullptr: no such body, or no room.
PhysicsWorld::Command *PhysicsWorld::command(BodyId id, Change change)
{
	const s32 index = find(id);
	if (index < 0)
		return nullptr;
	// A place stays free for the removal of every body there is: remove() always works.
	if (change != Change::Add && change != Change::Remove && commandCount_ + stats_.bodies >= maxCommands_) {
		printf("nucleus: PhysicsWorld: more than %u changes between two steps: the rest is lost\n",
			   maxCommands_ - stats_.bodies);
		return nullptr;
	}
	Command *c = &commands_[commandCount_++];
	c->change = change;
	c->index = static_cast<u32>(index);
	return c;
}

BodyId PhysicsWorld::add(const PhysicsBody &body)
{
	if (!memory_)
		return kNoBody;
	const bool plane = body.shape == PhysicsShape::Plane, sphere = body.shape == PhysicsShape::Sphere;
	f32 size[3];
	store(size, body.size);
	if (body.mass < 0.0f || (plane && body.mass != 0.0f) ||
		(!plane && (size[0] <= 0.0f || (!sphere && (size[1] <= 0.0f || size[2] <= 0.0f)))))
		return kNoBody;

	u32 index = 0;
	while (index < end_ && slots_[index].used)
		++index;
	if (index == maxBodies_ || commandCount_ + stats_.bodies + 2 > maxCommands_)	// its Add and Remove
		return kNoBody;
	Slot &s = slots_[index];
	s.used = s.moved = s.fresh = true;
	if (index == end_)
		++end_;

	PhysBody &b = added_[index];
	memset(&b, 0, sizeof(b));
	b.shape = plane ? PHYS_PLANE : sphere ? PHYS_SPHERE : PHYS_BOX;
	b.flags = PHYS_BODY_ACTIVE | PHYS_BODY_FRESH;
	memcpy(b.size, size, sizeof(size));
	store(b.rotation, normalize(body.rotation));
	store(b.velocity, body.velocity);
	store(b.angular, body.angularVelocity);
	b.friction = body.friction;
	b.restitution = body.restitution;
	b.linear_damping = body.linearDamping;
	b.angular_damping = body.angularDamping;
	b.gravity_scale = body.gravityScale;
	store(b.position, Vector3(body.position));
	if (plane) {
		// It stays at the origin: its offset says where it is.
		b.size_w = size[0] * b.position[0] + size[1] * b.position[1] + size[2] * b.position[2];
		memset(b.position, 0, sizeof(b.position));
		memset(b.velocity, 0, sizeof(b.velocity));
		memset(b.angular, 0, sizeof(b.angular));
	} else if (body.mass > 0.0f) {
		b.inv_mass = 1.0f / body.mass;
		if (sphere) {
			b.inv_inertia[0] = b.inv_inertia[1] = b.inv_inertia[2] = 2.5f / (body.mass * size[0] * size[0]);
		} else {
			const f32 xx = size[0] * size[0], yy = size[1] * size[1], zz = size[2] * size[2];
			b.inv_inertia[0] = 3.0f / (body.mass * (yy + zz));
			b.inv_inertia[1] = 3.0f / (body.mass * (xx + zz));
			b.inv_inertia[2] = 3.0f / (body.mass * (xx + yy));
		}
	}
	store(s.now.position, Vector3(body.position));
	memcpy(s.now.rotation, b.rotation, sizeof(b.rotation));
	s.last = s.now;
	memcpy(s.velocity, b.velocity, sizeof(b.velocity));
	memcpy(s.angular, b.angular, sizeof(b.angular));
	s.node = body.node;
	s.user = body.user;
	++stats_.bodies;

	const BodyId id = idOf(index);
	command(id, Change::Add);
	return id;
}

void PhysicsWorld::remove(BodyId id)
{
	Command *c = command(id, Change::Remove);
	if (!c)
		return;
	Slot &s = slots_[c->index];
	s.used = false;
	++s.generation;
	s.node = nullptr;
	s.user = nullptr;
	--stats_.bodies;
	while (end_ && !slots_[end_ - 1].used)
		--end_;
}

void PhysicsWorld::setTransform(BodyId id, const Point3 &position, const Quat &rotation)
{
	Command *c = command(id, Change::Place);
	if (!c)
		return;
	Slot &s = slots_[c->index];
	store(c->v, Vector3(position));
	store(c->v + 4, normalize(rotation));
	memcpy(s.now.position, c->v, sizeof(s.now.position));
	memcpy(s.now.rotation, c->v + 4, sizeof(s.now.rotation));
	s.last = s.now;
	s.moved = true;
}

void PhysicsWorld::setVelocity(BodyId id, const Vector3 &velocity)
{
	if (Command *c = command(id, Change::Velocity))
		store(c->v, velocity);
}

void PhysicsWorld::setAngularVelocity(BodyId id, const Vector3 &velocity)
{
	if (Command *c = command(id, Change::Angular))
		store(c->v, velocity);
}

void PhysicsWorld::applyImpulse(BodyId id, const Vector3 &impulse)
{
	if (Command *c = command(id, Change::Impulse))
		store(c->v, impulse);
}

void PhysicsWorld::applyImpulse(BodyId id, const Vector3 &impulse, const Point3 &point)
{
	if (Command *c = command(id, Change::ImpulseAt)) {
		store(c->v, impulse);
		store(c->v + 4, Vector3(point));
	}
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

SceneNode *PhysicsWorld::node(BodyId id) const
{
	const s32 i = find(id);
	return i < 0 ? nullptr : slots_[i].node;
}

void *PhysicsWorld::user(BodyId id) const
{
	const s32 i = find(id);
	return i < 0 ? nullptr : slots_[i].user;
}

//---------------------------------------------------------------------------------------------

// Between two steps: the changes made since the last, in their order.
void PhysicsWorld::applyCommands()
{
	for (u32 i = 0; i < commandCount_; ++i) {
		const Command &c = commands_[i];
		PhysBody &b = bodies_[c.index];
		switch (c.change) {
		case Change::Add:
			b = added_[c.index];
			break;
		case Change::Remove:
			memset(&b, 0, sizeof(b));
			break;
		case Change::Place:
			if (b.shape == PHYS_PLANE) {
				b.size_w = b.size[0] * c.v[0] + b.size[1] * c.v[1] + b.size[2] * c.v[2];
			} else {
				memcpy(b.position, c.v, sizeof(b.position));
				memcpy(b.rotation, c.v + 4, sizeof(b.rotation));
			}
			break;
		case Change::Velocity:
			if (b.shape != PHYS_PLANE)
				memcpy(b.velocity, c.v, sizeof(b.velocity));
			break;
		case Change::Angular:
			if (b.shape != PHYS_PLANE)
				memcpy(b.angular, c.v, sizeof(b.angular));
			break;
		case Change::Impulse:
			pv_store(b.velocity, pv_madd(pv_load(b.velocity), pv_load(c.v), b.inv_mass));
			break;
		case Change::ImpulseAt: {
			const PhysV3 j = pv_load(c.v), arm = pv_sub(pv_load(c.v + 4), pv_load(b.position));
			const PhysM3 r = pm_from_quat(b.rotation), inertia = pm_rotate_diag(&r, b.inv_inertia);
			pv_store(b.velocity, pv_madd(pv_load(b.velocity), j, b.inv_mass));
			pv_store(b.angular, pv_add(pv_load(b.angular), pm_mul(&inertia, pv_cross(arm, j))));
			break;
		}
		}
	}
	commandCount_ = 0;
	for (u32 i = 0; i < end_; ++i)
		slots_[i].moved = slots_[i].fresh = false;
}

// A step's results, for the PPU to read.
void PhysicsWorld::publish(const PhysHit *hits, u32 hitCount)
{
	for (u32 i = 0; i < end_; ++i) {
		Slot &s = slots_[i];
		const PhysBody &b = bodies_[i];
		if (!s.used || s.moved || b.shape == PHYS_PLANE)
			continue;
		s.last = s.now;
		memcpy(s.now.position, b.position, sizeof(b.position));
		memcpy(s.now.rotation, b.rotation, sizeof(b.rotation));
		memcpy(s.velocity, b.velocity, sizeof(b.velocity));
		memcpy(s.angular, b.angular, sizeof(b.angular));
	}
	hitCount_ = 0;
	for (u32 i = 0; i < hitCount; ++i) {
		const PhysHit &f = hits[i];
		const Slot &a = slots_[f.a], &b = slots_[f.b];
		if (!a.used || !b.used || a.fresh || b.fresh)
			continue;	// gone while the step ran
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

// Queues the step's jobs, all at once: barriers keep the phases apart.
bool PhysicsWorld::submitStep(f32 dt)
{
	PhysCount *counts = reinterpret_cast<PhysCount *>(frame_ + 1);
	PhysFrame &f = *frame_;
	PhysManifold *old = work_->manifolds;
	work_->manifolds = work_->old;
	work_->old = old;
	memset(&f, 0, sizeof(f));
	f.bodies_ea = ea(bodies_);
	f.pairs_ea = ea(work_->pairs);
	f.manifolds_ea = ea(work_->manifolds);
	f.old_ea = ea(work_->old);
	f.constraints_ea = ea(work_->constraints);
	f.pair_counts_ea = ea(counts);
	f.contact_counts_ea = ea(counts + kJobs);
	f.hits_ea = ea(found_);
	f.result_ea = ea(counts + 2 * kJobs);
	f.body_count = end_;
	f.max_pairs = work_->max_pairs;
	f.old_count = work_->manifold_count;
	f.pair_jobs = f.contact_jobs = 1 + (end_ - 1) / 96 < kJobs ? 1 + (end_ - 1) / 96 : kJobs;
	f.hit_speed = hitSpeed_;
	store(f.step.gravity, gravity_);
	f.step.dt = dt;

	const u32 phases[3] = {f.pair_jobs, f.contact_jobs, 1};
	const u32 scratch[3] = {static_cast<u32>(PHYS_PAIRS_SCRATCH(end_)), static_cast<u32>(PHYS_CONTACTS_SCRATCH(end_)),
							static_cast<u32>(PHYS_SOLVE_SCRATCH(end_))};
	SpuJob *job = jobDescs_;
	for (u32 phase = 0; phase < 3; ++phase) {
		const SpuJob *list[kJobs];
		for (u32 i = 0; i < phases[phase]; ++i, ++job) {
			job->reset(programs_[phase]);
			job->addInput(frame_, sizeof(PhysFrame));
			job->setScratchSize(scratch[phase]);
			PhysJob *p = job->params<PhysJob>();
			if (!p)
				return false;
			memset(p, 0, sizeof(*p));
			p->index = i;
			list[i] = job;
		}
		Result r = phase ? jobs_->barrier(static_cast<u16>(1u << group_)) : Result::Ok;
		if (ok(r))
			r = jobs_->submitList(list, phases[phase], fence_, group_);
		if (!ok(r)) {
			printf("nucleus: PhysicsWorld: jobs not queued: %s\n", resultString(r));
			running_ = phase > 0;
			return false;
		}
		running_ = true;
	}
	return true;
}

void PhysicsWorld::finish()
{
	if (!running_ || stuck_)
		return;
	if (!ok(fence_.wait(1000000))) {
		printf("nucleus: PhysicsWorld: a step did not finish: the world stands still\n");
		stuck_ = true;
		return;
	}
	running_ = false;
	const PhysCount *counts = reinterpret_cast<const PhysCount *>(frame_ + 1);
	const PhysResult &r = *reinterpret_cast<const PhysResult *>(counts + 2 * kJobs);
	work_->pair_count = r.pairs;
	work_->dropped = r.dropped;
	work_->manifold_count = r.contacts;
	publish(found_, r.hits);
#ifdef NUCLEUS_DEBUG
	u32 ticks = r.ticks;
	for (u32 i = 0; i < frame_->pair_jobs; ++i)
		ticks += counts[i].ticks;
	for (u32 i = 0; i < frame_->contact_jobs; ++i)
		ticks += counts[kJobs + i].ticks;
	stats_.spuMs = static_cast<f32>(ticks) / kTicksPerMs;
	stats_.solveMs = static_cast<f32>(r.ticks) / kTicksPerMs;
#endif
}

void PhysicsWorld::step(f32 dt)
{
	if (!memory_ || dt <= 0.0f || stuck_)
		return;
#ifdef NUCLEUS_DEBUG
	const u64 start = Clock::now();
#endif
	if (jobs_) {
		hitCount_ = 0;
		finish();
#ifdef NUCLEUS_DEBUG
		stats_.waitMs = static_cast<f32>(Clock::toSeconds(Clock::now() - start) * 1000.0);
#endif
		if (stuck_)
			return;
		applyCommands();
		if (!end_)
			work_->manifold_count = 0;
		else if (!submitStep(dt))
			stuck_ = true;
	} else {
		applyCommands();
		PhysStep s;
		store(s.gravity, gravity_);
		s.dt = dt;
		phys_step(bodies_, end_, &s, work_);
		u32 hits = 0;
		for (u32 i = 0; i < work_->manifold_count && hits < kMaxHits; ++i)
			hits += phys_hit(&work_->manifolds[i], hitSpeed_, &found_[hits]) ? 1 : 0;
		publish(found_, hits);
	}
#ifdef NUCLEUS_DEBUG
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
