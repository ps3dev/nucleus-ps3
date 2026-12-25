#include <nucleus/particles.hpp>

#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include <malloc.h>
#include <math.h>

#include <new>

#include <rsx/rsx.h>

#include <nucleus/builtin_jobs.hpp>
#include <nucleus/camera.hpp>
#include <nucleus/material.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/renderer.hpp>
#include "particle_params.h"

namespace nucleus {

static_assert(sizeof(NucleusParticleFrame) % 16 == 0, "a job input is a multiple of 16 bytes");
static_assert(sizeof(NucleusParticleCounters) == 128, "the counters fill one line");
static_assert(sizeof(Vertex) == NUCLEUS_PARTICLE_VERTEX, "the job writes Vertex quads");
static_assert(ParticleSystem::kMaxPlanes == NUCLEUS_PARTICLE_PLANES, "the job's collision planes");
static_assert(ParticleSystem::kMaxBursts == NUCLEUS_PARTICLE_BURSTS, "the job's bursts");
static_assert(Renderer::kFramesInFlight == 3, "a set of jobs, quads and labels per frame in flight");

namespace {

// The engine labels after Scene's: kSets per system, for up to 8 systems.
constexpr u32 kLabelFirst = Renderer::kEngineLabelFirst + 8;
constexpr u32 kSystems = 8;
constexpr u32 kGroupFirst = 8;	// the systems' job queue groups: one each, to order its frames
u32 labelsUsed = 0;	// a bit per system slot

constexpr f32 kTicksPerMs = 79800.0f;	// the SPU decrementer: the timebase, 79.8 MHz
constexpr f32 kMaxDt = 0.1f;
constexpr u32 kMaxPolls = 1000000;	// waiting for the G-buffer copy: about two seconds

void fillSource(NucleusParticleSource &out, const ParticleSystem::Source &s, u32 end)
{
	const Vector3 dir = lengthSqr(s.direction) > 0.0f ? normalize(s.direction) : Vector3(0.0f, 1.0f, 0.0f);
	out.position[0] = s.position.getX();
	out.position[1] = s.position.getY();
	out.position[2] = s.position.getZ();
	out.position[3] = s.radius;
	out.direction[0] = dir.getX();
	out.direction[1] = dir.getY();
	out.direction[2] = dir.getZ();
	out.direction[3] = s.spread;
	out.speed[0] = s.speedMin;
	out.speed[1] = s.speedMax;
	out.life[0] = s.lifeMin > 0.0f ? s.lifeMin : 0.0f;
	out.life[1] = s.lifeMax > out.life[0] ? s.lifeMax : out.life[0];
	out.end = end;
	out.pad[0] = out.pad[1] = out.pad[2] = 0;
}

} // namespace

ParticleSystem::~ParticleSystem()
{
	release();
}

Result ParticleSystem::init(Renderer &renderer, SpuJobs &jobs, u32 capacity, const Material *material)
{
	release();
	if (!jobs.ready() || !material || capacity == 0 || capacity > kMaxParticles)
		return Result::ErrInvalidArgument;

	u32 slot = 0;
	while (slot < kSystems && (labelsUsed & (1u << slot)))
		++slot;
	if (slot == kSystems) {
		printf("nucleus: ParticleSystem: more than %u systems\n", kSystems);
		return Result::ErrInvalidArgument;
	}

	capacity_ = (capacity + 3) & ~3u;
	material_ = material;
	jobs_ = &jobs;
	renderer_ = &renderer;

	Result r = BuiltinJobs::load(program_, BuiltinJobs::Id::Particles);
	for (u32 i = 0; ok(r) && i < kSets; ++i)
		r = fences_[i].init();
	if (!ok(r)) {
		release();
		return r;
	}

	state_ = memalign(128, capacity_ * 32);
	const u32 jobs_n = jobCount();
	const u32 jobBytes = kSets * jobs_n * sizeof(SpuJob);
	const u32 frameBytes = (kSets * sizeof(NucleusParticleFrame) + 127) & ~127u;
	jobMemory_ = memalign(128, jobBytes + frameBytes + kSets * sizeof(NucleusParticleCounters));
	if (!state_ || !jobMemory_) {
		release();
		return Result::ErrOutOfMemory;
	}
	memset(state_, 0, capacity_ * 32);	// life 0: every slot dead
	jobDescs_ = static_cast<SpuJob *>(jobMemory_);
	for (u32 i = 0; i < kSets * jobs_n; ++i)
		new (&jobDescs_[i]) SpuJob();
	frames_ = static_cast<u8 *>(jobMemory_) + jobBytes;
	counters_ = reinterpret_cast<NucleusParticleCounters *>(static_cast<u8 *>(frames_) + frameBytes);
	memset(counters_, 0, kSets * sizeof(NucleusParticleCounters));

	const u32 quadBytes = capacity_ * 4 * sizeof(Vertex);
	for (u32 i = 0; i < kSets; ++i) {
		vertices_[i] = renderer.allocHostMemory(quadBytes, 128);
		if (!vertices_[i]) {
			release();
			return Result::ErrHostAlloc;
		}
		memset(vertices_[i], 0, quadBytes);
		rsxAddressToOffset(vertices_[i], &vertexOffset_[i]);
	}
	if (material->blend == BlendMode::AlphaBlend) {
		keys_ = memalign(128, capacity_ * sizeof(u32));
		if (!keys_) {
			release();
			return Result::ErrOutOfMemory;
		}
		for (u32 i = 0; i < kSets; ++i) {
			indices_[i] = renderer.allocHostMemory(capacity_ * 4 * sizeof(u16), 128);
			if (!indices_[i]) {
				release();
				return Result::ErrHostAlloc;
			}
			rsxAddressToOffset(indices_[i], &indexOffset_[i]);
		}
	}

	labelsUsed |= 1u << slot;
	labels_ = kLabelFirst + slot * kSets;
	for (u32 i = 0; i < kSets; ++i)
		*renderer.labelAddress(labels_ + i) = 0;
	return Result::Ok;
}

void ParticleSystem::release()
{
	for (u32 i = 0; i < kSets; ++i) {
		if (submitted_[i] && fences_[i].valid())
			fences_[i].wait(1000000);
		submitted_[i] = false;
		fences_[i].release();
	}
	program_.release();
	for (u32 i = 0; i < kSets; ++i) {
		if (vertices_[i] && renderer_)
			renderer_->freeHostMemory(vertices_[i]);
		vertices_[i] = nullptr;
		if (indices_[i] && renderer_)
			renderer_->freeHostMemory(indices_[i]);
		indices_[i] = nullptr;
	}
	free(keys_);
	keys_ = nullptr;
	drawSorted_ = false;
	if (jobDescs_) {
		for (u32 i = 0; i < kSets * jobCount(); ++i)
			jobDescs_[i].~SpuJob();
	}
	free(jobMemory_);
	jobMemory_ = nullptr;
	jobDescs_ = nullptr;
	frames_ = nullptr;
	counters_ = nullptr;
	free(state_);
	state_ = nullptr;
	if (labels_) {
		labelsUsed &= ~(1u << ((labels_ - kLabelFirst) / kSets));
		labels_ = 0;
	}
	capacity_ = 0;
	lastSet_ = drawSet_ = -1;
	pendingDt_ = spawnCarry_ = 0.0f;
	burstCount_ = 0;
	alive_ = 0;
	spuMs_ = 0.0f;
}

bool ParticleSystem::burst(u32 count, const Source &source)
{
	if (!state_ || burstCount_ == kMaxBursts)
		return false;
	if (count) {
		bursts_[burstCount_].count = count < capacity_ ? count : capacity_;
		bursts_[burstCount_++].source = source;
	}
	return true;
}

bool ParticleSystem::submit(Renderer &renderer, const Camera &camera, const SceneDepth *depth)
{
	drawSet_ = -1;
	if (!state_)
		return false;

	const u32 frame = static_cast<u32>(renderer.frameIndex()), set = frame % kSets;
	// The numbers of the newest frame whose jobs finished.
	for (u32 age = 1; age <= kSets; ++age) {
		const u32 s = (frame + kSets - age) % kSets;
		if (!submitted_[s] || !fences_[s].done())
			continue;
		const NucleusParticleCounters &c = counters_[s];
		alive_ = c.alive;
		spuMs_ = static_cast<f32>(c.ticks) / kTicksPerMs;
		sceneHits_ = c.hits;
		sceneTimeouts_ = c.timeouts;
		break;
	}

	// This set's last jobs finished long ago, normally: the GPU has drawn what they wrote.
	if (submitted_[set] && !ok(fences_[set].wait(1000000))) {
		printf("nucleus: particle jobs did not finish; the system stops\n");
		release();
		return false;
	}
	submitted_[set] = false;

	// The particles are stepped in place: the last frame's jobs come first. The queue sees to it;
	// waiting here would hold the CPU for most of the frame in DeferredSpu, where they follow the
	// light jobs. It takes jobs in order, so nothing submitted later can keep these from an SPU.
	const u32 group = kGroupFirst + (labels_ - kLabelFirst) / kSets;
	if (lastSet_ >= 0 && submitted_[lastSet_] && (clear_ || !ok(jobs_->barrier(static_cast<u16>(1u << group)))) &&
		!ok(fences_[lastSet_].wait(1000000)))
		return false;

	if (clear_) {
		memset(state_, 0, capacity_ * 32);
		clear_ = false;
	}

	f32 dt = pendingDt_ > kMaxDt ? kMaxDt : pendingDt_;
	pendingDt_ = 0.0f;
	const Emitter &e = emitter_;
	f32 spawnF = (e.rate > 0.0f ? e.rate * dt : 0.0f) + spawnCarry_;
	u32 spawn = spawnF > static_cast<f32>(capacity_) ? capacity_ : static_cast<u32>(spawnF);
	spawnCarry_ = spawnF - static_cast<f32>(spawn);
	if (spawnCarry_ > 1.0f)
		spawnCarry_ = 0.0f;	// more than fits: not owed later

	NucleusParticleFrame &f = static_cast<NucleusParticleFrame *>(frames_)[set];
	fillSource(f.sources[0], e, spawn);
	for (u32 k = 0; k < burstCount_; ++k) {
		spawn = spawn + bursts_[k].count < capacity_ ? spawn + bursts_[k].count : capacity_;
		fillSource(f.sources[1 + k], bursts_[k].source, spawn);
	}
	const u32 frameBytes = offsetof(NucleusParticleFrame, sources) + (1 + burstCount_) * sizeof(NucleusParticleSource);
	burstCount_ = 0;
	const Matrix4 view = camera.view();
	const Vector3 right = view.getRow(0).getXYZ(), up = view.getRow(1).getXYZ();
	const f32 drag = e.drag <= 0.0f ? 1.0f : e.drag >= 1.0f ? 0.0f : powf(1.0f - e.drag, dt);
	f.gravity[0] = e.gravity.getX();
	f.gravity[1] = e.gravity.getY();
	f.gravity[2] = e.gravity.getZ();
	f.gravity[3] = drag;
	f.size[0] = e.sizeStart;
	f.size[1] = e.sizeEnd;
	f.dt = dt;
	f.pad0 = 0.0f;
	const Color *colors[2] = { &e.colorStart, &e.colorEnd };
	for (u32 k = 0; k < 2; ++k) {
		f32 *out = k ? f.color1 : f.color0;
		out[0] = colors[k]->r;
		out[1] = colors[k]->g;
		out[2] = colors[k]->b;
		out[3] = colors[k]->a;
	}
	f.right[0] = right.getX();
	f.right[1] = right.getY();
	f.right[2] = right.getZ();
	f.right[3] = 0.0f;
	f.up[0] = up.getX();
	f.up[1] = up.getY();
	f.up[2] = up.getZ();
	f.up[3] = 0.0f;
	f.plane_count = e.planeCount < kMaxPlanes ? e.planeCount : kMaxPlanes;
	for (u32 k = 0; k < NUCLEUS_PARTICLE_PLANES; ++k)
		for (u32 c = 0; c < 4; ++c)
			f.planes[k][c] = k < f.plane_count ? static_cast<f32>(e.planes[k][c]) : 0.0f;
	f.bounce = e.bounce < 0.0f ? 0.0f : e.bounce;
	f.keep = e.friction <= 0.0f ? 1.0f : e.friction >= 1.0f ? 0.0f : 1.0f - e.friction;
	f.pad1 = 0.0f;
	for (u32 r = 0; r < 3; ++r) {
		const Vector4 row = view.getRow(r);
		for (u32 c = 0; c < 4; ++c)
			f.view[r][c] = row[c];
	}
	const bool scene = e.collideScene && depth && depth->packed && depth->readyLabel;
	f.depth_ea = scene ? reinterpret_cast<uintptr_t>(depth->packed) : 0;
	f.ready_label_ea = scene ? reinterpret_cast<uintptr_t>(depth->readyLabel) : 0;
	f.depth_value = scene ? depth->readyValue : 0;
	f.depth_pitch = scene ? depth->pitch : 0;
	f.width = scene ? depth->width : 0;
	f.height = scene ? depth->height : 0;
	f.p00 = scene ? depth->p00 : 1.0f;
	f.p11 = scene ? depth->p11 : 1.0f;
	f.z_far = scene ? depth->zFar : 1.0f;
	f.thickness = e.sceneThickness > 0.0f ? e.sceneThickness : 0.0f;
	f.max_polls = kMaxPolls;
	const bool sort = sorted_ && keys_ && material_->blend == BlendMode::AlphaBlend;
	f.capacity = capacity_;
	f.pad2[0] = f.pad2[1] = 0;
	f.keys_ea = reinterpret_cast<uintptr_t>(keys_);
	f.index_ea = sort ? reinterpret_cast<uintptr_t>(indices_[set]) : 0;
	memset(&counters_[set], 0, sizeof(NucleusParticleCounters));

	// The frame's new particles, spread over the jobs (a job without dead slots drops its share).
	const u32 jobs_n = jobCount();
	const u32 value = static_cast<u32>(renderer.frameIndex()) + 1;
	const SpuJob *batch[64];
	u32 batched = 0;
	for (u32 j = 0; j < jobs_n; ++j) {
		SpuJob &job = jobDescs_[set * jobs_n + j];
		const u32 first = j * kChunk;
		const u32 count = capacity_ - first < kChunk ? capacity_ - first : kChunk;
		job.reset(program_);
		job.addInput(&f, frameBytes);
		// Any of the jobs can be the last to finish, the one that sorts.
		const u32 scratch = NUCLEUS_PARTICLE_SCRATCH(count), sortScratch = NUCLEUS_PARTICLE_SORT_SCRATCH(capacity_);
		job.setScratchSize(sort && sortScratch > scratch ? sortScratch : scratch);
		NucleusParticleJob *p = job.params<NucleusParticleJob>();
		if (!p || !job.valid())
			return false;
		p->state_ea = reinterpret_cast<uintptr_t>(state_) + first * 32;
		p->vertex_ea = reinterpret_cast<uintptr_t>(vertices_[set]) + first * 4 * sizeof(Vertex);
		p->counters_ea = reinterpret_cast<uintptr_t>(&counters_[set]);
		p->done_label_ea = reinterpret_cast<uintptr_t>(renderer.labelAddress(labels_ + set));
		p->count = count;
		p->spawn = spawn / jobs_n + (j < spawn % jobs_n ? 1u : 0u);
		seed_ = seed_ * 1664525u + 1013904223u;
		p->seed = seed_ | 1u;
		p->jobs = jobs_n;
		p->value = value;
		p->first = first;
		batch[batched++] = &job;
		if (batched == 64 || j + 1 == jobs_n) {
			const Result r = jobs_->submitList(batch, batched, fences_[set], group);
			if (!ok(r)) {
				printf("nucleus: particle jobs not queued: %s\n", resultString(r));
				// Jobs already queued finish and count; the GPU must not wait for the rest.
				*renderer.labelAddress(labels_ + set) = value;
				submitted_[set] = j + 1 > batched;
				return false;
			}
			batched = 0;
		}
	}
	submitted_[set] = true;
	lastSet_ = static_cast<s32>(set);
	drawSet_ = static_cast<s32>(set);
	drawValue_ = value;
	drawSorted_ = sort;
	return true;
}

void ParticleSystem::draw(Renderer &renderer) const
{
	if (drawSet_ < 0 || !state_)
		return;
	gcmContextData *ctx = renderer.context();
	const u32 set = static_cast<u32>(drawSet_);
	renderer.gpuWaitLabel(labels_ + set, drawValue_);

	const u32 base = vertexOffset_[set];
	const u8 stride = sizeof(Vertex);
	rsxBindVertexArrayAttrib(ctx, GCM_VERTEX_ATTRIB_POS, 0, base + offsetof(Vertex, position), stride, 3,
							 GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
	rsxBindVertexArrayAttrib(ctx, GCM_VERTEX_ATTRIB_NORMAL, 0, base + offsetof(Vertex, normal), stride, 3,
							 GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
	rsxBindVertexArrayAttrib(ctx, GCM_VERTEX_ATTRIB_COLOR0, 0, base + offsetof(Vertex, color), stride, 4,
							 GCM_VERTEX_DATA_TYPE_U8, GCM_LOCATION_CELL);
	rsxBindVertexArrayAttrib(ctx, GCM_VERTEX_ATTRIB_TEX0, 0, base + offsetof(Vertex, uv), stride, 2,
							 GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_CELL);
	// The skin and tangent slots off, as Mesh::draw leaves them without those streams.
	rsxBindVertexArrayAttrib(ctx, GCM_VERTEX_ATTRIB_WEIGHT, 0, 0, 0, 0, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
	rsxBindVertexArrayAttrib(ctx, 7, 0, 0, 0, 0, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
	rsxBindVertexArrayAttrib(ctx, 14, 0, 0, 0, 0, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
	renderer.invalidateVertexBindings();
	rsxInvalidateVertexCache(ctx);
	if (drawSorted_)
		rsxDrawIndexArray(ctx, GCM_TYPE_QUADS, indexOffset_[set], capacity_ * 4, GCM_INDEX_TYPE_16B, GCM_LOCATION_CELL);
	else
		rsxDrawVertexArray(ctx, GCM_TYPE_QUADS, 0, capacity_ * 4);
	renderer.addDraw(capacity_ * 2);
	renderer.labelDraw();
}

} // namespace nucleus
