#ifndef NUCLEUS_PARTICLE_PARAMS_H
#define NUCLEUS_PARTICLE_PARAMS_H

/*
 * The particle job (BuiltinJobs::Id::Particles), shared by the PPU and the SPU: one frame's step
 * of a run of particles of a ParticleSystem, and their quads.
 *
 * A particle is two quadwords in main memory, updated in place:
 *   position (x, y, z, age), velocity (x, y, z, life); dead while age >= life (life 0: never used)
 * Per frame the job moves the living ones (velocity += gravity * dt, then times drag; position
 * += velocity * dt; age += dt), keeps them on the free side of the collision planes (pushed
 * back onto a plane, the velocity into it reflected times bounce, the rest times friction's
 * complement), against the scene's depth when given (below), emits up to spawn new ones into
 * dead slots, and writes each
 * particle as a quad facing the camera: 4 Vertex (nucleus/mesh.hpp: position, normal, uv,
 * colour; 144 bytes, 9 quadwords, corners in order around it) at the matching place of the
 * frame's vertex buffer, drawn as GCM_TYPE_QUADS. A dead particle's quad has no area.
 *
 * Input: one NucleusParticleFrame (the frame's sources and camera, shared by the frame's jobs), as
 * far as its sources are used.
 *
 * The new particles are numbered through the sources: the emitter's, then each burst's, up to its
 * end. Job j of the frame's emits numbers j, j + jobs, j + 2 * jobs and so on.
 * Scratch: NUCLEUS_PARTICLE_SCRATCH(count) bytes. The job DMAs its particles in and out itself.
 *
 * The frame's last job (the counter line's jobs reaching NucleusParticleJob::jobs) writes value
 * to done_label_ea, which the GPU waits for before drawing the quads.
 *
 * Sorting (index_ea nonzero): each job writes a key per particle to keys_ea, its depth in the view
 * and its slot; the frame's last job, before it writes the label, sorts them and writes the system's
 * index buffer: 4 indices a quad, the farthest first, the dead ones' last.
 *
 * Scene collision (depth_ea nonzero): the frame's packed G-buffer copy of DeferredSpu
 * (shaders/nucleus_gbuffer_packed.cgh: per pixel view depth / z_far and the octahedral view-space
 * normal, as halves). After moving its particles the job waits until the GPU wrote depth_value
 * to ready_label_ea (as the light jobs do; on giving up it skips the collision), fetches the
 * texel under each living particle (a DMA list, 16 bytes each) and puts a particle that went
 * behind the surface there, by less than thickness (or its step), from in front of it, back where
 * it was, its velocity reflected about the surface's normal as at a plane.
 */

#include <stdint.h>

#define NUCLEUS_PARTICLE_CHUNK		512		/* particles a job at most */
#define NUCLEUS_PARTICLE_VERTEX		36		/* bytes of a Vertex */
#define NUCLEUS_PARTICLE_SCRATCH(count)	((count) * (32 + 4 * NUCLEUS_PARTICLE_VERTEX + 60))
/* the last job's scratch for sorting all of the system's particles: a word and a halfword each, and
 * the piece of keys or indices under way */
#define NUCLEUS_PARTICLE_SORT_PIECE	8192
#define NUCLEUS_PARTICLE_SORT_SCRATCH(capacity)	((capacity) * 4 + (((capacity) * 2 + 15) & ~15) + NUCLEUS_PARTICLE_SORT_PIECE)
#define NUCLEUS_PARTICLE_PLANES		4		/* collision planes at most */
#define NUCLEUS_PARTICLE_BURSTS		16		/* a frame at most */
#define NUCLEUS_PARTICLE_TIMEOUT	2		/* marsJobFail code: never (no waits); reserved */

/* where particles start and how */
typedef struct NucleusParticleSource {
	float position[4];		/* centre (world), w: radius of the sphere they start in */
	float direction[4];		/* xyz: unit direction they start along, w: spread (0: exactly along it;
							 * 1: about 45 degrees around it; larger: wider) */
	float speed[2];			/* start speed, min and max */
	float life[2];			/* lifetime (s), min and max */
	uint32_t end;			/* its new particles are numbered up to here */
	uint32_t pad[3];
} NucleusParticleSource;

/* the frame's shared data, a job's input (16-byte multiple) */
typedef struct NucleusParticleFrame {
	float gravity[4];		/* xyz: acceleration (world units / s^2), w: drag (velocity's factor per
							 * frame: (1 - drag)^dt, worked out by the PPU) */
	float size[2];			/* half the quad's width, at birth and at death */
	float dt;				/* this frame's step (s) */
	float pad0;
	float color0[4];		/* rgba at birth, 0 to 1 */
	float color1[4];		/* rgba at death */
	float right[4];			/* the camera's right and up (world, unit) */
	float up[4];
	float planes[NUCLEUS_PARTICLE_PLANES][4];	/* xyz unit normal, w: free where dot(n, p) + w >= 0 */
	uint32_t plane_count;	/* collision planes used, 0 to NUCLEUS_PARTICLE_PLANES */
	float bounce;			/* the velocity into a plane, reflected, times this (0 to 1) */
	float keep;				/* the velocity along it, times this at each hit (1 - friction) */
	float pad1;
	float view[3][4];		/* the camera's view matrix, rows (world to view: x right, y up, -z ahead) */
	uint64_t depth_ea;		/* scene collision: the packed G-buffer copy; 0: none */
	uint64_t ready_label_ea;	/* written depth_value by the GPU once the copy landed */
	uint32_t depth_value;
	uint32_t depth_pitch;	/* bytes per row */
	uint32_t width, height;	/* pixels */
	float p00, p11;			/* the projection's scale: ndc = view xy * (p00, p11) / distance */
	float z_far;			/* the packed depth's scale (view depth / z_far) */
	float thickness;		/* surfaces are this thick (world units) */
	uint32_t max_polls;		/* of the ready label, about two microseconds each */
	uint32_t capacity;		/* sorting: the system's particles, a multiple of 4, at most 16384 */
	uint32_t pad2[2];
	uint64_t keys_ea;		/* sorting: capacity words, 16-byte aligned */
	uint64_t index_ea;		/* capacity * 4 halfwords, 16-byte aligned; 0: not sorted */
	NucleusParticleSource sources[1 + NUCLEUS_PARTICLE_BURSTS];	/* last: only those used are sent */
} NucleusParticleFrame;

/* per job: its particles and where they go */
typedef struct NucleusParticleJob {
	uint64_t state_ea;		/* its first particle (128-byte aligned) */
	uint64_t vertex_ea;		/* its first particle's quad in the frame's vertex buffer */
	uint64_t counters_ea;	/* the frame's NucleusParticleCounters */
	uint64_t done_label_ea;	/* written with value by the frame's last job */
	uint32_t count;			/* particles, a multiple of 4, at most NUCLEUS_PARTICLE_CHUNK */
	uint32_t spawn;			/* new particles to emit into its dead slots, at most: its share */
	uint32_t seed;			/* the random numbers' start, nonzero */
	uint32_t jobs;			/* the frame's jobs */
	uint32_t value;
	uint32_t first;			/* its first particle's slot */
} NucleusParticleJob;

/* the frame's counters, one 128-byte line, added to atomically */
typedef struct NucleusParticleCounters {
	uint32_t jobs;			/* finished */
	uint32_t alive;			/* particles living after the step */
	uint32_t spawned;		/* emitted */
	uint32_t ticks;			/* SPU decrementer ticks, summed over the jobs, waits excluded */
	uint32_t hits;			/* scene collisions */
	uint32_t timeouts;		/* jobs that gave up waiting for the G-buffer copy */
	uint32_t pad[26];
} NucleusParticleCounters;

#endif
