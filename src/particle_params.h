#ifndef NUCLEUS_PARTICLE_PARAMS_H
#define NUCLEUS_PARTICLE_PARAMS_H

/*
 * The particle job (BuiltinJobs::Id::Particles), shared by the PPU and the SPU: one frame's step
 * of a run of particles of a ParticleSystem, and their quads.
 *
 * A particle is two quadwords in main memory, updated in place:
 *   position (x, y, z, age), velocity (x, y, z, life); dead while age >= life (life 0: never used)
 * Per frame the job moves the living ones (velocity += gravity * dt, then times drag; position
 * += velocity * dt; age += dt), emits up to spawn new ones into dead slots, and writes each
 * particle as a quad facing the camera: 4 Vertex (nucleus/mesh.hpp: position, normal, uv,
 * colour; 144 bytes, 9 quadwords, corners in order around it) at the matching place of the
 * frame's vertex buffer, drawn as GCM_TYPE_QUADS. A dead particle's quad has no area.
 *
 * Input: one NucleusParticleFrame (the frame's emitter and camera, shared by the frame's jobs).
 * Scratch: NUCLEUS_PARTICLE_SCRATCH(count) bytes. The job DMAs its particles in and out itself.
 *
 * The frame's last job (the counter line's jobs reaching NucleusParticleJob::jobs) writes value
 * to done_label_ea, which the GPU waits for before drawing the quads.
 */

#include <stdint.h>

#define NUCLEUS_PARTICLE_CHUNK		512		/* particles a job at most */
#define NUCLEUS_PARTICLE_VERTEX		36		/* bytes of a Vertex */
#define NUCLEUS_PARTICLE_SCRATCH(count)	((count) * 32 + (count) * 4 * NUCLEUS_PARTICLE_VERTEX)
#define NUCLEUS_PARTICLE_TIMEOUT	2		/* marsJobFail code: never (no waits); reserved */

/* the frame's shared data, a job's input (16-byte multiple) */
typedef struct NucleusParticleFrame {
	float position[4];		/* emitter centre (world), w: radius of the sphere particles start in */
	float direction[4];		/* xyz: unit direction particles start along, w: spread (0: exactly
							 * along it; 1: about 45 degrees around it; larger: wider) */
	float gravity[4];		/* xyz: acceleration (world units / s^2), w: drag (velocity's factor per
							 * frame: (1 - drag)^dt, worked out by the PPU) */
	float speed[2];			/* start speed, min and max */
	float life[2];			/* lifetime (s), min and max */
	float size[2];			/* half the quad's width, at birth and at death */
	float dt;				/* this frame's step (s) */
	float pad0;
	float color0[4];		/* rgba at birth, 0 to 1 */
	float color1[4];		/* rgba at death */
	float right[4];			/* the camera's right and up (world, unit) */
	float up[4];
} NucleusParticleFrame;

/* per job: its particles and where they go */
typedef struct NucleusParticleJob {
	uint64_t state_ea;		/* its first particle (128-byte aligned) */
	uint64_t vertex_ea;		/* its first particle's quad in the frame's vertex buffer */
	uint64_t counters_ea;	/* the frame's NucleusParticleCounters */
	uint64_t done_label_ea;	/* written with value by the frame's last job */
	uint32_t count;			/* particles, a multiple of 4, at most NUCLEUS_PARTICLE_CHUNK */
	uint32_t spawn;			/* new particles to emit into its dead slots, at most */
	uint32_t seed;			/* the random numbers' start, nonzero */
	uint32_t jobs;			/* the frame's jobs */
	uint32_t value;
	uint32_t pad;
} NucleusParticleJob;

/* the frame's counters, one 128-byte line, added to atomically */
typedef struct NucleusParticleCounters {
	uint32_t jobs;			/* finished */
	uint32_t alive;			/* particles living after the step */
	uint32_t spawned;		/* emitted */
	uint32_t ticks;			/* SPU decrementer ticks, summed over the jobs */
	uint32_t pad[28];
} NucleusParticleCounters;

#endif
