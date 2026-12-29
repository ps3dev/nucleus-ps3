#ifndef NUCLEUS_PHYSICS_JOBS_H
#define NUCLEUS_PHYSICS_JOBS_H

/*
 * A step on the SPUs (spu/physics_*.c), shared by the PPU and the jobs. Same result as phys_step(),
 * whatever the number of jobs:
 *
 *   changes   one job, if there are any: the game's changes to the bodies
 *   pairs     pair_jobs jobs: each works out every body's bounds and finds the pairs of its share
 *             of rows, into a list of its own
 *   sleep     one job, unless nothing may sleep: which bodies sleep in this step
 *   contacts  contact_jobs jobs: each takes its share of all those pairs, finds their contacts and
 *             makes them ready for the solver. A share starts in manifolds and constraints where
 *             it does among the pairs, so there are gaps between the jobs' contacts. Those of
 *             sleeping bodies are only kept: they have no constraint
 *   solve     one job: groups the constraints by four in their place, solves, moves the bodies,
 *             and closes the gaps in manifolds; copies what
 *             the PPU reads of the bodies, since the next step may follow at once
 *
 * With barriers between them. All are queued at once: each reads what the ones before it counted.
 * The next step may be queued behind them before they finished: the two share the bodies, pairs and
 * constraints, use the two lists of manifolds in turn, and have the rest for themselves.
 * A job's input is the PhysFrame, its own data a PhysJob.
 */

#include "physics_changes.h"
#include "physics_step.h"

#define PHYS_JOBS_MAX		8		/* of the pairs and of the contacts each */
#define PHYS_BODIES_MAX		1024
#define PHYS_HITS_MAX		128

typedef struct PhysFrame {
	uint64_t bodies_ea;			/* PhysBody[body_count] */
	uint64_t pairs_ea;			/* PhysPair[PHYS_JOBS_MAX][max_pairs]: a list per pairs job */
	uint64_t manifolds_ea;		/* PhysManifold[max_pairs]: written */
	uint64_t old_ea;			/* PhysManifold[]: the last step's, without gaps */
	uint64_t old_result_ea;		/* the last step's PhysResult: how many those are */
	uint64_t constraints_ea;	/* PhysConstraint[max_pairs]; then the PhysBatches */
	uint64_t pair_counts_ea;	/* PhysCount[pair_jobs] */
	uint64_t sleep_count_ea;	/* PhysCount: the ticks only */
	uint64_t contact_counts_ea;	/* PhysCount[contact_jobs] */
	uint64_t hits_ea;			/* PhysHit[PHYS_HITS_MAX] */
	uint64_t result_ea;			/* PhysResult */
	uint64_t poses_ea;			/* PhysPose[body_count]: written */
	uint64_t changes_ea;		/* PhysChange[change_count] */
	uint64_t added_ea;			/* PhysBody[]: the added ones, by index */
	uint32_t body_count;
	uint32_t max_pairs;			/* a multiple of 4 */
	uint32_t change_count;
	uint32_t change_bodies;		/* the changed ones lie below */
	uint32_t pair_jobs;
	uint32_t contact_jobs;
	float hit_speed;
	PhysStep step;
	uint32_t pad[1];
} __attribute__((aligned(16))) PhysFrame;

typedef struct PhysJob {
	uint32_t index;				/* among the jobs of its phase */
	uint32_t pad[3];
} PhysJob;

/* what a job of the first two phases leaves for the next */
typedef struct PhysCount {
	uint32_t first;				/* contacts: where its run starts */
	uint32_t count;				/* pairs: found, also those there was no room for */
	uint32_t ticks;				/* its SPU time (profile builds) */
	uint32_t awake;				/* contacts: those to solve, constraints from first on */
} __attribute__((aligned(16))) PhysCount;

typedef struct PhysResult {
	uint32_t pairs;				/* used */
	uint32_t dropped;
	uint32_t contacts;
	uint32_t hits;
	uint32_t ticks;				/* the solve job's SPU time (profile builds) */
	uint32_t asleep;			/* bodies */
	uint32_t pad[2];
} __attribute__((aligned(16))) PhysResult;

/* the jobs' buffers */
#define PHYS_BODY_CHUNK		64		/* 8 KB */
#define PHYS_CHANGE_CHUNK	64		/* 3 KB */
#define PHYS_PAIRS_FLUSH	4096	/* 16 KB */
#define PHYS_PAIRS_CHUNK	512		/* 2 KB */
#define PHYS_OLD_CHUNK		32		/* 5 KB */
#define PHYS_OUT_CHUNK		24		/* 4 KB and 8 KB */
#define PHYS_GROUND_SLOTS	4		/* 7 KB: the heights under so many bodies */
/* a row of them as it is loaded, whole 16 bytes, and up to 3 more so that every row begins alike */
#define PHYS_GROUND_PITCH	(PHYS_GROUND_SIDE + 11)
#define PHYS_GROUND_BYTES	(PHYS_GROUND_SIDE * PHYS_GROUND_PITCH * sizeof(float))
#define PHYS_SOLVE_CHUNK	16		/* 5 KB: 4 PhysBatches */
#define PHYS_SOLVE_BUFFERS	3

#define PHYS_CHANGES_SCRATCH(bodies)													\
	((bodies) * sizeof(PhysBody) + PHYS_CHANGE_CHUNK * sizeof(PhysChange))
#define PHYS_PAIRS_SCRATCH(bodies)														\
	(PHYS_BOUNDS4(bodies) * sizeof(PhysBounds4) + 2 * PHYS_BODY_CHUNK * sizeof(PhysBody) +			\
	 (PHYS_PAIRS_FLUSH + PHYS_BODIES_MAX) * sizeof(PhysPair))
#define PHYS_SLEEP_SCRATCH(bodies)														\
	(2 * PHYS_BODY_CHUNK * sizeof(PhysBody) + PHYS_OLD_CHUNK * sizeof(PhysManifold) +	\
	 PHYS_PAIRS_CHUNK * sizeof(PhysPair) + (bodies) * (sizeof(uint16_t) + sizeof(uint8_t)))
#define PHYS_CONTACTS_SCRATCH(bodies)													\
	((bodies) * sizeof(PhysBody) + PHYS_OLD_CHUNK * sizeof(PhysManifold) +				\
	 2 * PHYS_OUT_CHUNK * (sizeof(PhysManifold) + sizeof(PhysConstraint)) +				\
	 (PHYS_PAIRS_CHUNK + 4) * sizeof(PhysPair) + PHYS_GROUND_SLOTS * PHYS_GROUND_BYTES)
#define PHYS_SOLVE_SCRATCH(bodies)														\
	((bodies) * sizeof(PhysSolverBody) +												\
	 PHYS_SOLVE_BUFFERS * PHYS_SOLVE_CHUNK * (sizeof(PhysConstraint) + sizeof(PhysManifold)) +	\
	 PHYS_BODY_CHUNK * (sizeof(PhysBody) + sizeof(PhysPose)) + PHYS_HITS_MAX * sizeof(PhysHit))

/* the solve job's windows lie where its last three buffers come later */
PHYS_STATIC_ASSERT((PHYS_WINDOW + 1) * sizeof(PhysBatch) + PHYS_BODIES_MAX * sizeof(uint16_t) <=
				   PHYS_SOLVE_BUFFERS * PHYS_SOLVE_CHUNK * sizeof(PhysManifold) +
				   PHYS_BODY_CHUNK * (sizeof(PhysBody) + sizeof(PhysPose)) + PHYS_HITS_MAX * sizeof(PhysHit), "no room");
PHYS_STATIC_ASSERT(sizeof(PhysFrame) % 16 == 0 && sizeof(PhysFrame) == 176, "PhysFrame is DMAed: keep its size");
PHYS_STATIC_ASSERT(sizeof(PhysCount) == 16 && sizeof(PhysResult) == 32, "DMAed: keep the sizes");

/* the first row of the pairs job k of jobs: row i is compared with the count - 1 - i after it, and
 * every job makes about as many comparisons */
static inline uint32_t phys_first_row(uint32_t count, uint32_t k, uint32_t jobs)
{
	const uint32_t all = count * (count - 1) / 2;
	uint32_t i = 0, done = 0;

	if (k >= jobs)
		return count;
	while (i < count && done < all / jobs * k)
		done += count - 1 - i++;
	return i;
}

#endif
