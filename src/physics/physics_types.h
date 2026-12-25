#ifndef NUCLEUS_PHYSICS_TYPES_H
#define NUCLEUS_PHYSICS_TYPES_H

/*
 * The physics core's data, shared by the PPU, the SPU jobs and the tests on the PC. Plain C.
 *
 * A step (physics_step.h) has four phases: find the pairs of bodies whose bounds overlap
 * (physics_pairs.h), let what rests sleep (physics_sleep.h), find each pair's contact points
 * (physics_contacts.h), solve the velocities and move the bodies (physics_solve.h). Units: metres, kilograms, seconds, radians.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHYS_SPHERE		0	/* size[0]: radius */
#define PHYS_CAPSULE	1	/* size[0]: radius, size[1]: half the length between its round ends, along y */
#define PHYS_BOX		2	/* size: half extents */
#define PHYS_PLANE		3	/* size: unit normal, size_w: offset; solid where normal . p < offset. Fixed */
#define PHYS_GROUND		4	/* a grid of heights, solid below. position: its first point; size[0]: from point to
							 * point, size[1]: the highest point's y; points, heights. Fixed */

#define PHYS_POINTS_MAX	4
#define PHYS_SUBSTEPS	4
/* points closer than this become contacts before they touch */
#define PHYS_MARGIN		0.02f
/* how long, in seconds, a body has to be still before it may sleep */
#define PHYS_STILL_TIME	0.5f

/* 128 bytes. inv_mass 0: nothing moves it but its own velocity */
typedef struct PhysBody {
	float position[3];
	float inv_mass;
	float rotation[4];		/* unit quaternion, x y z w */
	float velocity[3];
	uint32_t flags;			/* PHYS_BODY_* */
	float angular[3];		/* angular velocity, world axes */
	float restitution;
	float size[3];
	float size_w;
	float inv_inertia[3];	/* about the body's own axes */
	uint32_t shape;			/* PHYS_SPHERE, ... */
	float linear_damping;	/* fraction of the velocity lost per second, for small values */
	float angular_damping;
	float gravity_scale;
	float friction;
	float still;			/* for how long, in seconds */
	union {
		uint32_t points;	/* PHYS_GROUND: along x, and along z << 16 */
		float rolling;		/* PHYS_SPHERE, PHYS_CAPSULE: the friction against turning, times the radius */
	};
	uint64_t heights;		/* PHYS_GROUND: where they are in main memory: floats, along x first */
} __attribute__((aligned(16))) PhysBody;

/* the first half of a PhysBody: what a step changes, and the PPU reads */
typedef struct PhysPose {
	float position[3];
	float inv_mass;
	float rotation[4];
	float velocity[3];
	uint32_t flags;
	float angular[3];
	float restitution;
} __attribute__((aligned(16))) PhysPose;

#define PHYS_BODY_ACTIVE	1	/* else the slot is free */
#define PHYS_BODY_FRESH		2	/* added since the last step: takes nothing over from its slot's last body */
#define PHYS_BODY_PLACED	4	/* put somewhere else since the last step */
#define PHYS_BODY_ASLEEP	8
#define PHYS_BODY_FAST		16	/* within a step only (physics_sweep.h) */
/* the upper half: the groups a body is in, and those it ignores. Two bodies pass through each other
 * if one ignores a group of the other */
#define PHYS_BODY_FILTER_SHIFT			16
#define PHYS_BODY_FILTER(groups, ignores)	((uint32_t)(groups) << 16 | (uint32_t)(ignores) << 24)

/* a body's bounds, grown by the contact margin */
typedef struct PhysBounds {
	float min[3];
	uint32_t movable;		/* PHYS_BOUNDS_*, and the body's filter: groups, ignored groups << 8 */
	float max[3];
} PhysBounds;

/* four floats or integers, in one register where there are such */
typedef float PhysF4 __attribute__((vector_size(16)));
typedef int32_t PhysI4 __attribute__((vector_size(16)));

/* four bodies' bounds: compared at once */
typedef struct PhysBounds4 {
	PhysF4 min[3], max[3];
	PhysI4 movable;
} PhysBounds4;

#define PHYS_BOUNDS_NONE	0	/* a free slot: overlaps nothing */
#define PHYS_BOUNDS_FIXED	0x10000	/* overlaps only movable bodies */
#define PHYS_BOUNDS_MOVABLE	0x20000

/* two bodies whose bounds overlap, a < b */
typedef struct PhysPair {
	uint16_t a, b;
} PhysPair;

/* a contact point: 32 bytes */
typedef struct PhysPoint {
	float position[3];		/* world, halfway between the surfaces */
	float separation;		/* negative: how deep they overlap */
	uint32_t id;			/* the features that touch: tells the point again in the next step */
	float normal_impulse;	/* of the last substep, carried over to the next step */
	float tangent_impulse[2];
} PhysPoint;

/* numbers of points found ahead of a fast body (physics_sweep.h): not reached so far, and reached */
#define PHYS_ID_AHEAD		0x7ffffff0u
#define PHYS_ID_REACHED		0x7ffffff1u

/* a pair's contact: 160 bytes */
typedef struct PhysManifold {
	uint16_t a, b;
	uint32_t count;			/* points, 0 to PHYS_POINTS_MAX */
	float friction;
	float restitution;
	float normal[3];		/* unit, from a to b */
	float hit;				/* how fast they met, if they did not touch the step before; else 0 */
	PhysPoint points[PHYS_POINTS_MAX];
} __attribute__((aligned(16))) PhysManifold;

/* two bodies that met: 32 bytes */
typedef struct PhysHit {
	uint16_t a, b;
	float speed;
	float position[3];
	float normal[3];		/* from a to b */
} PhysHit;

/* what a step takes besides the bodies */
typedef struct PhysStep {
	float gravity[3];
	float dt;
	float still_speed;		/* m/s, and the radians/s of turning: slower is still. 0: nothing sleeps */
	uint32_t wake;			/* everything: gravity is another */
	uint32_t touched;		/* the game removed or placed bodies since the last step */
	uint32_t pad;
} PhysStep;

#ifdef __cplusplus
#define PHYS_STATIC_ASSERT static_assert
#else
#define PHYS_STATIC_ASSERT _Static_assert
#endif
PHYS_STATIC_ASSERT(sizeof(PhysBody) == 128, "PhysBody is DMAed: keep its size");
PHYS_STATIC_ASSERT(sizeof(PhysPose) == 64 && __builtin_offsetof(PhysBody, size) == 64, "PhysPose is half a PhysBody");
PHYS_STATIC_ASSERT(sizeof(PhysBounds4) == 112, "keep the size stated");
PHYS_STATIC_ASSERT(sizeof(PhysPoint) == 32, "PhysPoint is DMAed: keep its size");
PHYS_STATIC_ASSERT(sizeof(PhysHit) == 32, "PhysHit is DMAed: keep its size");
PHYS_STATIC_ASSERT(sizeof(PhysManifold) == 160, "PhysManifold is DMAed: keep its size");

#ifdef __cplusplus
}
#endif

#endif
