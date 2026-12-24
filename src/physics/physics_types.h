#ifndef NUCLEUS_PHYSICS_TYPES_H
#define NUCLEUS_PHYSICS_TYPES_H

/*
 * The physics core's data, shared by the PPU, the SPU jobs and the tests on the PC. Plain C.
 *
 * A step (physics_step.h) has three phases: find the pairs of bodies whose bounds overlap
 * (physics_pairs.h), find each pair's contact points (physics_contacts.h), solve the velocities
 * and move the bodies (physics_solve.h). Units: metres, kilograms, seconds, radians.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PHYS_SPHERE		0	/* size[0]: radius */
#define PHYS_BOX		1	/* size: half extents */
#define PHYS_PLANE		2	/* size: unit normal, size_w: offset; solid where normal . p < offset. Fixed */

#define PHYS_POINTS_MAX	4
#define PHYS_SUBSTEPS	4
/* points closer than this become contacts before they touch */
#define PHYS_MARGIN		0.02f

/* 128 bytes. inv_mass 0: nothing moves it but its own velocity */
typedef struct PhysBody {
	float position[3];
	float inv_mass;
	float rotation[4];		/* unit quaternion, x y z w */
	float velocity[3];
	float friction;
	float angular[3];		/* angular velocity, world axes */
	float restitution;
	float size[3];
	float size_w;
	float inv_inertia[3];	/* about the body's own axes */
	uint32_t shape;			/* PHYS_SPHERE, ... */
	float linear_damping;	/* fraction of the velocity lost per second, for small values */
	float angular_damping;
	float gravity_scale;
	uint32_t flags;			/* PHYS_BODY_* */
	uint32_t pad[4];
} __attribute__((aligned(16))) PhysBody;

/* the first half of a PhysBody: what a step changes, and the PPU reads */
typedef struct PhysPose {
	float position[3];
	float inv_mass;
	float rotation[4];
	float velocity[3];
	float friction;
	float angular[3];
	float restitution;
} __attribute__((aligned(16))) PhysPose;

#define PHYS_BODY_ACTIVE	1	/* else the slot is free */
#define PHYS_BODY_FRESH		2	/* added since the last step: takes nothing over from its slot's last body */

/* a body's bounds, grown by the contact margin: 32 bytes */
typedef struct PhysBounds {
	float min[3];
	uint32_t movable;		/* PHYS_BOUNDS_* */
	float max[3];
	uint32_t pad;
} __attribute__((aligned(16))) PhysBounds;

#define PHYS_BOUNDS_NONE	0	/* a free slot: overlaps nothing */
#define PHYS_BOUNDS_FIXED	1	/* overlaps only movable bodies */
#define PHYS_BOUNDS_MOVABLE	2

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
} PhysStep;

#ifdef __cplusplus
#define PHYS_STATIC_ASSERT static_assert
#else
#define PHYS_STATIC_ASSERT _Static_assert
#endif
PHYS_STATIC_ASSERT(sizeof(PhysBody) == 128, "PhysBody is DMAed: keep its size");
PHYS_STATIC_ASSERT(sizeof(PhysPose) == 64 && __builtin_offsetof(PhysBody, size) == 64, "PhysPose is half a PhysBody");
PHYS_STATIC_ASSERT(sizeof(PhysBounds) == 32, "PhysBounds is DMAed: keep its size");
PHYS_STATIC_ASSERT(sizeof(PhysPoint) == 32, "PhysPoint is DMAed: keep its size");
PHYS_STATIC_ASSERT(sizeof(PhysHit) == 32, "PhysHit is DMAed: keep its size");
PHYS_STATIC_ASSERT(sizeof(PhysManifold) == 160, "PhysManifold is DMAed: keep its size");

#ifdef __cplusplus
}
#endif

#endif
