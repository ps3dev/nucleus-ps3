/* The changes job: makes the game's changes to the bodies before a step (physics/physics_jobs.h). */

#include "physics_dma.h"

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const PhysFrame *f = env->in;
	const uint32_t n = f->change_bodies;
	PhysBody *bodies = env->scratch;
	PhysChange *changes = (PhysChange *)(bodies + n);
	uint32_t i, k;

	(void)job;
	for (i = 0; i < n; i += PHYS_BODY_CHUNK)
		phys_get(bodies + i, f->bodies_ea + i * sizeof(PhysBody),
				 (n - i < PHYS_BODY_CHUNK ? n - i : PHYS_BODY_CHUNK) * sizeof(PhysBody), TAG);
	for (i = 0; i < f->change_count; i += PHYS_CHANGE_CHUNK) {
		const uint32_t some = f->change_count - i < PHYS_CHANGE_CHUNK ? f->change_count - i : PHYS_CHANGE_CHUNK;

		phys_get(changes, f->changes_ea + i * sizeof(PhysChange), some * sizeof(PhysChange), TAG);
		phys_wait(1u << TAG);
		for (k = 0; k < some; k++) {
			PhysBody *b = &bodies[changes[k].index];

			if (changes[k].change == PHYS_ADD) {
				phys_get(b, f->added_ea + changes[k].index * sizeof(PhysBody), sizeof(PhysBody), TAG);
				phys_wait(1u << TAG);
			} else {
				phys_change(b, &changes[k]);
			}
		}
	}
	for (i = 0; i < n; i += PHYS_BODY_CHUNK)
		phys_put(bodies + i, f->bodies_ea + i * sizeof(PhysBody),
				 (n - i < PHYS_BODY_CHUNK ? n - i : PHYS_BODY_CHUNK) * sizeof(PhysBody), TAG);
	phys_wait(1u << TAG);
}
