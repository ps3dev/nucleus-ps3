/* The sleep job: which bodies sleep in this step (physics/physics_sleep.h, physics_jobs.h). */

#include "physics_dma.h"

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const PhysFrame *f = env->in;
	const uint32_t n = f->body_count;
	PhysBody *bodies = env->scratch;
	PhysManifold *old = (PhysManifold *)(bodies + 2 * PHYS_BODY_CHUNK);
	PhysPair *pairs = (PhysPair *)(old + PHYS_OLD_CHUNK);
	PhysGroups g;
	PhysCount counts[PHYS_JOBS_MAX] __attribute__((aligned(16)));
	PhysResult last __attribute__((aligned(16)));
	PhysCount count __attribute__((aligned(16))) = { 0, 0, 0, 0 };
	uint32_t i, k, left = f->max_pairs;
	PHYS_START();

	(void)job;
	g.parent = (uint16_t *)(pairs + PHYS_PAIRS_CHUNK);
	g.state = (uint8_t *)(g.parent + n);
	phys_get(counts, f->pair_counts_ea, f->pair_jobs * sizeof(PhysCount), TAG + 2);
	phys_get(&last, f->old_result_ea, sizeof(last), TAG + 2);

	/* two buffers: one loads while the other is worked on */
	for (i = 0; i < n; i += PHYS_BODY_CHUNK) {
		const uint32_t which = i / PHYS_BODY_CHUNK % 2, next = i + PHYS_BODY_CHUNK;
		const PhysBody *b = bodies + which * PHYS_BODY_CHUNK;

		if (i == 0)
			phys_get(bodies, f->bodies_ea, (n < PHYS_BODY_CHUNK ? n : PHYS_BODY_CHUNK) * sizeof(PhysBody), TAG);
		if (next < n)
			phys_get(bodies + (1 - which) * PHYS_BODY_CHUNK, f->bodies_ea + next * sizeof(PhysBody),
					 (n - next < PHYS_BODY_CHUNK ? n - next : PHYS_BODY_CHUNK) * sizeof(PhysBody), TAG + 1 - which);
		phys_wait(1u << (TAG + which));
		for (k = i; k < n && k < next; k++)
			phys_group_body(&b[k - i], k, &f->step, &g);
	}

	phys_wait(1u << (TAG + 2));
	for (i = 0; i < f->pair_jobs; i++) {
		const uint32_t all = counts[i].count < left ? counts[i].count : left;

		for (k = 0; k < all; k += PHYS_PAIRS_CHUNK) {
			const uint32_t some = all - k < PHYS_PAIRS_CHUNK ? all - k : PHYS_PAIRS_CHUNK;

			phys_get(pairs, f->pairs_ea + ((uint64_t)i * f->max_pairs + k) * sizeof(PhysPair),
					 (some * sizeof(PhysPair) + 15) & ~15u, TAG);
			phys_wait(1u << TAG);
			phys_group_pairs(&g, pairs, some);
		}
		left -= all;
	}
	if (f->step.touched)
		for (i = 0; i < last.contacts; i += PHYS_OLD_CHUNK) {
			const uint32_t some = last.contacts - i < PHYS_OLD_CHUNK ? last.contacts - i : PHYS_OLD_CHUNK;

			phys_get(old, f->old_ea + i * sizeof(PhysManifold), some * sizeof(PhysManifold), TAG);
			phys_wait(1u << TAG);
			phys_group_touched(&g, n, old, some);
		}
	phys_group_close(&g, n);

	for (i = 0; i < n; i += PHYS_BODY_CHUNK) {
		const uint32_t some = n - i < PHYS_BODY_CHUNK ? n - i : PHYS_BODY_CHUNK;
		int changed = 0;

		phys_get(bodies, f->bodies_ea + i * sizeof(PhysBody), some * sizeof(PhysBody), TAG);
		phys_wait(1u << TAG);
		for (k = 0; k < some; k++)
			changed |= phys_group_apply(&g, i + k, &bodies[k]);
		if (changed)
			phys_put(bodies, f->bodies_ea + i * sizeof(PhysBody), some * sizeof(PhysBody), TAG);
	}
	count.ticks = PHYS_TICKS();
	phys_put(&count, f->sleep_count_ea, sizeof(count), TAG);
	phys_wait(1u << TAG);
}
