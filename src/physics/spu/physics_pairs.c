/* The pairs job: its share of the pairs of bodies whose bounds overlap (physics/physics_jobs.h). */

#include <string.h>

#include "physics_dma.h"

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const PhysFrame *f = env->in;
	const PhysJob *p = MARS_JOB_USER_DATA(job);
	const uint32_t index = p->index, n = f->body_count;
	const uint64_t list_ea = f->pairs_ea + (uint64_t)index * f->max_pairs * sizeof(PhysPair);
	PhysBounds4 *bounds = env->scratch;
	PhysBody *bodies = (PhysBody *)(bounds + PHYS_BOUNDS4(n));
	PhysPair *out = (PhysPair *)(bodies + 2 * PHYS_BODY_CHUNK);
	PhysCount count __attribute__((aligned(16))) = { 0, 0, 0, 0 };
	uint32_t i, k, held = 0, written = 0;
	PHYS_START();

	/* two buffers: one loads while the other is worked on */
	for (i = 0; i < n; i += PHYS_BODY_CHUNK) {
		const uint32_t which = i / PHYS_BODY_CHUNK % 2, next = i + PHYS_BODY_CHUNK;
		PhysBody *b = bodies + which * PHYS_BODY_CHUNK;

		if (i == 0)
			phys_get(bodies, f->bodies_ea, (n < PHYS_BODY_CHUNK ? n : PHYS_BODY_CHUNK) * sizeof(PhysBody), TAG);
		if (next < n)
			phys_get(bodies + (1 - which) * PHYS_BODY_CHUNK, f->bodies_ea + next * sizeof(PhysBody),
					 (n - next < PHYS_BODY_CHUNK ? n - next : PHYS_BODY_CHUNK) * sizeof(PhysBody), TAG + 1 - which);
		phys_wait(1u << (TAG + which));
		for (k = i; k < n && k < next; k++) {
			PhysBounds one;

			phys_bounds_ahead(&b[k - i], f->step.dt, &one);
			phys_bounds_put(bounds, k, &one);
		}
	}

	const uint32_t end = phys_first_row(n, index + 1, f->pair_jobs);

	for (i = phys_first_row(n, index, f->pair_jobs); i < end; i++) {
		/* a row has fewer than PHYS_BODIES_MAX: there is always room for one more */
		const uint32_t found = phys_find_pairs(bounds, n, i, 1, out + held, PHYS_BODIES_MAX);

		held += found;
		count.count += found;
		if (held >= PHYS_PAIRS_FLUSH) {
			const uint32_t room = f->max_pairs - written, some = room < PHYS_PAIRS_FLUSH ? room : PHYS_PAIRS_FLUSH;

			if (some) {
				phys_put(out, list_ea + written * sizeof(PhysPair), some * sizeof(PhysPair), TAG);
				phys_wait(1u << TAG);
			}
			written += some;
			held -= PHYS_PAIRS_FLUSH;
			memmove(out, out + PHYS_PAIRS_FLUSH, held * sizeof(PhysPair));
		}
	}
	if (held > f->max_pairs - written)
		held = f->max_pairs - written;
	if (held)
		phys_put(out, list_ea + written * sizeof(PhysPair), (held * sizeof(PhysPair) + 15) & ~15u, TAG);
	count.ticks = PHYS_TICKS();
	phys_put(&count, f->pair_counts_ea + index * sizeof(PhysCount), sizeof(count), TAG);
	phys_wait(1u << TAG);
}
