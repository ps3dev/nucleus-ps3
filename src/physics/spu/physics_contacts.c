/* The contacts job: the contact points of its share of the pairs, ready for the solver
 * (physics/physics_jobs.h). */

#include <string.h>

#include "physics_dma.h"

#define TAG_OUT		(TAG + 1)	/* and the one after it */

/* the last step's contacts, read along with the pairs: both are in the same order */
typedef struct Old {
	uint64_t ea;
	uint32_t count;			/* in all */
	uint32_t first, held;	/* in items */
	uint32_t at;			/* the next to look at, from first */
	PhysManifold *items;
} Old;

static inline uint32_t key_of(const PhysManifold *m)
{
	return (uint32_t)m->a << 16 | m->b;
}

/* starts at the first contact not before key */
static void old_seek(Old *o, uint32_t key)
{
	uint32_t lo = 0, hi = o->count;

	while (lo < hi) {
		const uint32_t mid = (lo + hi) / 2;

		phys_get(o->items, o->ea + mid * sizeof(PhysManifold), 16, TAG);
		phys_wait(1u << TAG);
		if (key_of(o->items) < key)
			lo = mid + 1;
		else
			hi = mid;
	}
	o->first = lo;
	o->held = o->at = 0;
}

/* the contact of the pair key, not before the last one asked for; 0: none */
static const PhysManifold *old_find(Old *o, uint32_t key)
{
	for (;;) {
		while (o->at < o->held && key_of(&o->items[o->at]) < key)
			o->at++;
		if (o->at < o->held)
			return key_of(&o->items[o->at]) == key ? &o->items[o->at] : 0;
		o->first += o->held;
		o->at = 0;
		o->held = o->count - o->first < PHYS_OLD_CHUNK ? o->count - o->first : PHYS_OLD_CHUNK;
		if (!o->held)
			return 0;
		phys_get(o->items, o->ea + o->first * sizeof(PhysManifold), o->held * sizeof(PhysManifold), TAG);
		phys_wait(1u << TAG);
	}
}

/* what waits to be written */
typedef struct Out {
	PhysManifold *manifolds;		/* [2][PHYS_OUT_CHUNK] */
	PhysConstraint *constraints;
	uint32_t which;
	uint32_t held, next;			/* contacts; next: the index in main memory */
	uint32_t awake, next_awake;		/* constraints: held no more than the contacts */
} Out;

static void flush(const PhysFrame *f, Out *o)
{
	if (o->held)
		phys_put(o->manifolds + o->which * PHYS_OUT_CHUNK, f->manifolds_ea + o->next * sizeof(PhysManifold),
				 o->held * sizeof(PhysManifold), TAG_OUT + o->which);
	if (o->awake)
		phys_put(o->constraints + o->which * PHYS_OUT_CHUNK, f->constraints_ea + o->next_awake * sizeof(PhysConstraint),
				 o->awake * sizeof(PhysConstraint), TAG_OUT + o->which);
	o->next += o->held;
	o->next_awake += o->awake;
	o->held = o->awake = 0;
	o->which ^= 1;
	phys_wait(1u << (TAG_OUT + o->which));
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const PhysFrame *f = env->in;
	const PhysJob *p = MARS_JOB_USER_DATA(job);
	const uint32_t index = p->index, n = f->body_count;
	PhysBody *bodies = env->scratch;
	PhysManifold *manifolds = (PhysManifold *)(bodies + n);
	PhysResult last __attribute__((aligned(16)));
	Old old = { f->old_ea, 0, 0, 0, 0, manifolds };
	Out out = { manifolds + PHYS_OLD_CHUNK, (PhysConstraint *)(manifolds + PHYS_OLD_CHUNK + 2 * PHYS_OUT_CHUNK), 0, 0, 0, 0, 0 };
	PhysPair *pairs = (PhysPair *)(out.constraints + 2 * PHYS_OUT_CHUNK);
	PhysCount counts[PHYS_JOBS_MAX] __attribute__((aligned(16)));
	PhysCount count __attribute__((aligned(16))) = { 0, 0, 0, 0 };
	const PhysSoft soft = phys_soft(&f->step);
	PhysSolverBody sa, sb;
	uint32_t i, k, total = 0, first, end, base = 0, last_a = ~0u;
	int sought = 0;
	PHYS_START();

	memset(&sa, 0, sizeof(sa));	/* the first pair fills it */
	phys_get(&last, f->old_result_ea, sizeof(last), TAG);
	phys_get(counts, f->pair_counts_ea, f->pair_jobs * sizeof(PhysCount), TAG);
	for (i = 0; i < n; i += PHYS_BODY_CHUNK)
		phys_get(bodies + i, f->bodies_ea + i * sizeof(PhysBody),
				 (n - i < PHYS_BODY_CHUNK ? n - i : PHYS_BODY_CHUNK) * sizeof(PhysBody), TAG);
	phys_wait(1u << TAG);
	old.count = last.contacts;
	for (i = 0; i < f->pair_jobs; i++)
		total += counts[i].count;
	if (total > f->max_pairs)
		total = f->max_pairs;
	first = total * index / f->contact_jobs;
	end = total * (index + 1) / f->contact_jobs;
	count.first = out.next = out.next_awake = first;

	/* the lists one after the other are all the pairs, in order: [first, end) of them are ours */
	for (i = 0; i < f->pair_jobs && base < end; base += counts[i++].count) {
		uint32_t at = first > base ? first - base : 0;
		const uint32_t stop = counts[i].count < end - base ? counts[i].count : end - base;

		while (at < stop) {
			const uint32_t skip = at % 4, some = stop - at < PHYS_PAIRS_CHUNK ? stop - at : PHYS_PAIRS_CHUNK;

			phys_get(pairs, f->pairs_ea + ((uint64_t)i * f->max_pairs + at - skip) * sizeof(PhysPair),
					 ((skip + some) * sizeof(PhysPair) + 15) & ~15u, TAG);
			phys_wait(1u << TAG);
			for (k = skip; k < skip + some; k++) {
				const uint16_t a = pairs[k].a, b = pairs[k].b;
				const uint32_t key = (uint32_t)a << 16 | b;
				const PhysManifold *last_one;
				PhysManifold *m = &out.manifolds[out.which * PHYS_OUT_CHUNK + out.held];

				if (!sought) {
					old_seek(&old, key);
					sought = 1;
				}
				last_one = phys_carry(&bodies[a], &bodies[b], old_find(&old, key));
				if (phys_pair_asleep(&bodies[a], &bodies[b])) {
					phys_keep(last_one, m);
					if (!m->count)
						continue;
				} else {
					phys_collide(&bodies[a], &bodies[b], a, b, last_one, 0, m);
					if (!m->count)
						continue;
					if (a != last_a)
						phys_solver_body(&bodies[a], &f->step, &sa);
					last_a = a;
					phys_solver_body(&bodies[b], &f->step, &sb);
					phys_constraint(m, out.next + out.held, &sa, &sb, pf4_load(bodies[a].position), pf4_load(bodies[b].position), &soft,
									&out.constraints[out.which * PHYS_OUT_CHUNK + out.awake++]);
					count.awake++;
				}
				count.count++;
				if (++out.held == PHYS_OUT_CHUNK)
					flush(f, &out);
			}
			at += some;
		}
	}
	flush(f, &out);
	count.ticks = PHYS_TICKS();
	phys_put(&count, f->contact_counts_ea + index * sizeof(PhysCount), sizeof(count), TAG);
	phys_wait(1u << TAG | 3u << TAG_OUT);
}
