/* The contacts job: the contact points of its share of the pairs, ready for the solver
 * (physics/physics_jobs.h). */

#include <string.h>

#include "physics_dma.h"

#define TAG_OUT		(TAG + 1)	/* and the one after it */
#define TAG_GROUND	(TAG + 3)	/* one a slot */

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

/* The heights under the bodies of the pairs to come, which are looked for ahead: with the ground's
 * pairs in a row, as they mostly are, those of a few are on their way while one is worked on. */
typedef struct Grounds {
	float *heights;					/* [PHYS_GROUND_SLOTS][PHYS_GROUND_BYTES] */
	PhysGround g[PHYS_GROUND_SLOTS];
	uint32_t asked, used;			/* in all: slots go round */
	uint32_t next;					/* the pair to look at next */
} Grounds;

static void ground_get(const PhysBody *field, const PhysBody *b, PhysGround *g, float *to, uint32_t tag)
{
	const uint32_t row = field->points & 0xffff;
	uint64_t from;
	int32_t i, k;

	g->at = 0;
	if (!phys_ground_under(field, b, g))
		return;
	from = field->heights + ((uint64_t)g->iz * row + g->ix) * sizeof(float);
	if (g->step == 1) {
		/* a row begins anywhere in 16 bytes, here as there: as the rows' length moves it on */
		const uint32_t in = (uint32_t)from & 15, pitch = PHYS_GROUND_PITCH - 3 + (row & 3);

		for (k = 0; k < g->nz; k++) {
			const uint64_t ea = from + (uint64_t)k * row * sizeof(float);
			const uint32_t skip = (uint32_t)ea & 15;

			phys_get((uint8_t *)to + in + k * pitch * sizeof(float) - skip, ea - skip,
					 (skip + g->nx * sizeof(float) + 15) & ~15u, tag);
		}
		g->at = to + in / sizeof(float);
		g->pitch = pitch;
	} else {
		/* a large body: point by point. Seldom */
		float some[PHYS_GROUND_SIDE][4] __attribute__((aligned(16)));

		for (k = 0; k < g->nz; k++) {
			const uint64_t ea = from + (uint64_t)k * g->step * row * sizeof(float);

			for (i = 0; i < g->nx; i++)
				phys_get(some[i], (ea + i * g->step * sizeof(float)) & ~15ull, 16, tag);
			phys_wait(1u << tag);
			for (i = 0; i < g->nx; i++)
				to[k * PHYS_GROUND_SIDE + i] = some[i][(ea + i * g->step * sizeof(float)) / sizeof(float) & 3];
		}
		g->at = to;
		g->pitch = PHYS_GROUND_SIDE;
	}
	g->stride = 1;
}

/* asks for those of the pairs up to end, as many as there is room for */
static PHYS_APART void ground_ahead(Grounds *o, const PhysBody *bodies, const PhysPair *pairs, uint32_t end)
{
	for (; o->next < end && o->asked - o->used < PHYS_GROUND_SLOTS; o->next++) {
		const PhysBody *a = &bodies[pairs[o->next].a], *b = &bodies[pairs[o->next].b];
		const int which = phys_ground_which(a, b);

		if (which >= 0 && !phys_pair_asleep(a, b)) {
			const uint32_t slot = o->asked++ % PHYS_GROUND_SLOTS;

			ground_get(which ? b : a, which ? a : b, &o->g[slot], o->heights + slot * (PHYS_GROUND_BYTES / sizeof(float)),
					   TAG_GROUND + slot);
		}
	}
}

/* what was asked for first, once it is there; 0: no ground under that body */
static const PhysGround *ground_take(const Grounds *o)
{
	const uint32_t slot = o->used % PHYS_GROUND_SLOTS;

	phys_wait(1u << (TAG_GROUND + slot));
	return o->g[slot].at ? &o->g[slot] : 0;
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
	Grounds grounds = { (float *)(pairs + PHYS_PAIRS_CHUNK + 4), { { 0 } }, 0, 0, 0 };
	PhysCount counts[PHYS_JOBS_MAX] __attribute__((aligned(16)));
	PhysCount count __attribute__((aligned(16))) = { 0, 0, 0, 0 };
	const PhysSoft soft = phys_soft(&f->step);
	PhysSolverBody sa, sb;
	PhysSweep sweep;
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
	for (i = 0; i < n; i++)
		phys_mark_fast(&bodies[i], f->step.dt);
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
			grounds.next = skip;
			for (k = skip; k < skip + some; k++) {
				const uint16_t a = pairs[k].a, b = pairs[k].b;
				const uint32_t key = (uint32_t)a << 16 | b;
				const PhysManifold *last_one;
				PhysManifold *m = &out.manifolds[out.which * PHYS_OUT_CHUNK + out.held];
				const PhysBody *at_a = &bodies[a], *at_b = &bodies[b];		/* where they touch */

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
					const PhysGround *ground = 0;
					const int with_ground = bodies[a].shape == PHYS_GROUND || bodies[b].shape == PHYS_GROUND;

					if (__builtin_expect(with_ground, 0)) {
						ground_ahead(&grounds, bodies, pairs, skip + some);
						ground = ground_take(&grounds);
					}
					const uint32_t fast = (bodies[a].flags | bodies[b].flags) & PHYS_BODY_FAST;

					sweep.tries = 0;
					for (;;) {
						phys_collide(at_a, at_b, a, b, last_one, ground, m);
						if (__builtin_expect(!fast, 1) || !phys_sweep(&sweep, at_a, at_b, f->step.dt, m))
							break;
						at_a = &sweep.a;
						at_b = &sweep.b;
					}
					grounds.used += with_ground;
					if (!m->count)
						continue;
					if (a != last_a)
						phys_solver_body(&bodies[a], &f->step, &sa);
					last_a = a;
					phys_solver_body(&bodies[b], &f->step, &sb);
					phys_constraint(m, out.next + out.held, &sa, &sb, pf4_load(at_a->position), pf4_load(at_b->position),
									phys_rolling(at_a, at_b), &soft, &out.constraints[out.which * PHYS_OUT_CHUNK + out.awake++]);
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
