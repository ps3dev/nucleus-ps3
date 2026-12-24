/* The solve job: solves the contacts and moves the bodies (physics/physics_jobs.h). Every body
 * stays in local memory; the contacts, grouped by four, stream through once a pass. */

#include <stddef.h>

#include "physics_dma.h"

typedef struct Solve {
	const PhysFrame *f;
	PhysCount runs[PHYS_JOBS_MAX] __attribute__((aligned(16)));	/* the contacts jobs' */
	PhysSolverBody *bodies;
	PhysConstraint *constraints;	/* [PHYS_SOLVE_BUFFERS][PHYS_SOLVE_CHUNK] */
	PhysManifold *manifolds;		/* the same: only to store */
	PhysHit *hits;
	uint32_t batches;
	uint32_t contacts;				/* put so far, without gaps */
	uint32_t hit_count;
	float h;
} Solve;

enum { PASS_WARM, PASS_PUSH, PASS_RELAX, PASS_BOUNCE };

/* the next up to PHYS_SOLVE_CHUNK contacts: all, or the awake ones' constraints, after place
 * (run, at): how many, 0 at the end */
static uint32_t next_chunk(const Solve *s, int contacts, uint32_t *run, uint32_t *at, uint32_t *index)
{
	uint32_t n;

#define LENGTH(r) (contacts ? s->runs[r].count : s->runs[r].awake)
	while (*run < s->f->contact_jobs && *at == LENGTH(*run)) {
		(*run)++;
		*at = 0;
	}
	if (*run == s->f->contact_jobs)
		return 0;
	n = LENGTH(*run) - *at;
#undef LENGTH
	if (n > PHYS_SOLVE_CHUNK)
		n = PHYS_SOLVE_CHUNK;
	*index = s->runs[*run].first + *at;
	*at += n;
	return n;
}

#define CHUNK_BATCHES	(PHYS_SOLVE_CHUNK / 4)

/* the constraints into batches, in their place in main memory: a batch is as large as the four at
 * least that were read for it, so it never goes over what is still to be read */
static void group(Solve *s)
{
	PhysBatch *out = (PhysBatch *)(s->constraints + 2 * PHYS_SOLVE_CHUNK), *open = (PhysBatch *)s->manifolds;
	uint32_t run = 0, at = 0, index = 0, buffer = 0, i, more = 1;
	uint32_t n = next_chunk(s, 0, &run, &at, &index);
	PhysWindow w;

#define PLACE		(s->batches % CHUNK_BATCHES)
#define FILLED()																		\
	do {																				\
		const uint32_t half = PLACE / 2;												\
																						\
		if (++s->batches % 2 == 0) {													\
			phys_put(out + half * 2, s->f->constraints_ea + (s->batches - 2) * sizeof(PhysBatch), 2 * sizeof(PhysBatch),	\
					 TAG + 2 + half);													\
			phys_wait(1u << (TAG + 2 + (half ^ 1)));									\
		}																				\
	} while (0)
	phys_window_start(&w, open, (uint16_t *)(open + PHYS_WINDOW + 1), s->f->body_count);
	if (n)
		phys_get(s->constraints, s->f->constraints_ea + index * sizeof(PhysConstraint), n * sizeof(PhysConstraint), TAG);
	while (n) {
		const PhysConstraint *c = s->constraints + buffer * PHYS_SOLVE_CHUNK;
		const uint32_t next = next_chunk(s, 0, &run, &at, &index);

		if (next)
			phys_get(s->constraints + (buffer ^ 1) * PHYS_SOLVE_CHUNK, s->f->constraints_ea + index * sizeof(PhysConstraint),
					 next * sizeof(PhysConstraint), TAG + (buffer ^ 1));
		phys_wait(1u << (TAG + buffer));
		for (i = 0; i < n; i++)
			if (phys_window_add(&w, &c[i], s->bodies, &out[PLACE]))
				FILLED();
		buffer ^= 1;
		n = next;
	}
	while (more) {
		more = phys_window_end(&w, &out[PLACE]);
		if (more)
			FILLED();
	}
	if (s->batches % 2)
		phys_put(out + PLACE - 1, s->f->constraints_ea + (s->batches - 1) * sizeof(PhysBatch), sizeof(PhysBatch), TAG);
	phys_wait(15u << TAG);
#undef FILLED
#undef PLACE
}

static uint32_t load(const Solve *s, uint32_t buffer, uint32_t first)
{
	const uint32_t n = s->batches - first < CHUNK_BATCHES ? s->batches - first : CHUNK_BATCHES;

	/* after the buffer's put: same tag, in order */
	if (n)
		phys_get(s->constraints + buffer * PHYS_SOLVE_CHUNK, s->f->constraints_ea + first * sizeof(PhysBatch),
				 n * sizeof(PhysBatch), TAG + buffer);
	return n;
}

/* the impulses into their contacts, for the next step */
static void put_impulses(const Solve *s, PhysBatch *b, uint32_t n, uint32_t tag)
{
	uint32_t i, k;

	for (; n; n--, b++) {
		phys_batch_finish(b);
		for (i = 0; i < 4; i++) {
			const uint32_t contact = phys_batch_contact(b, i);
			uint64_t ea = s->f->manifolds_ea + (contact >> 3) * sizeof(PhysManifold) + offsetof(PhysManifold, points[0].id);

			for (k = 0; k < (contact & 7); k++, ea += sizeof(PhysPoint))
				mfc_put((void *)phys_batch_impulse(b, i, k), ea, sizeof(PhysF4), tag, 0, 0);
		}
	}
}

/* one pass over all batches, the next chunk loading while one is worked on */
static void run_pass(Solve *s, int pass)
{
	uint32_t first = 0, buffer = 0, n = load(s, 0, 0);

	while (n) {
		const uint32_t ahead = (buffer + 1) % PHYS_SOLVE_BUFFERS, next = load(s, ahead, first + n);
		PhysBatch *b = (PhysBatch *)(s->constraints + buffer * PHYS_SOLVE_CHUNK);

		phys_wait(1u << (TAG + buffer));
		switch (pass) {
		case PASS_WARM:
			phys_warm_start_batches(b, n, s->bodies);
			break;
		case PASS_PUSH:
		case PASS_RELAX:
			phys_solve_batches(b, n, s->bodies, s->h, pass == PASS_PUSH);
			phys_put(b, s->f->constraints_ea + first * sizeof(PhysBatch), n * sizeof(PhysBatch), TAG + buffer);
			break;
		default:
			phys_bounce_batches(b, n, s->bodies);
			put_impulses(s, b, n, TAG + buffer);
			break;
		}
		buffer = ahead;
		first += n;
		n = next;
	}
	phys_wait(((1u << PHYS_SOLVE_BUFFERS) - 1) << TAG);
}

/* closes the gaps between the contacts, and finds the hits */
static void close_gaps(Solve *s)
{
	uint32_t run = 0, at = 0, index = 0, i, n;

	while ((n = next_chunk(s, 1, &run, &at, &index)) != 0) {
		PhysManifold *m = s->manifolds;

		phys_get(m, s->f->manifolds_ea + index * sizeof(PhysManifold), n * sizeof(PhysManifold), TAG);
		phys_wait(1u << TAG);
		for (i = 0; i < n; i++)
			if (s->hit_count < PHYS_HITS_MAX && phys_hit(&m[i], s->f->hit_speed, &s->hits[s->hit_count]))
				s->hit_count++;
		/* never past what was read already */
		phys_put(m, s->f->manifolds_ea + s->contacts * sizeof(PhysManifold), n * sizeof(PhysManifold), TAG);
		s->contacts += n;
	}
	phys_wait(1u << TAG);
}

/* a body's first part */
static inline void copy_pose(const PhysBody *from, PhysPose *to)
{
	const PhysF4Memory *f = (const PhysF4Memory *)from;
	PhysF4Memory *t = (PhysF4Memory *)to;

	t[0] = f[0];
	t[1] = f[1];
	t[2] = f[2];
	t[3] = f[3];
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const PhysFrame *f = env->in;
	const uint32_t n = f->body_count;
	Solve s;
	PhysBody *chunk;
	PhysPose *poses;
	PhysResult result __attribute__((aligned(16)));
	const PhysF4 gravity = phys_gravity(&f->step);
	uint32_t i, k, found = 0, asleep = 0;
	PHYS_START();

	(void)job;
	s.f = f;
	s.bodies = env->scratch;
	s.constraints = (PhysConstraint *)(s.bodies + n);
	s.manifolds = (PhysManifold *)(s.constraints + PHYS_SOLVE_BUFFERS * PHYS_SOLVE_CHUNK);
	chunk = (PhysBody *)(s.manifolds + PHYS_SOLVE_BUFFERS * PHYS_SOLVE_CHUNK);
	poses = (PhysPose *)(chunk + PHYS_BODY_CHUNK);
	s.hits = (PhysHit *)(poses + PHYS_BODY_CHUNK);
	s.batches = s.contacts = s.hit_count = 0;
	s.h = f->step.dt / PHYS_SUBSTEPS;

	/* how many pairs there were, then the contacts' runs */
	phys_get(s.runs, f->pair_counts_ea, f->pair_jobs * sizeof(PhysCount), TAG);
	phys_wait(1u << TAG);
	for (i = 0; i < f->pair_jobs; i++)
		found += s.runs[i].count;
	phys_get(s.runs, f->contact_counts_ea, f->contact_jobs * sizeof(PhysCount), TAG);

	for (i = 0; i < n; i += PHYS_BODY_CHUNK) {
		const uint32_t some = n - i < PHYS_BODY_CHUNK ? n - i : PHYS_BODY_CHUNK;

		phys_get(chunk, f->bodies_ea + i * sizeof(PhysBody), some * sizeof(PhysBody), TAG);
		phys_wait(1u << TAG);
		for (k = 0; k < some; k++)
			phys_solver_body(&chunk[k], &f->step, &s.bodies[i + k]);
	}
	phys_wait(1u << TAG);
	group(&s);

	for (k = 0; k < PHYS_SUBSTEPS; k++) {
		for (i = 0; i < n; i++)
			phys_begin_substep(&s.bodies[i], gravity);
		run_pass(&s, PASS_WARM);
		run_pass(&s, PASS_PUSH);
		for (i = 0; i < n; i++)
			phys_end_substep(&s.bodies[i], s.h);
		run_pass(&s, PASS_RELAX);
	}
	run_pass(&s, PASS_BOUNCE);
	close_gaps(&s);

	for (i = 0; i < n; i += PHYS_BODY_CHUNK) {
		const uint32_t some = n - i < PHYS_BODY_CHUNK ? n - i : PHYS_BODY_CHUNK;

		phys_get(chunk, f->bodies_ea + i * sizeof(PhysBody), some * sizeof(PhysBody), TAG);
		phys_wait(1u << TAG);
		for (k = 0; k < some; k++) {
			if (chunk[k].flags & PHYS_BODY_ACTIVE)
				phys_store_body(&s.bodies[i + k], &f->step, &chunk[k]);
			asleep += (chunk[k].flags & PHYS_BODY_ASLEEP) != 0;
			copy_pose(&chunk[k], &poses[k]);
		}
		phys_put(poses, f->poses_ea + i * sizeof(PhysPose), some * sizeof(PhysPose), TAG);
		phys_put(chunk, f->bodies_ea + i * sizeof(PhysBody), some * sizeof(PhysBody), TAG);
	}
	if (s.hit_count)
		phys_put(s.hits, f->hits_ea, s.hit_count * sizeof(PhysHit), TAG);
	result.pairs = found < f->max_pairs ? found : f->max_pairs;
	result.dropped = found - result.pairs;
	result.contacts = s.contacts;
	result.hits = s.hit_count;
	result.ticks = PHYS_TICKS();
	result.asleep = asleep;
	result.pad[0] = result.pad[1] = 0;
	phys_put(&result, f->result_ea, sizeof(result), TAG);
	phys_wait(1u << TAG);
}
