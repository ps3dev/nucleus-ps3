/* The solve job: solves the contacts and moves the bodies (physics/physics_jobs.h). Every body
 * stays in local memory; the contacts stream through, once a pass. */

#include <string.h>

#include "physics_dma.h"

typedef struct Solve {
	const PhysFrame *f;
	PhysCount runs[PHYS_JOBS_MAX] __attribute__((aligned(16)));	/* the contacts jobs' */
	PhysSolverBody *bodies;
	PhysConstraint *constraints;	/* [PHYS_SOLVE_BUFFERS][PHYS_SOLVE_CHUNK] */
	PhysManifold *manifolds;		/* the same: only to store */
	PhysHit *hits;
	uint32_t contacts;				/* put so far, by the last pass */
	uint32_t hit_count;
	float h;
} Solve;

enum { PASS_WARM, PASS_PUSH, PASS_RELAX, PASS_BOUNCE };

/* the next up to PHYS_SOLVE_CHUNK constraints, or contacts (all, asleep too), after place (run, at):
 * how many, 0 at the end */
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

static void load(const Solve *s, uint32_t buffer, uint32_t index, uint32_t n)
{
	/* after the buffer's put: same tag, in order */
	phys_get(s->constraints + buffer * PHYS_SOLVE_CHUNK, s->f->constraints_ea + index * sizeof(PhysConstraint),
			 n * sizeof(PhysConstraint), TAG + buffer);
}

/* one pass over all constraints, the next chunk loading while one is worked on */
static void run_pass(Solve *s, int pass)
{
	uint32_t run = 0, at = 0, index = 0, next_index = 0, buffer = 0;
	uint32_t n = next_chunk(s, 0, &run, &at, &index);

	if (n)
		load(s, 0, index, n);
	while (n) {
		const uint32_t ahead = (buffer + 1) % PHYS_SOLVE_BUFFERS, next = next_chunk(s, 0, &run, &at, &next_index);
		PhysConstraint *c = s->constraints + buffer * PHYS_SOLVE_CHUNK;

		if (next)
			load(s, ahead, next_index, next);
		phys_wait(1u << (TAG + buffer));
		switch (pass) {
		case PASS_WARM:
			phys_warm_start(c, n, s->bodies);
			break;
		case PASS_PUSH:
		case PASS_RELAX:
			phys_solve(c, n, s->bodies, s->h, pass == PASS_PUSH);
			break;
		default:
			phys_bounce(c, n, s->bodies);
			break;
		}
		if (pass != PASS_WARM)
			phys_put(c, s->f->constraints_ea + index * sizeof(PhysConstraint), n * sizeof(PhysConstraint), TAG + buffer);
		buffer = ahead;
		index = next_index;
		n = next;
	}
	phys_wait(((1u << PHYS_SOLVE_BUFFERS) - 1) << TAG);
}

/* the impulses into the contacts, which lie without gaps after it; and the hits */
static void store(Solve *s)
{
	uint32_t run = 0, at = 0, index = 0, i;
	uint32_t c_run = 0, c_at = 0, c_index = 0, c_n = 0, c_i = 0;	/* the constraints held in the first buffer */
	uint32_t n;

	while ((n = next_chunk(s, 1, &run, &at, &index)) != 0) {
		PhysManifold *m = s->manifolds;

		phys_get(m, s->f->manifolds_ea + index * sizeof(PhysManifold), n * sizeof(PhysManifold), TAG);
		phys_wait(1u << TAG);
		for (i = 0; i < n; i++) {
			if (c_i == c_n) {
				c_n = next_chunk(s, 0, &c_run, &c_at, &c_index);
				c_i = 0;
				if (c_n) {
					load(s, 0, c_index, c_n);
					phys_wait(1u << TAG);
				}
			}
			if (c_i < c_n && phys_is_of(&s->constraints[c_i], &m[i]))
				phys_store(&s->constraints[c_i++], &m[i]);
			if (s->hit_count < PHYS_HITS_MAX && phys_hit(&m[i], s->f->hit_speed, &s->hits[s->hit_count]))
				s->hit_count++;
		}
		/* closes the gaps: never past what was read already */
		phys_put(m, s->f->manifolds_ea + s->contacts * sizeof(PhysManifold), n * sizeof(PhysManifold), TAG);
		s->contacts += n;
	}
	phys_wait(1u << TAG);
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
	s.contacts = s.hit_count = 0;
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
	store(&s);

	for (i = 0; i < n; i += PHYS_BODY_CHUNK) {
		const uint32_t some = n - i < PHYS_BODY_CHUNK ? n - i : PHYS_BODY_CHUNK;

		phys_get(chunk, f->bodies_ea + i * sizeof(PhysBody), some * sizeof(PhysBody), TAG);
		phys_wait(1u << TAG);
		for (k = 0; k < some; k++) {
			if (chunk[k].flags & PHYS_BODY_ACTIVE)
				phys_store_body(&s.bodies[i + k], &f->step, &chunk[k]);
			asleep += (chunk[k].flags & PHYS_BODY_ASLEEP) != 0;
			memcpy(&poses[k], &chunk[k], sizeof(PhysPose));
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
