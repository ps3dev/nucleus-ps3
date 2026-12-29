#ifndef NUCLEUS_PHYSICS_DMA_H
#define NUCLEUS_PHYSICS_DMA_H

/* SPU side only: what the physics jobs share. */

#include <stdint.h>

#include <spu_mfcio.h>

#include <mars/job.h>

#include <physics/physics_jobs.h>

/* not the job queue module's (1, 2, 29-31) */
#define TAG		8		/* and those after it, one a buffer */

/* in the order given among those of a tag: a buffer may be loaded again right after its put */
static inline void phys_get(volatile void *ls, uint64_t ea, uint32_t bytes, uint32_t tag)
{
	mfc_getf(ls, ea, bytes, tag, 0, 0);
}

static inline void phys_put(volatile void *ls, uint64_t ea, uint32_t bytes, uint32_t tag)
{
	mfc_putf(ls, ea, bytes, tag, 0, 0);
}

/* tags: a bit each */
static inline void phys_wait(uint32_t tags)
{
	mfc_write_tag_mask(tags);
	mfc_read_tag_status_all();
}

#ifdef NUCLEUS_PROFILE
#define PHYS_START()		const uint32_t phys_start = spu_read_decrementer()
#define PHYS_TICKS()		(phys_start - spu_read_decrementer())
#else
#define PHYS_START()		do { } while (0)
#define PHYS_TICKS()		0
#endif

#endif
