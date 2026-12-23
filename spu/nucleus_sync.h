#ifndef NUCLEUS_SYNC_H
#define NUCLEUS_SYNC_H

/*
 * SPU side only (spu/Makefile puts this directory on the include path): synchronizing SPU jobs with the GPU and with each other, without barriers.
 *
 *   nucleus_wait_label()   polls a GPU label or a word in main memory until it reaches a value
 *   nucleus_write_label()  writes a GPU label (Renderer::labelAddress), for Renderer::gpuWaitLabel
 *   nucleus_atomic_add()   adds to a word in main memory, atomically across SPUs and the PPU
 *   nucleus_put_wait()     puts data and waits until it has landed
 *
 * A frame's jobs that the GPU must wait for: each writes its output with nucleus_put_wait(), then
 * nucleus_atomic_add(counter, 1); the job that brings the counter to the number of jobs writes
 * the label the GPU waits for (see samples/spu_demo).
 *
 * They use DMA tag NUCLEUS_SYNC_TAG (not one of the job queue module's: 1, 2, 29-31).
 */

#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#define NUCLEUS_SYNC_TAG	5

static inline void nucleus_sync_wait_tag(void)
{
	mfc_write_tag_mask(1 << NUCLEUS_SYNC_TAG);
	mfc_read_tag_status_all();
}

/* reads the 32-bit word at ea (4-byte aligned) */
static inline uint32_t nucleus_read_word(uint64_t ea)
{
	static volatile uint32_t line[4] __attribute__((aligned(16)));

	/* 4 bytes land at the same offset in the quadword as they lie in memory */
	mfc_get(&line[(ea & 15) / 4], ea, 4, NUCLEUS_SYNC_TAG, 0, 0);
	nucleus_sync_wait_tag();
	return line[(ea & 15) / 4];
}

/* writes the 32-bit word at ea (4-byte aligned) and waits until it has landed */
static inline void nucleus_write_label(uint64_t ea, uint32_t value)
{
	static volatile uint32_t line[4] __attribute__((aligned(16)));

	line[(ea & 15) / 4] = value;
	mfc_putf(&line[(ea & 15) / 4], ea, 4, NUCLEUS_SYNC_TAG, 0, 0);	/* after earlier puts of the tag */
	nucleus_sync_wait_tag();
}

/*
 * Polls the label at ea until it reaches value (wrap-safe: label - value >= 0 as signed), at most
 * max_polls times, about two microseconds apart. Returns the polls made, or 0 when it gave up;
 * *last gets the label as last read (may be 0).
 */
static inline uint32_t nucleus_wait_label(uint64_t ea, uint32_t value, uint32_t max_polls, uint32_t *last)
{
	uint32_t polls = 0, label;

	for (;;) {
		label = nucleus_read_word(ea);
		polls++;
		if ((int32_t)(label - value) >= 0)
			break;
		if (polls >= max_polls) {
			polls = 0;
			break;
		}
		for (volatile int spin = 0; spin < 200; spin++)
			;
	}
	if (last)
		*last = label;
	return polls;
}

/* adds add to the 32-bit word at ea (4-byte aligned, main memory) atomically; returns it as it was */
static inline uint32_t nucleus_atomic_add(uint64_t ea, uint32_t add)
{
	static volatile uint32_t line[32] __attribute__((aligned(128)));
	const uint64_t base = ea & ~127ull;
	const uint32_t word = (uint32_t)(ea & 127) / 4;
	uint32_t old;

	do {
		mfc_getllar(line, base, 0, 0);
		mfc_read_atomic_status();
		old = line[word];
		line[word] = old + add;
		mfc_putllc(line, base, 0, 0);
	} while (mfc_read_atomic_status() & MFC_PUTLLC_STATUS);
	return old;
}

/* puts size bytes (16-byte multiples up to 16 KB, aligned) from ls to ea and waits until done */
static inline void nucleus_put_wait(volatile void *ls, uint64_t ea, uint32_t size)
{
	mfc_put(ls, ea, size, NUCLEUS_SYNC_TAG, 0, 0);
	mfc_sync(NUCLEUS_SYNC_TAG);	/* performed for every other unit before what comes after */
	nucleus_sync_wait_tag();
}

#endif
