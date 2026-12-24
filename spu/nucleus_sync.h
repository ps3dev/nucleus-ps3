/*! \file nucleus_sync.h
\brief SPU side only: synchronizing SPU jobs with the GPU and with each other, without barriers.

<tt>spu/Makefile</tt> puts this header's directory on the include path.

A frame's jobs that the GPU must wait for: each writes its output with nucleus_put_wait(), then
nucleus_atomic_add(counter, 1); the job that brings the counter to the number of jobs writes the
label the GPU waits for with nucleus_write_label() (see <tt>samples/spu_demo</tt>).

The functions use DMA tag #NUCLEUS_SYNC_TAG.
*/

#ifndef NUCLEUS_SYNC_H
#define NUCLEUS_SYNC_H

#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

/*! \brief The DMA tag of the functions here (not one of the job queue module's: 1, 2, 29-31). */
#define NUCLEUS_SYNC_TAG	5

/*! \brief Waits until every DMA of #NUCLEUS_SYNC_TAG has finished. */
static inline void nucleus_sync_wait_tag(void)
{
	mfc_write_tag_mask(1 << NUCLEUS_SYNC_TAG);
	mfc_read_tag_status_all();
}

/*! \brief Reads a 32-bit word: a GPU label, or one in main memory.

\param ea Its address, 4-byte aligned.
\return Its value.
*/
static inline uint32_t nucleus_read_word(uint64_t ea)
{
	static volatile uint32_t line[4] __attribute__((aligned(16)));

	/* 4 bytes land at the same offset in the quadword as they lie in memory */
	mfc_get(&line[(ea & 15) / 4], ea, 4, NUCLEUS_SYNC_TAG, 0, 0);
	nucleus_sync_wait_tag();
	return line[(ea & 15) / 4];
}

/*! \brief Writes a 32-bit word and waits until it has landed.

For a GPU label (nucleus::Renderer::labelAddress) that nucleus::Renderer::gpuWaitLabel waits for, or
a word in main memory.

\param ea Its address, 4-byte aligned.
\param value What to write.
*/
static inline void nucleus_write_label(uint64_t ea, uint32_t value)
{
	static volatile uint32_t line[4] __attribute__((aligned(16)));

	line[(ea & 15) / 4] = value;
	mfc_putf(&line[(ea & 15) / 4], ea, 4, NUCLEUS_SYNC_TAG, 0, 0);	/* after earlier puts of the tag */
	nucleus_sync_wait_tag();
}

/*! \brief Polls a GPU label or a word in main memory until it reaches a value.

It is wrap-safe (label - value >= 0 as signed); the polls are about two microseconds apart.

\param ea The word's address, 4-byte aligned.
\param value What to wait for.
\param max_polls Polls at most.
\param last Receives the word as last read; may be 0.
\return The polls made, or 0 when it gave up.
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

/*! \brief Adds to a word in main memory, atomically across the SPUs and the PPU.

\param ea The 32-bit word's address, 4-byte aligned.
\param add What to add.
\return The word as it was before.
*/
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

/*! \brief Writes data to main memory and waits until it has landed.

\param ls The data in local storage, 16-byte aligned.
\param ea Where it goes, 16-byte aligned.
\param size Its size: a multiple of 16 bytes, up to 16 KB.
*/
static inline void nucleus_put_wait(volatile void *ls, uint64_t ea, uint32_t size)
{
	mfc_put(ls, ea, size, NUCLEUS_SYNC_TAG, 0, 0);
	mfc_sync(NUCLEUS_SYNC_TAG);	/* performed for every other unit before what comes after */
	nucleus_sync_wait_tag();
}

#endif
