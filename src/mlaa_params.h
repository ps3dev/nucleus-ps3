/* The MLAA job's parameters (spu/mlaa.c), shared by the PPU and the SPUs. Library-internal. */

#ifndef NUCLEUS_MLAA_PARAMS_H
#define NUCLEUS_MLAA_PARAMS_H

#include <stdint.h>

#define NUCLEUS_MLAA_ROWS		27		/* rows a band, at most */
#define NUCLEUS_MLAA_COLOURS	111360	/* bytes of a band's rows and the one above and below */
#define NUCLEUS_MLAA_WIDTH		1280	/* pixels a row, at most */
#define NUCLEUS_MLAA_REACH		32		/* pixels an edge is followed */

/* the rows a band takes of a picture this wide */
#define NUCLEUS_MLAA_BAND(width)													\
	(NUCLEUS_MLAA_COLOURS / ((width) * 4) - 2 < NUCLEUS_MLAA_ROWS					\
		 ? NUCLEUS_MLAA_COLOURS / ((width) * 4) - 2 : NUCLEUS_MLAA_ROWS)

/* the counter line the jobs add to (128 bytes, main memory, zeroed by the PPU per frame) */
typedef struct NucleusMlaaCounters {
	uint32_t next;			/* the first band no job has taken yet */
	uint32_t done;			/* bands finished */
	uint32_t ticks;			/* their SPU time (decrementer ticks, 79.8 MHz), waits excluded */
	uint32_t groups;		/* groups of 4 pixels blended */
	uint32_t dropped;		/* blends left out: more than a band has room for */
	uint32_t timeouts;		/* jobs that gave up waiting for the picture */
	uint32_t wait_ticks;	/* SPU time the jobs waited for it */
	uint32_t pad[25];
} __attribute__((aligned(128))) NucleusMlaaCounters;

/* The frame's jobs, one an SPU, all with the same parameters: each takes bands of rows until none is
 * left, so one that starts late does less. They smooth the edges of the picture, 0xAARRGGBB, into
 * another: the bands above and below read a band's input too. */
typedef struct NucleusMlaaParams {
	uint64_t src_ea;			/* the picture: width * 4 bytes a row, 128-byte aligned */
	uint64_t dst_ea;			/* the result, likewise */
	uint64_t ready_label_ea;	/* written value by the GPU; 0: the job need not wait for it */
	uint64_t done_label_ea;		/* written value by the job that finishes the last band */
	uint64_t counters_ea;		/* NucleusMlaaCounters */
	uint32_t value;				/* the frame's label value */
	uint32_t bands;				/* the picture's, of rows rows, the last one what is left */
	uint32_t max_polls;			/* of the ready label, about two microseconds each; 0: 1,000,000 */
	uint32_t threshold;			/* brightness steps from this on are edges (of 255) */
	uint16_t width, height;		/* width a multiple of 16, at most NUCLEUS_MLAA_WIDTH */
	uint32_t rows;				/* at most NUCLEUS_MLAA_BAND(width) */
} NucleusMlaaParams;

#endif
