#ifndef LOAD_PARAMS_H
#define LOAD_PARAMS_H

/*
 * camera_demo's load job (--spu-load), shared by the PPU and the SPU: stands in for a game's own
 * SPU work. Keeps its SPU for ticks of the decrementer (79.8 MHz), without using main memory, then
 * adds the time it took to the word at ticks_ea (main memory). No inputs.
 */

#include <stdint.h>

typedef struct LoadParams {
	uint64_t ticks_ea;		/* 4-byte aligned */
	uint32_t ticks;
	uint32_t pad;
} LoadParams;

#endif
