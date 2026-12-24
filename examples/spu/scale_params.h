#ifndef EXAMPLES_SCALE_PARAMS_H
#define EXAMPLES_SCALE_PARAMS_H

/* The parameters of the scale job, shared by the PPU (spu_job.cpp) and the SPU (scale.c). */

#include <stdint.h>

typedef struct ScaleParams {
	uint64_t out_ea;	/* where the results go: 16-byte aligned */
	float factor;
	uint32_t pad;
} ScaleParams;

#endif
