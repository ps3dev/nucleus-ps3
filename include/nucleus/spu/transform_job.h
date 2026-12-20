#ifndef NUCLEUS_SPU_TRANSFORM_JOB_H
#define NUCLEUS_SPU_TRANSFORM_JOB_H

/*
 * The transform job (BuiltinJobs::Id::Transform), shared by the PPU and the SPU: out[i] =
 * matrix * in[i] over the float4 vectors of its one input, put to out_ea. Input and output up to
 * 16 KB (1024 vectors) per job.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct NucleusTransformParams {
	uint64_t out_ea;		/* where the transformed vectors go: 16-byte aligned */
	float matrix[16];		/* column-major (vectormath Matrix4: col0.xyzw, col1.xyzw, ...) */
} NucleusTransformParams;

#ifdef __cplusplus
}
#endif

#endif
