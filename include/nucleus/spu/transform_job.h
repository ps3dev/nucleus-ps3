/*! \file nucleus/spu/transform_job.h
\brief The transform job's parameters, shared by the PPU and the SPU.
*/

#ifndef NUCLEUS_SPU_TRANSFORM_JOB_H
#define NUCLEUS_SPU_TRANSFORM_JOB_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief Parameters of the transform job (nucleus::BuiltinJobs::Id::Transform).

out[i] = matrix * in[i] over the float4 vectors of its one input. Input and output are up to 16 KB
(1024 vectors) per job.
*/
typedef struct NucleusTransformParams {
	uint64_t out_ea;	/*!< \brief Where the transformed vectors go: 16-byte aligned. */
	float matrix[16];	/*!< \brief Column-major (vectormath Matrix4: col0.xyzw, col1.xyzw, ...). */
} NucleusTransformParams;

#ifdef __cplusplus
}
#endif

#endif
