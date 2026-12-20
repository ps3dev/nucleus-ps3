#ifndef NUCLEUS_BUILTIN_JOBS_HPP
#define NUCLEUS_BUILTIN_JOBS_HPP

#include <nucleus/result.hpp>

namespace nucleus {

class SpuProgram;

// SPU jobs built into the library (spu/*.c), with their parameters in <nucleus/spu/*.h>.
namespace BuiltinJobs {

enum class Id {
	// out[i] = matrix * in[i] over float4 vectors: one input of up to 16 KB, output of the same
	// size to NucleusTransformParams::out_ea (nucleus/spu/transform_job.h).
	Transform,
};

Result load(SpuProgram &program, Id id);

} // namespace BuiltinJobs

} // namespace nucleus

#endif
