#include <nucleus/builtin_jobs.hpp>

#include <nucleus/spu_jobs.hpp>

#include "transform_job.h"

namespace nucleus {
namespace BuiltinJobs {

Result load(SpuProgram &program, Id id)
{
	switch (id) {
	case Id::Transform:
		return program.init(transform_job, transform_job_size);
	}
	return Result::ErrInvalidArgument;
}

} // namespace BuiltinJobs
} // namespace nucleus
