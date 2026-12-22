#include <nucleus/builtin_jobs.hpp>

#include <nucleus/spu_jobs.hpp>

#include "ao_job.h"
#include "label_job.h"
#include "light_job.h"
#include "particle_job.h"
#include "transform_job.h"

namespace nucleus {
namespace BuiltinJobs {

Result load(SpuProgram &program, Id id)
{
	switch (id) {
	case Id::Transform:
		return program.init(transform_job, transform_job_size);
	case Id::Label:
		return program.init(label_job, label_job_size);
	case Id::Light:
		return program.init(light_job, light_job_size);
	case Id::Ao:
		return program.init(ao_job, ao_job_size);
	case Id::Particles:
		return program.init(particle_job, particle_job_size);
	}
	return Result::ErrInvalidArgument;
}

} // namespace BuiltinJobs
} // namespace nucleus
