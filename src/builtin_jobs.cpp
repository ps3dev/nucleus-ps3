#include <nucleus/builtin_jobs.hpp>

#include <nucleus/spu_jobs.hpp>

#include "ao_job.h"
#include "label_job.h"
#include "light_job.h"
#include "mlaa_job.h"
#include "particle_job.h"
#include "physics_changes_job.h"
#include "physics_contacts_job.h"
#include "physics_pairs_job.h"
#include "physics_sleep_job.h"
#include "physics_solve_job.h"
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
	case Id::Mlaa:
		return program.init(mlaa_job, mlaa_job_size);
	case Id::Particles:
		return program.init(particle_job, particle_job_size);
	case Id::PhysicsChanges:
		return program.init(physics_changes_job, physics_changes_job_size);
	case Id::PhysicsPairs:
		return program.init(physics_pairs_job, physics_pairs_job_size);
	case Id::PhysicsSleep:
		return program.init(physics_sleep_job, physics_sleep_job_size);
	case Id::PhysicsContacts:
		return program.init(physics_contacts_job, physics_contacts_job_size);
	case Id::PhysicsSolve:
		return program.init(physics_solve_job, physics_solve_job_size);
	}
	return Result::ErrInvalidArgument;
}

} // namespace BuiltinJobs
} // namespace nucleus
