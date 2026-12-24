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
	// Waits for a GPU label or a word in main memory, or writes one, to order SPU jobs and GPU work
	// (with barriers): NucleusLabelParams (nucleus/spu/label_job.h). No inputs.
	Label,
	// Deferred point lights for a run of screen tiles (LightingMode::DeferredSpu, run by Scene):
	// NucleusLightParams (src/light_params.h, internal to the library).
	Light,
	// Ambient occlusion for a band of rows at half resolution (Scene::setAmbientOcclusion):
	// NucleusAoParams (src/light_params.h).
	Ao,
	// A frame's step of a run of particles and their quads (ParticleSystem): NucleusParticleJob
	// (src/particle_params.h).
	Particles,
	// The phases of a PhysicsWorld's step: PhysJob (src/physics/physics_jobs.h).
	PhysicsChanges,
	PhysicsPairs,
	PhysicsSleep,
	PhysicsContacts,
	PhysicsSolve,
};

Result load(SpuProgram &program, Id id);

} // namespace BuiltinJobs

} // namespace nucleus

#endif
