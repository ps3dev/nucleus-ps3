/*! \file nucleus/builtin_jobs.hpp
\brief SPU jobs built into the library.
*/

#ifndef NUCLEUS_BUILTIN_JOBS_HPP
#define NUCLEUS_BUILTIN_JOBS_HPP

#include <nucleus/result.hpp>

namespace nucleus {

class SpuProgram;

/*! \brief SPU jobs built into the library.

The parameters of the ones for applications are in <tt>nucleus/spu/transform_job.h</tt> and
<tt>nucleus/spu/label_job.h</tt>.
*/
namespace BuiltinJobs {

/*! \brief The built-in jobs. */
enum class Id {
	/*! \brief out[i] = matrix * in[i] over float4 vectors.

	One input of up to 16 KB; the output of the same size goes to NucleusTransformParams::out_ea.
	*/
	Transform,

	/*! \brief Waits for a GPU label or a word in main memory, or writes one.

	It orders SPU jobs and GPU work, with barriers; see NucleusLabelParams. No inputs.
	*/
	Label,

	/*! \brief Deferred point lights for a run of screen tiles (LightingMode::DeferredSpu); run by
	Scene.

	Its parameters are internal to the library, as are those of the jobs below.
	*/
	Light,

	/*! \brief Ambient occlusion for a band of rows at half resolution (Scene::setAmbientOcclusion);
	run by Scene.
	*/
	Ao,
	Mlaa,				/*!< \brief Smooths the edges of a band of the finished picture; run by PostProcess. */
	Particles,			/*!< \brief A frame's step of a run of particles and their quads; run by ParticleSystem. */
	PhysicsChanges,		/*!< \brief PhysicsWorld's step: applies the game's changes. */
	PhysicsPairs,		/*!< \brief PhysicsWorld's step: finds the pairs of bodies near each other. */
	PhysicsSleep,		/*!< \brief PhysicsWorld's step: puts bodies to sleep and wakes them. */
	PhysicsContacts,	/*!< \brief PhysicsWorld's step: finds the pairs' contacts. */
	PhysicsSolve,		/*!< \brief PhysicsWorld's step: solves the contacts and moves the bodies. */
};

/*! \brief Sets a program up with a built-in job (SpuProgram::init on the linked-in ELF).

\param program Receives the job.
\param id Which one.
\return Result::Ok, or an error as SpuProgram::init.
*/
Result load(SpuProgram &program, Id id);

} // namespace BuiltinJobs

} // namespace nucleus

#endif
