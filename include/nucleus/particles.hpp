/*! \file nucleus/particles.hpp
\brief Particles simulated on the SPUs.
*/

#ifndef NUCLEUS_PARTICLES_HPP
#define NUCLEUS_PARTICLES_HPP

#include <nucleus/color.hpp>
#include <nucleus/math.hpp>
#include <nucleus/result.hpp>
#include <nucleus/spu_jobs.hpp>

#include <ppu-types.h>

struct NucleusParticleCounters;

namespace nucleus {

class Camera;
class Material;
class Renderer;

/*! \brief Particles from an emitter and in bursts, simulated on the SPUs and drawn by a Scene as camera-facing
quads.

\code
ParticleSystem sparks;
sparks.init(renderer, jobs, 4096, &sparkMaterial);   // Unlit, Additive, a soft sprite
sparks.emitter().position = Point3(0, 1, 0);
scene.addParticles(&sparks);
...
sparks.update(dt);                                   // each frame, before scene.render
\endcode

Each frame Scene::render submits the system's SPU jobs (512 particles each): they move the living
particles (gravity, drag), emit the frame's new ones into dead slots, and write every particle as a
quad facing the camera into a vertex buffer in main memory, one per frame in flight. The scene draws
the quads after its blended objects with the material (normally BuiltinShaders Unlit: vertex colour
times materialDiffuse times diffuseMap; blend AlphaBlend or Additive; doubleSided), its GPU waiting
for the frame's last job first. With an AlphaBlend material the particles are drawn from the farthest
to the nearest (setSorted()); Additive ones need no order. A colour above 1 (materialDiffuse) makes them bloom with
post-processing.

Soft particles: with BuiltinShaders UnlitSoft as the material's shader, a particle fades out where
the scene behind it comes closer than softness() (world units): no hard line where it cuts into the
floor or a wall. Scene binds the depth buffer and the distance for it (for any shader with a
softParams constant and a depthBuffer sampler).

Memory: capacity * 32 bytes for the particles, and Renderer::kFramesInFlight * capacity * 144 bytes
of host memory for the quads. With an AlphaBlend material also capacity * 4 bytes, and
Renderer::kFramesInFlight * capacity * 8 bytes of host memory, for sorting.
*/
class ParticleSystem {
public:
	static constexpr u32 kMaxParticles = 16384;	/*!< \brief The largest capacity. */
	static constexpr u32 kMaxPlanes = 4;		/*!< \brief Collision planes per emitter. */
	static constexpr u32 kMaxBursts = 16;		/*!< \brief Bursts a frame. */

	/*! \brief Where particles start, and how fast and how long. */
	struct Source {
		Point3 position = Point3(0.0f);	/*!< \brief Its place in the world. */
		f32 radius = 0.0f;				/*!< \brief Particles start anywhere in a ball of this radius. */
		/*! \brief Particles start along it, spread around it (normalized). */
		Vector3 direction = Vector3(0.0f, 1.0f, 0.0f);
		/*! \brief How far they spread around the direction: 0 not at all, 1 about 45 degrees. */
		f32 spread = 0.3f;
		f32 speedMin = 1.0f;	/*!< \brief The lowest starting speed, in world units per second. */
		f32 speedMax = 2.0f;	/*!< \brief The highest starting speed. */
		f32 lifeMin = 1.0f;	/*!< \brief The shortest lifetime, in seconds. */
		f32 lifeMax = 2.0f;	/*!< \brief The longest lifetime, in seconds. */
	};

	/*! \brief A steady stream from a Source, and how all of the system's particles move and look;
	change it freely between frames. */
	struct Emitter : Source {
		f32 rate = 100.0f;	/*!< \brief Particles per second; 0: none, only bursts. */
		Vector3 gravity = Vector3(0.0f, -9.81f, 0.0f);	/*!< \brief The particles' acceleration. */
		f32 drag = 0.0f;	/*!< \brief Fraction of the velocity lost per second, 0 to 1. */
		f32 sizeStart = 0.1f;	/*!< \brief Half the quad's width at birth. */
		f32 sizeEnd = 0.1f;	/*!< \brief Half the quad's width at death. */
		/*! \brief The colour at birth, 0 to 1: the quads' vertex colour. */
		Color colorStart = Colors::White;
		/*! \brief The colour at death; its alpha fades the particles out. */
		Color colorEnd = Color(1.0f, 1.0f, 1.0f, 0.0f);

		/*! \brief Collision planes (plane() makes one): particles stay on the side the normal
		points to.

		One that crosses a plane is put back onto it, the speed into it reflected times bounce, the
		speed along it times 1 - friction at each hit. The particle's centre collides, not its quad.
		*/
		Vector4 planes[kMaxPlanes];
		u32 planeCount = 0;		/*!< \brief How many of the planes are used. */
		f32 bounce = 0.4f;		/*!< \brief 0: stops dead, 1: bounces back fully. */
		f32 friction = 0.2f;	/*!< \brief 0: slides freely, 1: stops along the plane. */

		/*! \brief Collision with what the camera sees, in LightingMode::DeferredSpu (elsewhere only
		the planes).

		It uses the mode's G-buffer copy in main memory: a particle that goes behind the visible
		surface under it, by less than sceneThickness (or its step), comes back where it was, its
		velocity reflected about the surface's normal with bounce and friction as for planes. Off
		screen, or behind other surfaces, particles fall through.
		*/
		bool collideScene = false;
		f32 sceneThickness = 0.3f;	/*!< \brief How thick the visible surfaces count as, in world units. */
	};

	/*! \brief What the camera sees in this frame, for Emitter::collideScene.

	DeferredSpu's packed G-buffer copy; Scene::render fills it in.
	*/
	struct SceneDepth {
		const void *packed = nullptr;	/*!< \brief width x height Half4 texels (nucleus_gbuffer_packed.cgh). */
		u32 pitch = 0;					/*!< \brief Bytes per row. */
		u32 width = 0;					/*!< \brief The width in pixels. */
		u32 height = 0;					/*!< \brief The height in pixels. */
		f32 p00 = 1.0f;					/*!< \brief The projection's x scale. */
		f32 p11 = 1.0f;					/*!< \brief The projection's y scale. */
		f32 zFar = 1.0f;				/*!< \brief The packed depth's scale. */
		/*! \brief The GPU writes readyValue there once the copy is made. */
		const volatile u32 *readyLabel = nullptr;
		u32 readyValue = 0;	/*!< \brief What readyLabel holds then. */
	};

	/*! \brief A plane for Emitter::planes.

	\param normal The side particles stay on; made unit length.
	\param point Any point on the plane.
	\return The normal in xyz, the distance in w.
	*/
	static Vector4 plane(const Vector3 &normal, const Point3 &point)
	{
		const Vector3 n = normalize(normal);
		return Vector4(n, -dot(n, Vector3(point)));
	}

	/*! \brief Creates an empty object. */
	ParticleSystem() = default;
	/*! \brief Waits for the jobs and frees the memory, as release(). */
	~ParticleSystem();
	ParticleSystem(const ParticleSystem &) = delete;			/*!< \brief Not copyable. */
	ParticleSystem &operator=(const ParticleSystem &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Allocates the particles and their quads and loads the SPU job.

	\param renderer The renderer; it must be initialized.
	\param jobs The job queue; it must stay initialized while the system is.
	\param capacity Living particles at most: up to kMaxParticles, rounded up to a multiple of 4.
	\param material What the quads are drawn with; not owned, it must outlive its use. Its blend
	decides here whether the particles can be sorted (setSorted()).
	\return Result::Ok, ErrInvalidArgument, ErrOutOfMemory, ErrHostAlloc, or an error of the job's
	or a fence's setup.
	*/
	Result init(Renderer &renderer, SpuJobs &jobs, u32 capacity, const Material *material);

	/*! \brief Waits for the system's jobs and frees the memory.

	Call it only once the GPU no longer draws the system (after Renderer::finish(), or in
	Application::onShutdown), and after removing it from its scene.
	*/
	void release();

	/*! \brief Returns whether init() succeeded. */
	bool valid() const { return state_ != nullptr; }

	/*! \brief Returns the emitter, to be changed freely between frames. */
	Emitter &emitter() { return emitter_; }
	/*! \brief Returns the emitter. */
	const Emitter &emitter() const { return emitter_; }
	/*! \brief Returns the material the quads are drawn with. */
	const Material *material() const { return material_; }
	/*! \brief Returns how many particles can live at once. */
	u32 capacity() const { return capacity_; }

	/*! \brief Advances the system's time: the next frame's jobs step by it and emit Emitter::rate *
	dt particles.

	Without it the particles stand still.

	\param dt Seconds; at most 0.1 count per frame.
	*/
	void update(f32 dt) { pendingDt_ += dt; }

	/*! \brief Emits many particles at once, with the next frame, besides the emitter's stream.

	For what happens at once and anywhere: dust where something lands, splinters where it breaks. One
	system serves them all, since a burst only says where its particles start and how: they move and
	look as emitter() says.

	\code
	ParticleSystem::Source s;
	s.position = hit.position;
	s.direction = hit.normal;
	dust.burst(60, s);
	\endcode

	\param count How many. Those that find no free slot are left out. The jobs share them evenly, 512
	slots each: a capacity that is a multiple of 512 leaves none out as long as there is room enough.
	\param source Where they start and how; emitter() will do too.
	\return False when kMaxBursts wait for the next frame already, or without init().
	*/
	bool burst(u32 count, const Source &source);

	/*! \brief Removes every particle, from the next frame on, and the bursts not emitted yet. */
	void clear()
	{
		clear_ = true;
		burstCount_ = 0;
	}

	/*! \brief Sets the fade distance of soft particles. It has an effect only with a soft shader.

	\param distance World units (default 0.3); 0 or less: hard edges.
	*/
	void setSoftness(f32 distance) { softness_ = distance; }

	/*! \brief Returns the fade distance of soft particles. */
	f32 softness() const { return softness_; }

	/*! \brief Draws the particles from the farthest to the nearest, or in the order of their slots.

	It has an effect only when the material was AlphaBlend at init() and still is. The system's own
	particles are sorted, by their centres' depth in the view; systems are drawn one after the other,
	in the order they were added to the scene.

	\param sorted True (the default): the frame's last job sorts them; false: as they lie.
	*/
	void setSorted(bool sorted) { sorted_ = sorted; }

	/*! \brief Returns what setSorted() set. */
	bool sorted() const { return sorted_; }

	/*! \brief Returns the particles living in the newest finished frame.

	Like the figures below, it is of the newest frame whose jobs had finished at the last submit():
	up to three behind, since nothing waits for them.
	*/
	u32 alive() const { return alive_; }

	/*! \brief Returns the jobs' SPU time in ms, summed over the SPUs, waits excluded. */
	f32 spuMs() const { return spuMs_; }
	/*! \brief Returns the particles that hit the scene (Emitter::collideScene). */
	u32 sceneHits() const { return sceneHits_; }
	/*! \brief Returns the jobs that gave up waiting for the G-buffer. */
	u32 sceneTimeouts() const { return sceneTimeouts_; }

	/*! \brief Submits the frame's jobs; called by Scene::render.

	\param renderer The renderer, inside a frame.
	\param camera The camera the quads face.
	\param depth This frame's G-buffer copy, for Emitter::collideScene; nullptr: none.
	\return True when they were submitted; false when they could not be (no quads are drawn).
	*/
	bool submit(Renderer &renderer, const Camera &camera, const SceneDepth *depth = nullptr);

	/*! \brief Has the GPU wait for the frame's jobs, then draws the quads; called by Scene::render
	with the material's shader and state bound.

	\param renderer The renderer, inside a frame.
	*/
	void draw(Renderer &renderer) const;

private:
	u32 jobCount() const { return (capacity_ + kChunk - 1) / kChunk; }

	static constexpr u32 kChunk = 512;	// NUCLEUS_PARTICLE_CHUNK
	static constexpr u32 kSets = 3;		// Renderer::kFramesInFlight

	struct Burst {
		Source source;
		u32 count = 0;
	};

	Emitter emitter_;
	Burst bursts_[kMaxBursts];			// for the next frame
	u32 burstCount_ = 0;
	const Material *material_ = nullptr;
	SpuJobs *jobs_ = nullptr;
	SpuProgram program_;
	SpuFence fences_[kSets];
	void *state_ = nullptr;				// capacity_ particles, 32 bytes each
	void *vertices_[kSets] = {};		// host memory: capacity_ quads
	void *indices_[kSets] = {};			// host memory: 4 u16 a particle, sorted; null: never sorted
	void *keys_ = nullptr;				// capacity_ sort keys, from the jobs to the frame's last one
	void *jobMemory_ = nullptr;			// [kSets] x (jobs, frame data, counters)
	SpuJob *jobDescs_ = nullptr;		// [kSets][jobCount()]
	void *frames_ = nullptr;			// [kSets] NucleusParticleFrame
	::NucleusParticleCounters *counters_ = nullptr;	// [kSets]
	Renderer *renderer_ = nullptr;
	u32 capacity_ = 0;
	u32 labels_ = 0;					// first of kSets engine labels
	u32 vertexOffset_[kSets] = {};
	u32 indexOffset_[kSets] = {};
	u32 seed_ = 1;
	f32 pendingDt_ = 0.0f;
	f32 spawnCarry_ = 0.0f;
	f32 softness_ = 0.3f;
	bool clear_ = false;
	bool sorted_ = true;
	bool drawSorted_ = false;			// the set this frame draws has its indices
	bool submitted_[kSets] = {};
	s32 lastSet_ = -1;					// the set submitted last
	s32 drawSet_ = -1;					// the set this frame draws
	u32 drawValue_ = 0;
	u32 alive_ = 0;
	f32 spuMs_ = 0.0f;
	u32 sceneHits_ = 0;
	u32 sceneTimeouts_ = 0;
};

} // namespace nucleus

#endif
