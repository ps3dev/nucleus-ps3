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

// Particles from one emitter, simulated on the SPUs and drawn by a Scene as camera-facing quads.
//
//   ParticleSystem sparks;
//   sparks.init(renderer, jobs, 4096, &sparkMaterial);   // Unlit, Additive, a soft sprite
//   sparks.emitter().position = Point3(0, 1, 0);
//   scene.addParticles(&sparks);
//   ... each frame: sparks.update(dt);                   // before scene.render
//
// Each frame Scene::render submits the system's SPU jobs (512 particles each): they move the
// living particles (gravity, drag), emit the frame's new ones into dead slots, and write every
// particle as a quad facing the camera into a vertex buffer in main memory, one per frame in
// flight. The scene draws the quads after its blended objects with the material (normally
// BuiltinShaders Unlit: vertex colour times materialDiffuse times diffuseMap; blend AlphaBlend or
// Additive; doubleSided), its GPU waiting for the frame's last job first. Particles are not
// sorted: Additive needs no order; AlphaBlend ones overlap in whatever order their slots are.
// A colour above 1 (materialDiffuse) makes them bloom with post-processing.
//
// Soft particles: with BuiltinShaders UnlitSoft as the material's shader, a particle fades out
// where the scene behind it comes closer than softness() (world units): no hard line where it
// cuts into the floor or a wall. Scene binds the depth buffer and the distance for it (for any
// shader with a softParams constant and a depthBuffer sampler).
//
// Memory: capacity * 32 bytes for the particles, kFramesInFlight * capacity * 144 bytes of host
// memory for the quads. capacity: up to kMaxParticles, rounded up to a multiple of 4.
class ParticleSystem {
public:
	static constexpr u32 kMaxParticles = 16384;
	static constexpr u32 kMaxPlanes = 4;	// collision planes per emitter

	// The emitter: where particles start and how they move. Change it freely between frames.
	struct Emitter {
		Point3 position = Point3(0.0f);
		f32 radius = 0.0f;					// particles start anywhere in this ball
		Vector3 direction = Vector3(0.0f, 1.0f, 0.0f);	// they start along it (normalized)...
		f32 spread = 0.3f;					// ... spread around it (0: exactly; 1: about 45 degrees)
		f32 speedMin = 1.0f, speedMax = 2.0f;	// world units per second
		f32 rate = 100.0f;					// particles per second; 0: none
		f32 lifeMin = 1.0f, lifeMax = 2.0f;	// seconds
		Vector3 gravity = Vector3(0.0f, -9.81f, 0.0f);	// acceleration
		f32 drag = 0.0f;					// fraction of the velocity lost per second (0 to 1)
		f32 sizeStart = 0.1f, sizeEnd = 0.1f;	// half the quad's width at birth and at death
		Color colorStart = Colors::White;	// rgba from birth to death, 0 to 1 (the quads' vertex
		Color colorEnd = Color(1.0f, 1.0f, 1.0f, 0.0f);	// colour; alpha fades them out)
		// Collision planes (plane() makes one): particles stay on the side the normal points
		// to. One that crosses a plane is put back onto it, the speed into it reflected times
		// bounce, the speed along it times 1 - friction at each hit. The particle's centre
		// collides, not its quad.
		Vector4 planes[kMaxPlanes];
		u32 planeCount = 0;
		f32 bounce = 0.4f;		// 0: stops dead, 1: bounces back fully
		f32 friction = 0.2f;	// 0: slides freely, 1: stops along the plane
		// Collision with what the camera sees, in LightingMode::DeferredSpu (its G-buffer copy
		// in main memory; elsewhere only the planes): a particle that goes behind the visible
		// surface under it, by less than sceneThickness (or its step), comes back where it was,
		// its velocity reflected about the surface's normal with bounce and friction as above.
		// Off screen, or behind other surfaces, particles fall through.
		bool collideScene = false;
		f32 sceneThickness = 0.3f;
	};
	// What the camera sees this frame, for Emitter::collideScene: DeferredSpu's packed G-buffer
	// copy (Scene::render fills it in).
	struct SceneDepth {
		const void *packed = nullptr;	// width x height Half4 texels (nucleus_gbuffer_packed.cgh)
		u32 pitch = 0;
		u32 width = 0, height = 0;
		f32 p00 = 1.0f, p11 = 1.0f;		// the projection's scale
		f32 zFar = 1.0f;				// the packed depth's scale
		const volatile u32 *readyLabel = nullptr;	// the GPU writes readyValue there once copied
		u32 readyValue = 0;
	};
	// The plane through point with normal (made unit length), for Emitter::planes.
	static Vector4 plane(const Vector3 &normal, const Point3 &point)
	{
		const Vector3 n = normalize(normal);
		return Vector4(n, -dot(n, Vector3(point)));
	}

	ParticleSystem() = default;
	~ParticleSystem();
	ParticleSystem(const ParticleSystem &) = delete;
	ParticleSystem &operator=(const ParticleSystem &) = delete;

	// jobs must stay initialized while the system is; material (not owned) must outlive its use.
	Result init(Renderer &renderer, SpuJobs &jobs, u32 capacity, const Material *material);
	// Waits for the system's jobs. Call it only once the GPU no longer draws it (after
	// Renderer::finish(), or in Application::onShutdown), and after removing it from its scene.
	void release();
	bool valid() const { return state_ != nullptr; }

	Emitter &emitter() { return emitter_; }
	const Emitter &emitter() const { return emitter_; }
	const Material *material() const { return material_; }
	u32 capacity() const { return capacity_; }

	// Advances the system's time by dt seconds (at most 0.1 a frame): the next frame's jobs step
	// by it and emit rate * dt particles. Not called: the particles stand still.
	void update(f32 dt) { pendingDt_ += dt; }
	// Removes every particle (from the next frame on).
	void clear() { clear_ = true; }
	// The fade distance of soft particles (see above): 0.3 world units unless set; 0 or less:
	// hard. Has an effect only with a soft shader.
	void setSoftness(f32 distance) { softness_ = distance; }
	f32 softness() const { return softness_; }

	// Of the newest frame whose jobs had finished at the last submit (up to three behind; nothing
	// waits for them): particles living, the jobs' SPU time (summed over
	// the SPUs, waits excluded), scene collisions, and jobs that gave up waiting for the G-buffer.
	u32 alive() const { return alive_; }
	f32 spuMs() const { return spuMs_; }
	u32 sceneHits() const { return sceneHits_; }
	u32 sceneTimeouts() const { return sceneTimeouts_; }

	// Scene::render: submits the frame's jobs (true), or none when it cannot (no quads drawn).
	// depth: this frame's G-buffer copy, for collideScene; nullptr: none.
	bool submit(Renderer &renderer, const Camera &camera, const SceneDepth *depth = nullptr);
	// Scene::render, with the material's shader and state bound: waits for the frame's jobs on
	// the GPU, then draws the quads.
	void draw(Renderer &renderer) const;

private:
	u32 jobCount() const { return (capacity_ + kChunk - 1) / kChunk; }

	static constexpr u32 kChunk = 512;	// NUCLEUS_PARTICLE_CHUNK
	static constexpr u32 kSets = 3;		// Renderer::kFramesInFlight

	Emitter emitter_;
	const Material *material_ = nullptr;
	SpuJobs *jobs_ = nullptr;
	SpuProgram program_;
	SpuFence fences_[kSets];
	void *state_ = nullptr;				// capacity_ particles, 32 bytes each
	void *vertices_[kSets] = {};		// host memory: capacity_ quads
	void *jobMemory_ = nullptr;			// [kSets] x (jobs, frame data, counters)
	SpuJob *jobDescs_ = nullptr;		// [kSets][jobCount()]
	void *frames_ = nullptr;			// [kSets] NucleusParticleFrame
	::NucleusParticleCounters *counters_ = nullptr;	// [kSets]
	Renderer *renderer_ = nullptr;
	u32 capacity_ = 0;
	u32 labels_ = 0;					// first of kSets engine labels
	u32 vertexOffset_[kSets] = {};
	u32 seed_ = 1;
	f32 pendingDt_ = 0.0f;
	f32 spawnCarry_ = 0.0f;
	f32 softness_ = 0.3f;
	bool clear_ = false;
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
