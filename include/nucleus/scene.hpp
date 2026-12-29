/*! \file nucleus/scene.hpp
\brief The scene: nodes, lighting modes, shadows and rendering.
*/

#ifndef NUCLEUS_SCENE_HPP
#define NUCLEUS_SCENE_HPP

#include <ppu-types.h>
#include <rsx/gcm_sys.h>

#include <nucleus/light.hpp>
#include <nucleus/material.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/shader.hpp>
#include <nucleus/spu_jobs.hpp>
#include <nucleus/texture.hpp>
#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

struct NucleusLightCounters;
struct NucleusLabelReport;

namespace nucleus {

class Camera;
struct Decal;
class Material;
class Mesh;
class ParticleSystem;
class Renderer;
class ShaderProgram;

/*! \brief A transform in the scene hierarchy, optionally drawing a mesh with a material.

Nodes live in their Scene's fixed pool: create and destroy them through the Scene.
*/
class SceneNode {
public:
	/*! \brief Moves the node.

	\param p Its place relative to its parent.
	*/
	void setPosition(const Vector3 &p) { position_ = p; dirty_ = true; }

	/*! \brief Turns the node.

	\param q Its rotation relative to its parent; it is normalized.
	*/
	void setRotation(const Quat &q) { rotation_ = normalize(q); dirty_ = true; }

	/*! \brief Scales the node.

	\param s The factors along its axes, relative to its parent.
	*/
	void setScale(const Vector3 &s) { scale_ = s; dirty_ = true; }

	/*! \brief Scales the node equally along its axes.

	\param s The factor, relative to its parent.
	*/
	void setScale(f32 s) { setScale(Vector3(s)); }

	/*! \brief Returns the place relative to the parent. */
	const Vector3 &position() const { return position_; }
	/*! \brief Returns the rotation relative to the parent. */
	const Quat &rotation() const { return rotation_; }
	/*! \brief Returns the scale relative to the parent. */
	const Vector3 &scale() const { return scale_; }

	/*! \brief Sets what the node draws.

	\param mesh The mesh; not owned, it must outlive the node's use. nullptr: draws nothing.
	\param material The material; as the mesh.
	*/
	void setRenderable(const Mesh *mesh, const Material *material) { mesh_ = mesh; material_ = material; }

	/*! \brief Returns the mesh the node draws. */
	const Mesh *mesh() const { return mesh_; }
	/*! \brief Returns the material the node draws with. */
	const Material *material() const { return material_; }
	/*! \brief Returns its first child, or nullptr: with nextSibling() all of them, in no set order. */
	SceneNode *firstChild() const { return firstChild_; }
	/*! \brief Returns the next child of its parent, or nullptr after the last. */
	SceneNode *nextSibling() const { return nextSibling_; }

	/*! \brief Sets the nodes the joints of the node's mesh refer to (skinning).

	A skinned mesh drawn with a skinning shader follows the current pose of those nodes; without
	them it stays in its bind pose.

	\param joints MeshJoint::node indexes this array (for a Model instance, the array
	Model::instantiate filled, which it sets). Kept by pointer: the array must stay valid while the
	node is drawn.
	*/
	void setSkin(SceneNode *const *joints) { skin_ = joints; }

	/*! \brief Returns the array setSkin() got. */
	SceneNode *const *skin() const { return skin_; }

	/*! \brief Shows or hides the node together with its children.

	\param visible False: they are not drawn.
	*/
	void setVisible(bool visible) { visible_ = visible; }

	/*! \brief Returns whether the node is shown (it may still have a hidden parent). */
	bool visible() const { return visible_; }

	/*! \brief Returns the parent, nullptr for a root node. */
	SceneNode *parent() const { return parent_; }

	/*! \brief Returns the world matrix as of the last Scene::updateTransforms (Scene::render calls
	it).
	*/
	const Matrix4 &worldMatrix() const { return world_; }

private:
	friend class Scene;

	SceneNode() = default;
	Matrix4 localMatrix() const;

	Matrix4 world_ = Matrix4::identity();
	Quat rotation_ = Quat::identity();
	Vector3 position_ = Vector3(0.0f);
	Vector3 scale_ = Vector3(1.0f);

	SceneNode *parent_ = nullptr;
	SceneNode *firstChild_ = nullptr;
	SceneNode *nextSibling_ = nullptr;	// also the free-list link while unused

	const Mesh *mesh_ = nullptr;
	const Material *material_ = nullptr;
	SceneNode *const *skin_ = nullptr;

	bool dirty_ = true;
	bool visible_ = true;
	bool used_ = false;
};

/*! \brief What Scene::render did in its last frame.

Counted and measured in NUCLEUS_PROFILE builds only (profile.hpp), except for nodes.

The gpu* times are in ms, from Renderer GPU marks: of the frame the GPU finished last
(Renderer::kFramesInFlight frames old), negative where that frame had no such pass. The spu* figures
are DeferredSpu's, of the frame two frames back, whose jobs have finished. Lit by the SPUs, a frame
is split (Renderer::splitFrame): its G-buffer is drawn before, the rest after the next frame's
G-buffer; the gpu* times leave out that frame.
*/
struct SceneStats {
	u32 nodes = 0;				/*!< \brief Nodes in use. */
	u32 candidates = 0;			/*!< \brief Renderable, visible nodes tested against the frustum. */
	u32 culled = 0;				/*!< \brief Rejected by the frustum test. */
	u32 drawn = 0;				/*!< \brief Queued and drawn. */
	u32 dropped = 0;			/*!< \brief Visible but beyond the render queue's (or joint palette's) capacity. */
	u32 skinned = 0;			/*!< \brief Draws that were skinned. */
	u32 joints = 0;				/*!< \brief Joint matrices computed for them. */
	u32 lightPasses = 0;		/*!< \brief Point lights that drew a pass (reached the view and an object). */
	u32 lightDraws = 0;			/*!< \brief Draws in those passes. */
	u32 gbufferDraws = 0;		/*!< \brief Deferred lighting: draws in the G-buffer pass. */
	u32 deferredLights = 0;		/*!< \brief Deferred lighting: point lights drawn into the light buffer. */
	u32 shadowCasters = 0;		/*!< \brief Draws in the shadow map. */
	u32 spotShadowCasters = 0;	/*!< \brief Draws in the spot shadow maps. */
	u32 spotShadows = 0;		/*!< \brief Spot lights with a shadow map in this frame. */
	f32 gpuGBufferMs = -1.0f;	/*!< \brief G-buffer pass (DeferredSpu: with the copy into main memory). */
	f32 gpuCopyMs = -1.0f;		/*!< \brief DeferredSpu: the G-buffer's copy into main memory. */
	f32 gpuLightsMs = -1.0f;	/*!< \brief Deferred light pass; DeferredSpu: the GPU's wait for the SPUs. */
	/*! \brief Base pass, forward light passes, decals, blended objects, particles. */
	f32 gpuShadingMs = -1.0f;
	f32 gpuTotalMs = -1.0f;	/*!< \brief All of render()'s drawing. */
	/*! \brief The shadow maps (part of gpuShadingMs; Deferred: the spot maps in gpuGBufferMs). */
	f32 gpuShadowMs = -1.0f;
	/*! \brief The forward light passes after the base pass (part of gpuShadingMs). */
	f32 gpuLightPassesMs = -1.0f;
	u32 spuJobs = 0;		/*!< \brief Light jobs. */
	u32 spuTiles = 0;		/*!< \brief Screen tiles. */
	u32 spuTilesLit = 0;	/*!< \brief Tiles with a surface and a light reaching it. */
	u32 spuTileLights = 0;	/*!< \brief Lights summed over those tiles. */
	u32 spuTimeouts = 0;	/*!< \brief Jobs that gave up waiting for the GPU. */
	f32 spuMs = -1.0f;		/*!< \brief SPU time of the light jobs in ms, summed over the SPUs. */
	/*! \brief SPU time spent waiting for the G-buffer, in ms (one job waits for the others). */
	f32 spuWaitMs = -1.0f;
	f32 gpuParticlesMs = -1.0f;	/*!< \brief The particle systems' quads (part of the total). */
	f32 gpuDecalsMs = -1.0f;	/*!< \brief The decals (part of the total). */
	u32 decals = 0;				/*!< \brief Decals drawn (in view). */
	u32 reliefDecals = 0;		/*!< \brief Of them with relief, drawn into the G-buffer (in gpuGBufferMs). */
	u32 reliefDraws = 0;		/*!< \brief Objects under those, drawn with the G-buffer's normal. */
	/*! \brief SPU time of the AO jobs (Scene::setAmbientOcclusion) in ms, summed; -1: none ran. */
	f32 spuAoMs = -1.0f;
};

/*! \brief How point and spot lights are drawn (Scene::setLightingMode). */
enum class LightingMode : u8 {
	Forward,	/*!< \brief One additive pass over the objects each light reaches. */
	Deferred,	/*!< \brief Summed per pixel from a G-buffer (light pre-pass). */

	/*! \brief Deferred lighting on the SPUs.

	View distance, normal and shininess are packed into one target (nucleus_gbuffer_packed.cgh),
	copied into main memory by the RSX; the light job writes the light buffer there, tile by tile.
	The frame is split (Renderer::splitFrame): the GPU draws the next frame's G-buffer meanwhile,
	and the frame reaches the screen a frame later.
	*/
	DeferredSpu,
};


/*! \brief Nodes, lights and effects, and what draws them.

It owns a fixed pool of nodes and a render queue; nothing is allocated after init().

\code
Scene scene;
scene.init();
SceneNode *node = scene.createNode();
node->setRenderable(&mesh, &material);
scene.lighting().directional.intensity = 1.5f;
...
scene.render(renderer, camera);         // in Application::onRender
\endcode

render() works in this order:

 - Update the world matrices and move the lights into view space.
 - Frustum-cull bounding spheres (a skinned mesh's from its joints' current positions) and compute
   the joint matrices of skinned draws.
 - Sort the draws into layers: opaque, then alpha-tested (both by shader, material, front-to-back
   depth), then blended (back to front only).
 - Base pass: draw, binding each shader and material once per run; a shader that declares the
   ambient or directional light constants gets them each frame right before it is bound. The opaque
   and alpha-tested layers first, then the background.
 - Point light passes (opaque and alpha-tested objects only).
 - Decals, then the blended layer and the particles over all of it.

Point lights (LightingMode::Forward): for each enabled point light whose sphere is in view, the
objects its sphere reaches are drawn again with their material's lightShader, blended additively
(ONE, ONE) with depth test LEQUAL and depth writes off, so only the surfaces the base pass left
visible receive light. A scissor rectangle around the light's sphere (a spot light: a sphere around
its cone) limits the pass to the pixels it can reach. Spot lights draw with the material's
spotShader. The light goes in as vertex constants, so no fragment ucode is patched per light.

Deferred lighting (LightingMode::Deferred, after initDeferred()): a light pre-pass. The opaque and
alpha-tested draws whose material shader reads the light buffer (built-in Lit and LitSkinned) first
go through a G-buffer pass, with the same vertex programs: one render target gets the view-space
normal and the shininess, the depth buffer their depth. Each point light in view then draws a
full-screen quad, cut to its screen rectangle and (depth bounds test) to its depth range, that
lights the G-buffer's pixels and adds diffuse and specular into a light buffer. The base pass (depth
test LEQUAL) reads the light buffer at each pixel, so it draws everything once more and each texture
is read once per pixel. Blended draws and materials without the light buffer stay forward: blended
ones get no point lights, the others get their light passes as in forward lighting. The light buffer
is A8R8G8B8 and holds up to twice full light; specular takes the light's mean colour.
*/
class Scene {
public:
	/*! \brief Creates an empty object. */
	Scene() = default;
	/*! \brief Releases everything, as release(). */
	~Scene();

	Scene(const Scene &) = delete;				/*!< \brief Not copyable. */
	Scene &operator=(const Scene &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Reserves the node pool, the render queue and the joint palette, and creates the
	textures bound for materials without maps.

	\param maxNodes Nodes at most.
	\param maxDraws Draws per frame at most.
	\param maxSkinJoints Joint matrices of all skinned draws of a frame at most, 48 bytes each.
	\return Result::Ok, ErrAlreadyInitialized, ErrInvalidArgument, ErrOutOfMemory, or an error of a
	texture or shader.
	*/
	Result init(u32 maxNodes = 1024, u32 maxDraws = 1024, u32 maxSkinJoints = 2048);

	/*! \brief Releases everything. The GPU must no longer draw the scene. */
	void release();

	/*! \brief Creates a node.

	\param parent The node it moves with; nullptr: a root node.
	\return The node; nullptr when the pool is exhausted.
	*/
	SceneNode *createNode(SceneNode *parent = nullptr);

	/*! \brief Destroys a node and all its descendants.

	\param node The node.
	*/
	void destroyNode(SceneNode *node);

	/*! \brief Prepares deferred lighting: creates its buffers and loads the scene's own shaders for
	it.

	The G-buffer and light buffer are render targets of the renderer's size, tiled, about 4 MB each
	at 960 x 1080, in two tile regions. With jobs also DeferredSpu's: the packed G-buffer (local,
	tiled: a third tile region), its copy and the light buffer the SPUs write in the renderer's host
	memory (about 4 MB each at 960 x 1080), and the light job, when there is room:
	deferredSpuReady(). The default RendererConfig::hostBufferSize is too small for that; 48 MB is
	enough.

	\param renderer The renderer; it must be initialized.
	\param jobs Optional: an initialized job queue, for DeferredSpu (the renderer's width must be a
	multiple of 64). It must outlive the scene's deferred lighting (release(), or the scene).
	\return Result::Ok, ErrNotInitialized (init() comes first), or an error of the targets or
	shaders.
	*/
	Result initDeferred(Renderer &renderer, SpuJobs *jobs = nullptr);

	/*! \brief Prepares shadows of the directional light (DirectionalLight::castShadows).

	Creates the shadow map, the cascades' maps side by side in one depth texture in RSX memory (4 MB
	per cascade at 1024, in a tile region of its own when one is free), and loads the shaders that
	draw into it. Shaders that declare shadowMap (the built-in Lit and LitSkinned) receive the
	shadows.

	\param renderer The renderer; it must be initialized.
	\param size A cascade's width and height; size * cascades at most 4096.
	\param cascades 1 to kMaxShadowCascades.
	\return Result::Ok, ErrNotInitialized (init() comes first), ErrInvalidArgument, or an error of
	the texture or shaders.
	*/
	Result initShadows(Renderer &renderer, u32 size = 1024, u32 cascades = 3);
	static constexpr u32 kMaxShadowCascades = 4;	/*!< \brief Shadow map cascades at most. */
	/*! \brief Returns whether initShadows() succeeded. */
	bool shadowsReady() const { return shadows_.ready; }

	/*! \brief Prepares shadows of spot lights (PointLight::castShadows).

	Creates the shadow maps side by side in one depth texture in RSX memory (1 MB per map at 512).
	Each frame the shadow-casting spot lights in view that cover the most of the screen get a map
	(the others are drawn unshadowed). Shaders that declare spotShadowMap (the built-in LitSpot
	family) receive the shadows; Deferred's light pass too, while DeferredSpu draws shadowed spots
	as forward passes, or on the SPUs with setSpotShadowsOnSpus().

	\param renderer The renderer; it must be initialized.
	\param size A map's width and height; size * maps at most 4096.
	\param maps 1 to kMaxSpotShadows.
	\return Result::Ok, ErrNotInitialized (init() comes first), ErrInvalidArgument, or an error of
	the texture or shaders.
	*/
	Result initSpotShadows(Renderer &renderer, u32 size = 512, u32 maps = 4);
	static constexpr u32 kMaxSpotShadows = 8;	/*!< \brief Spot shadow maps at most. */
	/*! \brief Returns whether initSpotShadows() succeeded. */
	bool spotShadowsReady() const { return spotShadows_.ready; }

	/*! \brief DeferredSpu: the SPUs light with the shadowed spot lights too, shadows included.

	A shadowed spot then costs the GPU no forward pass over all it reaches, only its map and a copy
	of it into main memory (0.18 ms at 512), and the SPUs more time. Objects outside deferred
	lighting keep their forward passes. Takes, per map of initSpotShadows(), size x size x 4 bytes
	more RSX memory and twice that in main memory; they are kept when it is turned off again.

	Worth it for a few spots that light much of the picture, while the SPUs have time left: with too
	many lights the GPU waits for them, and it all gets slower (\ref guide_lighting_spu_shadows).

	\param renderer The renderer.
	\param on Off by default.
	\return Result::Ok, ErrNotInitialized (initSpotShadows() and deferredSpuReady() come first), or
	an error of the textures.
	*/
	Result setSpotShadowsOnSpus(Renderer &renderer, bool on);
	/*! \brief Returns whether the SPUs draw the spot lights' shadows. */
	bool spotShadowsOnSpus() const { return spotShadows_.onSpus; }
	/*! \brief Returns whether initDeferred() prepared LightingMode::DeferredSpu too. */
	bool deferredSpuReady() const { return deferred_.spuReady; }

	/*! \brief Chooses how point and spot lights are drawn, from the next render() on.

	\param mode Deferred needs initDeferred() first, DeferredSpu deferredSpuReady() too.
	\return Result::Ok, or ErrNotInitialized when the mode was not prepared.
	*/
	Result setLightingMode(LightingMode mode);

	/*! \brief Returns how point and spot lights are drawn. */
	LightingMode lightingMode() const { return lightingMode_; }

	/*! \brief Has spot lights' forward passes shade only the pixels inside the cone.

	Each draws its cone into the stencil buffer first.

	\param on On by default; off for comparing.
	*/
	void setSpotMasks(bool on) { spotMasks_ = on; }

	/*! \brief Returns whether spot lights' forward passes are masked by their cones. */
	bool spotMasks() const { return spotMasks_ && maskReady_; }

	/*! \brief DeferredSpu: lights one pixel of each 2 x 2 block, for about a third of the SPU time.

	The SPUs fill in the other pixels from the lit ones around them, weighted by depth. Fine detail
	in the point and spot lights' highlights (normal maps) softens, and a surface narrower than 2
	pixels can take its light from the surface behind.

	\param on Off by default.
	*/
	void setHalfResolutionLights(bool on) { halfResLights_ = on; }

	/*! \brief Returns whether the SPUs light at half resolution. */
	bool halfResolutionLights() const { return halfResLights_; }

/*! \brief DeferredSpu, for comparing: the GPU lights the packed G-buffer instead of the SPUs.

NUCLEUS_PROFILE builds only (nucleus/profile.hpp): otherwise it does nothing, and the scene does not
load the shaders it needs.
*/
#ifdef NUCLEUS_PROFILE
	/*! \brief DeferredSpu, for comparing: the GPU lights the packed G-buffer instead of the SPUs.

	NUCLEUS_PROFILE builds only (profile.hpp): otherwise it does nothing, and the scene does not load
	the shaders it needs.

	\param on Off by default.
	*/
	void setSpuLightsOnGpu(bool on) { spuLightsOnGpu_ = on; }

	/*! \brief Returns whether the GPU lights DeferredSpu's G-buffer; false in builds without
	NUCLEUS_PROFILE.
	*/
	bool spuLightsOnGpu() const { return spuLightsOnGpu_; }
#else
	void setSpuLightsOnGpu(bool) {}
	bool spuLightsOnGpu() const { return false; }
#endif
	/*! \brief Debugging: writes the last rendered frame's deferred lighting to files. Outside a
	frame.

	It waits for the GPU (Renderer::finish()). The files, each named prefix and:

	 - light.argb: the light buffer, width x height u32 0xAARRGGBB (big-endian), rows top to
	   bottom (rgb = diffuse / 2, a = specular / 2). Lit by the SPUs, tiles without a surface are
	   not written and hold an older frame's values.
	 - gbuffer.half4: DeferredSpu's packed G-buffer the SPUs read, 8 bytes a pixel
	   (<tt>shaders/nucleus_gbuffer_packed.cgh</tt>).
	 - ao.argb: DeferredSpu with ambient occlusion, the AO buffer, width / 2 x height / 2 u32: r,
	   b the occlusion's complement (255: open), g the lights' share.
	 - lights.txt: DeferredSpu lit by the SPUs, "width height p00 p11 zFar", then a line per light
	   as the job got it: view x y z, 1 / range^2, r g b (colour * intensity / 2), their mean, the
	   cone (x y z w); without the shadowed spots (forward passes).

	\param renderer The renderer.
	\param prefix A directory and name start, such as "/host_root/tmp/lights-".
	\return Result::Ok; ErrInvalidArgument when the last frame was not deferred; ErrOutOfMemory;
	ErrFileWrite; ErrNotInBuild in builds without NUCLEUS_PROFILE (profile.hpp), where it does nothing.
	*/
	Result dumpLighting(Renderer &renderer, const char *prefix);

	/*! \brief Debugging: writes the last frame's shadow map (initShadows()) to files. Outside a
	frame.

	The files, each named prefix and:

	 - shadow.z24: (size * cascades) x size u32 (big-endian), depth in the top 24 bits, rows top
	   to bottom.
	 - shadow.txt: the receivers' constants (shadowX, shadowY, shadowZ, the 4 cascades, splits,
	   fade), the light view and the first cascade's projection.

	\param renderer The renderer.
	\param prefix A directory and name start, as for dumpLighting().
	\return As dumpLighting(); ErrInvalidArgument when the last frame drew no shadow map.
	*/
	Result dumpShadows(Renderer &renderer, const char *prefix);

	/*! \brief Updates the nodes' world matrices from their transforms; render() does so too. */
	void updateTransforms();

	/*! \brief Draws the scene. Inside a frame.

	\param renderer The renderer.
	\param camera What it is seen through.
	*/
	void render(Renderer &renderer, const Camera &camera);

	/*! \brief Sets the sky behind everything.

	It is seen along each pixel's direction where the frame drew nothing; after the opaque and
	alpha-tested objects, before the blended ones, so it costs only what shows of it.

	\param cubeMap A cube map (Texture::createCube, Texture::createCubeHalf, Textures::createSky);
	not owned: keep it while it is set. nullptr (the default): the renderer's clear colour.
	\param intensity Times the cube map.
	*/
	void setSky(const Texture *cubeMap, f32 intensity = 1.0f);

	/*! \brief Returns the sky's cube map, nullptr without one. */
	const Texture *sky() const { return sky_; }

	/*! \brief Sets the environment reflected by materials with an envShader (BuiltinShaders LitEnv
	and its twins).

	They are drawn with it instead of their shader while one is set. It is looked up along each
	pixel's mirror direction, times the material's specular colour and the strength, blurred by
	shininess (the mip level whose texels are about as wide as the highlight; at most 2 x 2 texels a
	face). Those shaders also take the ambient light from above and below (Lighting::ambientGround).

	\param cubeMap A cube map in world space (usually the sky's, in 8 bits: half-float taps cost
	four times as much); not owned: keep it while it is set. nullptr (the default): no reflection,
	and every material draws with its shader.
	\param strength Times the reflection.
	*/
	void setEnvironment(const Texture *cubeMap, f32 strength = 1.0f);

	/*! \brief Returns the environment's cube map, nullptr without one. */
	const Texture *environment() const { return env_; }

	/*! \brief Ambient occlusion's settings (setAmbientOcclusion()). */
	struct AmbientOcclusion {
		f32 radius = 1.0f;		/*!< \brief How far around a surface geometry counts, in view units. */
		f32 strength = 1.0f;	/*!< \brief Scales the darkening. */
		f32 bias = 0.05f;		/*!< \brief The cosine to the normal a sample must exceed. */

		/*! \brief How much of it applies to the point and spot lights: 0 not at all, 1 fully.

		Not physical, but where ambient light is weak AO shows mostly there.
		*/
		f32 direct = 0.5f;
	};

	/*! \brief Sets ambient occlusion, in DeferredSpu lit by the SPUs (the other modes leave it
	out).

	AO jobs on the SPUs, after the light jobs, work out at half the resolution how much of the
	surroundings the geometry hides above each pixel's surface (12 samples a pixel, from the packed
	G-buffer). The lit shaders multiply the ambient light and the environment's reflection by it.

	\param ao The settings, copied; nullptr (the default): off.
	*/
	void setAmbientOcclusion(const AmbientOcclusion *ao);

	/*! \brief Returns whether ambient occlusion is set. */
	bool ambientOcclusion() const { return aoOn_; }

	static constexpr u32 kMaxParticleSystems = 8;	/*!< \brief Particle systems at most. */

	/*! \brief Adds a particle system for the scene to step and draw.

	Its SPU jobs are submitted at the start of render(); it is drawn after the blended objects, in
	the order added.

	\param system The system; not owned: remove it before releasing it.
	\return False when full or already added.
	*/
	bool addParticles(ParticleSystem *system);

	/*! \brief Removes a particle system.

	\param system The system.
	*/
	void removeParticles(ParticleSystem *system);

	static constexpr u32 kMaxDecals = 64;	/*!< \brief Decals at most. */

	/*! \brief Adds a decal.

	Decals are drawn over the lit opaque and alpha-tested objects, before the blended ones, in the
	order added.

	\param decal The decal; not owned: change it freely between frames, remove it before it goes.
	\return False when full or already added.
	*/
	bool addDecal(const Decal *decal);

	/*! \brief Removes a decal.

	\param decal The decal.
	*/
	void removeDecal(const Decal *decal);

	/*! \brief Returns the lights for every lit shader the scene draws; change them freely between
	frames.
	*/
	Lighting &lighting() { return lighting_; }

	/*! \brief Returns the scene's lights. */
	const Lighting &lighting() const { return lighting_; }

	/*! \brief Returns what the last render() did. */
	const SceneStats &stats() const { return stats_; }
	/*! \brief Returns the size of the node pool. */
	u32 capacity() const { return capacity_; }

private:
	enum Layer : u8 {
		LayerOpaque,
		LayerAlphaTest,	// after the opaque layer, so its pixels can be depth-rejected early
		LayerBlended,	// AlphaBlend and Additive, back to front
	};

	struct DrawItem {
		u64 key;		// within the layer
		u8 layer;
		const SceneNode *node;
		f32 centre[3];	// world bounding sphere, for the light passes
		f32 radius;
		u32 palette;	// skinned: first row in palette_
		u32 jointCount;	// 0: not skinned
		bool deferred;	// lit through the G-buffer and light buffer
		u64 relief;		// ... and under these decals with relief (bits of relief_): takes the G-buffer's normal there
	};

	void link(SceneNode *node, SceneNode *parent);
	void unlink(SceneNode *node);
	void updateNode(SceneNode *node, const Matrix4 &parentWorld, bool parentChanged);
	void collect(const SceneNode *node, const class Frustum &frustum, const class Frustum *lightFrustum,
				 const Matrix4 &view);
	bool prepareShadows(const Camera &camera, const Matrix4 &view);
	void drawShadowMap(Renderer &renderer);
	void releaseShadows();
	void prepareSpotShadows(const Matrix4 &view, const class Frustum &frustum);
	void drawSpotShadowMaps(Renderer &renderer);
	const Texture &spotShadowMap(const Renderer &renderer) const;
	void releaseSpotShadows();
	bool spotCaster(const Point3 &centre, f32 radius) const;
	static void skinBounds(const SceneNode *node, const Mesh &mesh, Point3 &centre, f32 &radius);
	static void writePalette(const SceneNode *node, const Mesh &mesh, Vector4 *rows);
	// The base pass: the opaque and alpha-tested layers and the background, or (blended) what goes
	// over them once they are lit: the blended layer, the particles.
	void drawQueue(Renderer &renderer, const Camera &camera, bool blended);
	void drawDecals(Renderer &renderer, const Camera &camera, const class Frustum &frustum);
	void drawLightPasses(Renderer &renderer, const Camera &camera, const class Frustum &frustum);
	void drawGBuffer(Renderer &renderer, const Camera &camera);
	void drawDeferredLights(Renderer &renderer, const Camera &camera, const class Frustum &frustum);
	Result initDeferredSpu(Renderer &renderer, SpuJobs *jobs);
	void releaseDeferredSpu();
	// DeferredSpu: waits for the jobs of the frame two back (their descriptors are reused) and
	// takes their stats; false when they did not finish (the mode is then given up).
	bool beginSpuFrame(Renderer &renderer);
	// Queues the frame's light jobs; the GPU then waits for them. False when they could not be
	// queued (the GPU is let through, the mode given up).
	bool submitLightJobs(Renderer &renderer, const Camera &camera, const class Frustum &frustum, u32 value);
	void releaseDeferred();
	// alphaScale multiplies the material's diffuse alpha (the MRT G-buffer's discard).
	void drawItem(gcmContextData *context, ShaderProgram &shader, const DrawItem &item, const Matrix4 &view,
				  const Matrix4 &projection, const Material *&boundMaterial, Renderer &renderer,
				  f32 alphaScale = 1.0f, bool drawMesh = true) const;
	// Render state that follows the material: blend, alpha test, culling. Set only on change.
	struct MaterialState {
		BlendMode blend = BlendMode::Opaque;
		u32 alphaRef = 0;
		bool doubleSided = false;
	};
	// A spot light's cone (apex at world, along axis, half angle outer, length range) into the
	// stencil buffer: non-zero where a visible surface lies inside it (two-sided, z-fail, so
	// the camera may be inside); the passes after it shade only there. endSpotMask: back off.
	void beginSpotMask(Renderer &renderer, const Matrix4 &viewProj, const Point3 &world, const Vector3 &axis,
					   f32 outer, f32 range, MaterialState &state);
	void endSpotMask(Renderer &renderer);
	static void applyBlend(gcmContextData *context, BlendMode blend);
	// cutoff < 0: alpha test off.
	static void applyAlphaTest(Renderer &renderer, f32 cutoff, MaterialState &state);
	static void applyCulling(Renderer &renderer, bool doubleSided, MaterialState &state);
	static f32 alphaTestCutoff(const Material &material)
	{
		return material.blend == BlendMode::AlphaTest ? material.alphaCutoff : -1.0f;
	}
	static void resetMaterialState(Renderer &renderer, MaterialState &state);
	void prepareLights(const Camera &camera, const Matrix4 &view);
	void uploadLights(gcmContextData *context, const ShaderProgram &shader) const;

	// Ambient and directional light in view space for the current frame, as the base pass
	// fragment constants take them.
	struct FrameLights {
		f32 ambient[4];		// Lighting::ambient
		f32 ambientMean[4];	// the mean of ambient and ambientGround (shaders taking ambientUp)
		f32 ambientUp[4];	// half their difference
		f32 env[3][4];		// view space -> world space rows; env[0][3]: reflection strength
		f32 dirDirection[4];
		f32 dirColor[4];
		f32 deferredParams[4];	// P00, P11, (P22 - 1) / 2, P23 / 2
		// Shadows (zero without, shaders/nucleus_lit.fcg): view space -> light space x /
		// cascades, y (texture orientation) and depth; the first two cascades' scale and atlas
		// offset x, y, then the change to the third and fourth, in w the first one's normal offset
		// and each one's change from the one before; view distance -> how far into cascades 1-3;
		// the distance fade.
		f32 shadowX[4], shadowY[4], shadowZ[4];
		f32 shadowCascade[kMaxShadowCascades][4];
		f32 shadowSplits[4];
		// For shaders reading one cascade a pixel: each one's change from the one before, laid out as
		// the first's shadowCascade; the view distances where cascades 1-3 begin.
		f32 shadowStep[kMaxShadowCascades - 1][4];
		f32 shadowDistances[4];
		f32 shadowFade[4];
	};
	// Shadows (initShadows): the map, the shaders drawing into it (Unlit: its alpha for the
	// alpha test), and this frame's light view and projection.
	struct Shadows {
		Texture map;	// cascades maps of size x size, side by side
		ShaderProgram caster[2];	// + 1: skinned
		u32 size = 0;
		u32 cascades = 0;
		Matrix4 view = Matrix4::identity();
		Matrix4 projection[kMaxShadowCascades];
		Matrix4 bounds = Matrix4::identity();	// all cascades: for collecting the casters
		bool ready = false;
	};
	Shadows shadows_;
	// Spot light shadows (initSpotShadows): the maps side by side, this frame's shadowed spots.
	struct SpotShadows {
		Texture map;
		Texture odd;		// setSpotShadowsOnSpus: odd frames' maps
		Texture host[2];	// ... and the SPUs' copies in main memory, by frame index % 2
		bool onSpus = false;
		bool copied = false;		// this frame's maps are copied
		ShaderProgram caster[2];	// + 1: skinned
		u32 size = 0;
		u32 maps = 0;
		bool ready = false;
		u32 count = 0;				// this frame's
		Matrix4 view[kMaxSpotShadows];
		Matrix4 projection[kMaxSpotShadows];
		f32 centre[kMaxSpotShadows][4];	// the sphere around the cone: xyz, radius (casters)
		f32 rows[kMaxSpotShadows][4][4];	// view space -> the map (spotShadowX-W)
		f32 params[kMaxSpotShadows][4];		// spotShadowParams
	};
	SpotShadows spotShadows_;
	s8 spotShadowSlot_[kMaxPointLights];	// this frame: the light's map, -1 none
	bool shadowFrame_ = false;	// this frame draws the shadow map
	bool mixFrame_ = false;		// ... and its cascades are mixed
	// The built-in Lit shaders that read one cascade a pixel, loaded when first needed: a vertex and
	// a fragment program's. In frames without mixing they are drawn with instead (sunShader()).
	struct OneCascade {
		const void *vertex = nullptr, *fragment = nullptr;
		ShaderProgram program;	// not valid: could not be loaded
	};
	static constexpr u32 kMaxOneCascade = 18;	// 10 fragment programs, 8 of them also skinned
	OneCascade oneCascade_[kMaxOneCascade];
	u32 oneCascadeCount_ = 0;
	ShaderProgram *sunShader(ShaderProgram *shader);
	DrawItem *casters_ = nullptr;	// [maxDraws_]: the shadow map's draws
	u32 casterCount_ = 0;

	SceneNode *nodes_ = nullptr;
	u32 capacity_ = 0;
	SceneNode *freeList_ = nullptr;
	SceneNode *firstRoot_ = nullptr;

	DrawItem *draws_ = nullptr;
	u32 maxDraws_ = 0;
	u32 drawCount_ = 0;
	u32 foreignCount_ = 0;	// of them opaque ones with no normals in the G-buffer (deferred modes)

	Vector4 *palette_ = nullptr;	// 3 rows per joint
	u32 paletteRows_ = 0;
	u32 paletteUsed_ = 0;

	Lighting lighting_;
	FrameLights frameLights_ = {};
	Texture white_;		// 1 x 1, bound for materials without a diffuse map
	Texture flat_;		// 1 x 1 flat normal, bound for normal-mapped shaders without a map
	Texture red_;		// 1 x 1 (1, 0, 0, 0), bound for ground shaders without a weight map
	Mesh maskCone_;				// spot masks: a closed cone, apex (0, 0.5, 0), base radius 1 at y = -0.5
	ShaderProgram maskShader_;	// Unlit, drawn with colour writes off
	// The scene target's background (Renderer::setSceneTarget): the renderer's clear colour on a
	// far-plane quad where nothing was drawn, after the opaque and alpha-tested layers.
	ShaderProgram backgroundShader_;	// PostFill
	Mesh backgroundQuad_;
	bool backgroundReady_ = false;
	u32 baseDepthFunc_ = GCM_LESS;		// the base pass's depth test (LEQUAL after a G-buffer)
	void drawBackground(Renderer &renderer, MaterialState &state, const Matrix4 &view, const Matrix4 &projection);
	void drawParticles(Renderer &renderer, MaterialState &state, const Matrix4 &view, const Matrix4 &projection);
	// What both decal shaders take: decalSize, decalCamera, decalScale, decalFade.
	struct DecalShader {
		ShaderProgram program;
		rsxProgramConst *consts[4] = {};
		rsxProgramConst *axes[3] = {};	// decalAxisX-Z, those it has
		s32 depthUnit = -1;
	};
	static Result loadDecalShader(DecalShader &shader, u32 id);
	void beginDecals(Renderer &renderer, DecalShader &shader);
	void endDecals(Renderer &renderer);
	void setDecal(gcmContextData *ctx, const DecalShader &shader, const Decal &decal, const Camera &camera) const;
	struct PixelRect {
		u32 x, y, w, h;
	};
	void prepareRelief(const class Frustum &frustum, const Camera &camera, const Renderer &renderer);
	u64 underRelief(const Point3 &centre, f32 radius) const;
	bool normalsUnder(const Decal &decal) const;
	const Texture &gbufferNormals(const Renderer &renderer) const;
	bool reliefPart(const DrawItem &item, const Matrix4 &view, const Matrix4 &projection, const Renderer &renderer,
					PixelRect &part) const;
	static void drawAround(Renderer &renderer, const Mesh &mesh, const PixelRect &whole, const PixelRect &part);
	void drawDecalRelief(Renderer &renderer, const Camera &camera);
	ShaderProgram *reliefShader(ShaderProgram *shader, const DrawItem &item);

	const Decal *decals_[kMaxDecals] = {};
	u32 decalCount_ = 0;
	Mesh decalBox_;					// a unit cube
	DecalShader decalShader_;		// Decal; not valid: no decals
	const Decal *relief_[kMaxDecals] = {};	// this frame's decals with relief, in view
	u32 reliefCount_ = 0;
	PixelRect reliefRects_[kMaxDecals];	// the pixels their boxes cover, at most
	ShaderProgram skyShader_;	// Sky
	rsxProgramConst *skyMatrix_ = nullptr;
	rsxProgramConst *skyParams_ = nullptr;
	s32 skyUnit_ = -1;
	bool skyReady_ = false;
	const Texture *sky_ = nullptr;
	f32 skyIntensity_ = 1.0f;
	const Texture *env_ = nullptr;
	f32 envStrength_ = 1.0f;
	Texture blackCube_;	// bound as envMap without an environment
	f32 envLod(f32 shininess) const;
	ShaderProgram *baseShader(const Material &material) const
	{
		return env_ && material.envShader && material.envShader->valid() ? material.envShader : material.shader;
	}
	bool maskReady_ = false;
	bool spotMasks_ = true;
	Texture black_;		// 1 x 1, all zero: the light buffer in forward lighting

	// Deferred lighting resources (initDeferred).
	struct Deferred {
		Texture normal;		// G-buffer: normal (its length: shininess), alpha
		Texture lightBuffer;	// point light sum
		ShaderProgram gbuffer[8];	// + 1: alpha-tested, + 2: skinned, + 4: normal-mapped
		DecalShader reliefDecal;
		DecalShader normalsDecal;	// Decal with the G-buffer's normals
		ShaderProgram relief[4];	// base pass from the stored normal: + 1: skinned, + 2: environment
		ShaderProgram lightShader;
		ShaderProgram spotShader;	// lightShader for spot lights (same texture units)
		ShaderProgram spotShadowShader;	// ... for shadowed spot lights
		s32 spotShadowUnit = -1;		// its spotShadowMap
		Mesh quad;			// full screen, in clip space
		s32 normalUnit = -1;
		s32 depthUnit = -1;
		bool ready = false;
		// DeferredSpu: the packed G-buffer (nucleus_gbuffer_packed.cgh), its copies in host
		// memory (linear, by frameIndex % 2: the GPU draws frame N + 1's while the SPUs light
		// frame N) and their shaders. Two are enough however far the CPU runs ahead: frame
		// N + 2's copy and light jobs follow frame N's second part on the GPU.
		Texture packed;
		Texture packedHost[2];
		ShaderProgram gbufferPacked[8];	// + 1: alpha-tested, + 2: skinned, + 4: normal-mapped
		ShaderProgram clearPackedShader;	// clears it (no clear command for float targets)
		ShaderProgram lightPackedShader;	// the GPU's light pass from it (setSpuLightsOnGpu, debug)
		ShaderProgram spotPackedShader;		// ... for spot lights
		DecalShader reliefDecalPacked;
		DecalShader normalsDecalPacked;	// as normalsDecal
		ShaderProgram reliefPacked[4];	// as relief
		ShaderProgram reliefSpot[2];	// the shadowed spots' forward pass; + 1: skinned
		s32 packedUnit = -1;
		bool spuReady = false;
		// The light job, on the application's queue. Its descriptors, light lists and counters
		// live in spuMemory (heap: SPU DMA does not reach PPU stacks), one set per frame in flight
		// (the CPU writes them, by frameIndex % kLightSets).
		static constexpr u32 kLightSets = 3;	// Renderer::kFramesInFlight
		Texture lightHost[2];	// the light buffers the SPUs write, as packedHost
		Texture aoHost[2];		// ... the AO buffers (half the size), as packedHost
		SpuProgram aoProgram;
		SpuJob *aoJobs = nullptr;	// [kLightSets][aoJobsPerFrame], after lightJobs
		u32 aoJobsPerFrame = 0;
		u32 aoRows = 0;			// half-resolution rows a job (the last one fewer)
		u32 aoScratch = 0;
		SpuJobs *jobs = nullptr;
		SpuProgram lightProgram;
		SpuProgram gateProgram;		// the label job
		SpuJob *gateJobs = nullptr;	// [kLightSets], after aoJobs: waits for the G-buffer copy
		SpuFence fences[kLightSets];
		void *spuMemory = nullptr;
		SpuJob *lightJobs = nullptr;					// [kLightSets][2 parts][jobsPerPart]
		u8 *lightLists = nullptr;	// [kLightSets][kLightListBytes]
		struct ::NucleusLightCounters *counters = nullptr;	// [kLightSets]
		struct ::NucleusLabelReport *gateReports = nullptr;	// [kLightSets]
		u32 tilesX = 0;
		u32 tiles = 0;
		u32 jobsPerPart = 0;		// of the tiles' parts, see submitLightJobs
		bool setUsed[kLightSets] = {};	// the set's jobs ran (its counters hold a frame)
		// The last frame's light jobs, for dumpLighting.
		u32 lastSet = 0;
		u32 lastBuffer = 0;
		u32 lastLightCount = 0;
		f32 lastP00 = 0.0f, lastP11 = 0.0f, lastZFar = 0.0f;
	};
	Deferred deferred_;
	LightingMode lightingMode_ = LightingMode::Forward;
	bool deferredFrame_ = false;	// this frame renders deferred
	bool spuFrame_ = false;			// ... with the main-memory G-buffer (DeferredSpu)
	bool spuLightsOnGpu_ = false;	// DeferredSpu lit by the GPU (setSpuLightsOnGpu)
	bool halfResLights_ = false;	// setHalfResolutionLights
	AmbientOcclusion ao_;
	bool aoOn_ = false;
	ParticleSystem *particles_[kMaxParticleSystems] = {};
	u32 particleCount_ = 0;
	bool aoFrame_ = false;			// this frame's AO jobs were queued
	bool lastAo_ = false;			// ... the last rendered frame's (dumpLighting)
	// The last frame's light buffer, and whether it was a DeferredSpu frame lit by the SPUs
	// (dumpLighting).
	const Texture *lastLightBuffer_ = nullptr;
	bool lastSpuFrame_ = false;
	bool lastSpuLit_ = false;

	SceneStats stats_;
};

} // namespace nucleus

#endif
