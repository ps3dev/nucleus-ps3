#ifndef NUCLEUS_SCENE_HPP
#define NUCLEUS_SCENE_HPP

#include <ppu-types.h>
#include <rsx/gcm_sys.h>

#include <nucleus/light.hpp>
#include <nucleus/material.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/shader.hpp>
#include <nucleus/texture.hpp>
#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

class Camera;
class Material;
class Mesh;
class Renderer;
class ShaderProgram;

// A transform in the scene hierarchy, optionally drawing a mesh with a material.
// Nodes live in their Scene's fixed pool: create and destroy them through the Scene.
class SceneNode {
public:
	void setPosition(const Vector3 &p) { position_ = p; dirty_ = true; }
	void setRotation(const Quat &q) { rotation_ = normalize(q); dirty_ = true; }
	void setScale(const Vector3 &s) { scale_ = s; dirty_ = true; }
	void setScale(f32 s) { setScale(Vector3(s)); }

	const Vector3 &position() const { return position_; }
	const Quat &rotation() const { return rotation_; }
	const Vector3 &scale() const { return scale_; }

	// Mesh and material are not owned; they must outlive the node's use. nullptr: draws nothing.
	void setRenderable(const Mesh *mesh, const Material *material) { mesh_ = mesh; material_ = material; }
	const Mesh *mesh() const { return mesh_; }
	const Material *material() const { return material_; }

	// Skinning: the nodes the joints of the node's mesh refer to (MeshJoint::node indexes this
	// array; for a Model instance, the nodes array instantiate() filled, which it sets).
	// Kept by pointer: the array must stay valid while the node is drawn. A skinned mesh drawn
	// with a skinning shader follows the current pose of those nodes; without the array it
	// stays in its bind pose.
	void setSkin(SceneNode *const *joints) { skin_ = joints; }
	SceneNode *const *skin() const { return skin_; }

	// Hidden nodes skip drawing, together with their children.
	void setVisible(bool visible) { visible_ = visible; }
	bool visible() const { return visible_; }

	SceneNode *parent() const { return parent_; }

	// World matrix as of the last Scene::updateTransforms (Scene::render calls it).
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

struct SceneStats {
	u32 nodes = 0;		// nodes in use
	u32 candidates = 0;	// renderable, visible nodes tested against the frustum
	u32 culled = 0;		// rejected by the frustum test
	u32 drawn = 0;		// queued and drawn
	u32 dropped = 0;	// visible but beyond the render queue (or joint palette) capacity
	u32 skinned = 0;	// drawn draws that were skinned
	u32 joints = 0;		// joint matrices computed for them
	u32 lightPasses = 0;	// point lights that drew a pass (reached the view and an object)
	u32 lightDraws = 0;		// draws in those passes
	u32 gbufferDraws = 0;	// deferred lighting: draws in the G-buffer pass
	u32 deferredLights = 0;	// deferred lighting: point lights drawn into the light buffer
	// GPU time of render()'s passes, ms, from Renderer GPU marks 1-4 (so of the frame the GPU
	// finished last, kFramesInFlight frames old); negative where that frame had no such pass.
	f32 gpuGBufferMs = -1.0f;	// G-buffer pass
	f32 gpuLightsMs = -1.0f;	// deferred light pass
	f32 gpuShadingMs = -1.0f;	// base pass and forward light passes
	f32 gpuTotalMs = -1.0f;		// all of render()'s drawing
};

enum class LightingMode : u8 {
	Forward,	// point lights: one additive pass over the objects each light reaches
	Deferred,	// point lights: summed per pixel from a G-buffer (light pre-pass)
};

// Owns a fixed pool of nodes and a render queue; nothing is allocated after init().
//
// render(): update world matrices -> move the lights into view space -> frustum-cull bounding
// spheres (a skinned mesh's from its joints' current positions) and compute the joint
// matrices of skinned draws -> sort draws into layers: opaque, then alpha-tested (both by shader, material,
// front-to-back depth), then blended (back to front only) -> base pass: draw, binding each
// shader and material once per run; a shader that declares the ambient / directional light
// constants gets them each frame right before it is bound -> point light passes (opaque and
// alpha-tested objects only).
//
// Point lights (multi-pass forward): for each enabled point light whose sphere is in view, the
// objects its sphere reaches are drawn again with their material's lightShader, blended
// additively (ONE, ONE) with depth test LEQUAL and depth writes off, so only the surfaces the
// base pass left visible receive light. A scissor rectangle around the light's sphere limits
// the pass to the pixels it can reach. The light goes in as vertex constants, so no fragment
// ucode is patched per light.
//
// Deferred lighting (LightingMode::Deferred, after initDeferred): a light pre-pass. The opaque
// and alpha-tested draws whose material shader reads the light buffer (built-in Lit and
// LitSkinned) first go through a G-buffer pass, with the same vertex programs: one render target
// gets the view-space normal and the shininess, the depth buffer their depth. Each point light
// in view then draws a full-screen quad, cut to its screen rectangle and (depth bounds test) to
// its depth range, that lights the G-buffer's pixels and adds diffuse and specular into a light
// buffer. The base pass (depth test LEQUAL) reads the
// light buffer at each pixel, so it draws everything once more and each texture is read once
// per pixel. Blended draws and materials without the light buffer stay forward: blended ones
// get no point lights, the others get their light passes as in forward lighting. The light
// buffer is A8R8G8B8 and holds up to twice full light; specular takes the light's mean colour.
class Scene {
public:
	Scene() = default;
	~Scene();

	Scene(const Scene &) = delete;
	Scene &operator=(const Scene &) = delete;

	// Reserves the node pool, the render queue and the joint palette (the joint matrices of
	// all skinned draws of a frame, 48 bytes each), and creates the 1 x 1 white texture bound
	// for materials without a diffuse map.
	Result init(u32 maxNodes = 1024, u32 maxDraws = 1024, u32 maxSkinJoints = 2048);
	void release();

	// nullptr when the pool is exhausted. parent nullptr: a root node.
	SceneNode *createNode(SceneNode *parent = nullptr);
	// Destroys the node and all its descendants.
	void destroyNode(SceneNode *node);

	// Deferred lighting: creates the G-buffer and light buffer (render targets of the
	// renderer's size, tiled, about 4 MB each at 960 x 1080; two tile regions) and loads the scene's own shaders for
	// it. After init(); the renderer must be initialized.
	Result initDeferred(Renderer &renderer);
	// Deferred needs initDeferred first (ErrNotInitialized otherwise). Takes effect at the
	// next render().
	Result setLightingMode(LightingMode mode);
	LightingMode lightingMode() const { return lightingMode_; }

	void updateTransforms();
	void render(Renderer &renderer, const Camera &camera);

	// Lights for every lit shader the scene draws; change them freely between frames.
	Lighting &lighting() { return lighting_; }
	const Lighting &lighting() const { return lighting_; }

	const SceneStats &stats() const { return stats_; }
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
	};

	void link(SceneNode *node, SceneNode *parent);
	void unlink(SceneNode *node);
	void updateNode(SceneNode *node, const Matrix4 &parentWorld, bool parentChanged);
	void collect(const SceneNode *node, const class Frustum &frustum, const Matrix4 &view);
	static void skinBounds(const SceneNode *node, const Mesh &mesh, Point3 &centre, f32 &radius);
	static void writePalette(const SceneNode *node, const Mesh &mesh, Vector4 *rows);
	void drawQueue(Renderer &renderer, const Camera &camera);
	void drawLightPasses(Renderer &renderer, const Camera &camera, const class Frustum &frustum);
	void drawGBuffer(Renderer &renderer, const Camera &camera);
	void drawDeferredLights(Renderer &renderer, const Camera &camera, const class Frustum &frustum);
	void releaseDeferred();
	void drawItem(gcmContextData *context, ShaderProgram &shader, const DrawItem &item, const Matrix4 &view,
				  const Matrix4 &projection, const Material *&boundMaterial, Renderer &renderer) const;
	// Render state that follows the material: blend, alpha test, culling. Set only on change.
	struct MaterialState {
		BlendMode blend = BlendMode::Opaque;
		u32 alphaRef = 0;
		bool doubleSided = false;
	};
	static void applyBlend(gcmContextData *context, BlendMode blend);
	// cutoff < 0: alpha test off.
	static void applyAlphaTest(gcmContextData *context, f32 cutoff, MaterialState &state);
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
		f32 ambient[4];
		f32 dirDirection[4];
		f32 dirColor[4];
		f32 deferredParams[4];	// P00, P11, (P22 - 1) / 2, P23 / 2
	};

	SceneNode *nodes_ = nullptr;
	u32 capacity_ = 0;
	SceneNode *freeList_ = nullptr;
	SceneNode *firstRoot_ = nullptr;

	DrawItem *draws_ = nullptr;
	u32 maxDraws_ = 0;
	u32 drawCount_ = 0;

	Vector4 *palette_ = nullptr;	// 3 rows per joint
	u32 paletteRows_ = 0;
	u32 paletteUsed_ = 0;

	Lighting lighting_;
	FrameLights frameLights_ = {};
	Texture white_;		// 1 x 1, bound for materials without a diffuse map
	Texture black_;		// 1 x 1, all zero: the light buffer in forward lighting

	// Deferred lighting resources (initDeferred).
	struct Deferred {
		Texture normal;		// G-buffer: normal (its length: shininess), alpha
		Texture lightBuffer;	// point light sum
		ShaderProgram gbuffer[4];	// + 1: alpha-tested, + 2: skinned
		ShaderProgram lightShader;
		Mesh quad;			// full screen, in clip space
		s32 normalUnit = -1;
		s32 depthUnit = -1;
		bool ready = false;
	};
	Deferred deferred_;
	LightingMode lightingMode_ = LightingMode::Forward;
	bool deferredFrame_ = false;	// this frame renders deferred

	SceneStats stats_;
};

} // namespace nucleus

#endif
