#ifndef NUCLEUS_MODEL_HPP
#define NUCLEUS_MODEL_HPP

#include <ppu-types.h>

#include <nucleus/material.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/result.hpp>
#include <nucleus/texture.hpp>

namespace nucleus {

class Scene;
class SceneNode;
class ShaderProgram;

struct ModelOptions {
	// Set on every lit material of the model. shader is required; lightShader nullptr: no point
	// lights (e.g. Lit and LitPoint, or Unlit and nullptr).
	ShaderProgram *shader = nullptr;
	ShaderProgram *lightShader = nullptr;
	// For materials marked unlit (glTF KHR_materials_unlit), without point lights. nullptr:
	// they are drawn like the others.
	ShaderProgram *unlitShader = nullptr;
	// The same three for the materials of skinned meshes: skinning shaders (e.g. LitSkinned,
	// LitPointSkinned, UnlitSkinned). The converter gives skinned meshes materials of their
	// own. skinnedShader nullptr: skinned meshes use the shaders above and stay in their bind
	// pose.
	ShaderProgram *skinnedShader = nullptr;
	ShaderProgram *skinnedLightShader = nullptr;
	ShaderProgram *skinnedUnlitShader = nullptr;
	// For the materials with a normal map (glTF normalTexture; the converter gives their
	// meshes tangents), plain and skinned: normal-mapped shaders (e.g. LitNormalMap,
	// LitPointNormalMap, LitNormalMapSkinned, LitPointNormalMapSkinned). nullptr: those
	// materials use the shaders above and their normal maps are not used.
	ShaderProgram *normalMapShader = nullptr;
	ShaderProgram *normalMapLightShader = nullptr;
	ShaderProgram *skinnedNormalMapShader = nullptr;
	ShaderProgram *skinnedNormalMapLightShader = nullptr;
	// The spot light passes (Material::spotShader) beside each light shader above (e.g. LitSpot,
	// LitSpotSkinned, LitSpotNormalMap, LitSpotNormalMapSkinned). nullptr: spot lights through
	// the light shader.
	ShaderProgram *spotShader = nullptr;
	ShaderProgram *skinnedSpotShader = nullptr;
	ShaderProgram *normalMapSpotShader = nullptr;
	ShaderProgram *skinnedNormalMapSpotShader = nullptr;
	// For the embedded textures: mipmaps, layout and maxAnisotropy. Filter and wrap modes come
	// from the file (the glTF samplers).
	TextureOptions textureOptions;
};

// A model from a .nmdl file (made by tools/nmdlconv.py from a glTF 2.0 model): the node
// hierarchy of the glTF scene, meshes in RSX memory, each drawn with one of the model's
// materials, the materials' textures, and the scene's node animations. Skinned meshes follow
// joints, which are nodes of the model: animating those nodes bends the mesh. The model owns all of
// them; instantiate() adds it to a scene, as often as needed (the instances share the meshes,
// materials and textures; AnimationPlayer animates one instance).
// Release the model only after the nodes that draw it are gone and the GPU is done with it
// (onShutdown, or after Renderer::finish).
class Model {
public:
	static constexpr u32 kMaxMeshes = 4096;
	static constexpr u32 kMaxMaterials = 1024;
	static constexpr u32 kMaxNodes = 4096;
	static constexpr u32 kMaxAnimations = 1024;
	static constexpr u32 kMaxChannels = 16384;
	static constexpr u32 kMaxNameLength = 31;

	Model() = default;
	~Model();

	Model(const Model &) = delete;
	Model &operator=(const Model &) = delete;

	// .nmdl data in memory (e.g. linked in with bin2o), 4-byte aligned; read during the call.
	Result load(const void *data, u32 size, const ModelOptions &options);
	// Reads a whole .nmdl file.
	Result loadFile(const char *path, const ModelOptions &options);
	void release();

	bool valid() const { return meshes_ != nullptr; }
	u32 meshCount() const { return meshCount_; }
	const Mesh &mesh(u32 i) const { return meshes_[i]; }
	// Material of mesh i, as an index into material().
	u32 meshMaterial(u32 i) const { return meshMaterial_[i]; }
	u32 materialCount() const { return materialCount_; }
	// Change freely, e.g. the shader or blend mode; every instance uses the change.
	Material &material(u32 i) { return materials_[i]; }
	const Material &material(u32 i) const { return materials_[i]; }
	u32 textureCount() const { return textureCount_; }
	u32 vertexCount() const;
	u32 triangleCount() const;

	// The nodes of the model, parents before their children.
	u32 nodeCount() const { return nodeCount_; }
	const char *nodeName(u32 i) const { return nodes_[i].name; }
	// Index of node i's parent, -1 for a root node of the model.
	s32 nodeParent(u32 i) const { return nodes_[i].parent; }
	// The first node with this name, -1 when there is none.
	s32 findNode(const char *name) const;

	// Creates an instance under parent (nullptr: at the scene root) and returns its root node;
	// move, rotate and scale that node. Below it are the model's nodes with their transforms;
	// a node with one mesh draws it, one with several gets a child node per mesh. nodes, when
	// given, holds nodeCount() entries and receives the scene node of every model node (e.g.
	// nodes[findNode("Rotor")] to turn a part). nullptr when the scene's pool is full (the nodes
	// made so far are destroyed again). Scene::destroyNode(root) removes the instance.
	// Skinned meshes follow their joints through nodes (SceneNode::setSkin): it must stay
	// valid while the instance is drawn. Without it they stay in their bind pose.
	SceneNode *instantiate(Scene &scene, SceneNode *parent = nullptr, SceneNode **nodes = nullptr) const;

	// Animations: each moves some of the model's nodes (translation, rotation, scale) over
	// time; nodes it does not move keep their transforms.
	u32 animationCount() const { return animationCount_; }
	const char *animationName(u32 i) const { return animations_[i].name; }
	// Seconds, the time of its last key.
	f32 animationDuration(u32 i) const { return animations_[i].duration; }
	// The first animation with this name, -1 when there is none.
	s32 findAnimation(const char *name) const;
	// Sets the transforms animation moves to their values at time (seconds, clamped to
	// 0..duration) on the instance whose scene nodes are nodes (nodeCount() entries, as
	// instantiate() fills them). AnimationPlayer does this every frame.
	void applyAnimation(u32 animation, f32 time, SceneNode *const *nodes) const;

private:
	struct Node {
		s32 parent;
		u32 firstMesh;
		u32 meshCount;
		f32 translation[3];
		f32 rotation[4];	// x, y, z, w
		f32 scale[3];
		char name[kMaxNameLength + 1];
	};
	struct Animation {
		char name[kMaxNameLength + 1];
		f32 duration;
		u32 firstChannel;
		u32 channelCount;
	};
	struct Channel {
		u32 node;
		u8 path;			// 0 translation, 1 rotation, 2 scale
		u8 interpolation;	// 0 linear, 1 step
		u32 keyCount;
		const f32 *times;	// keyCount ascending times, then the values, in keys_
		const f32 *values;	// keyCount x 3 (rotations: x 4)
	};

	Mesh *meshes_ = nullptr;
	u32 *meshMaterial_ = nullptr;
	u32 meshCount_ = 0;
	Material *materials_ = nullptr;
	u32 materialCount_ = 0;
	Texture *textures_ = nullptr;
	u32 textureCount_ = 0;
	Node *nodes_ = nullptr;
	u32 nodeCount_ = 0;
	Animation *animations_ = nullptr;
	u32 animationCount_ = 0;
	Channel *channels_ = nullptr;
	u32 channelCount_ = 0;
	f32 *keys_ = nullptr;
};

} // namespace nucleus

#endif
