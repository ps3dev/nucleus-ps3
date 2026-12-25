/*! \file nucleus/model.hpp
\brief Models converted from glTF.
*/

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

/*! \brief The shaders a Model's materials get, and how its textures are created. */
struct ModelOptions {
	/*! \brief Set on every lit material of the model; required (e.g. BuiltinShaders Lit, or Unlit). */
	ShaderProgram *shader = nullptr;
	/*! \brief The point light pass beside it (e.g. LitPoint); nullptr: no point lights. */
	ShaderProgram *lightShader = nullptr;

	/*! \brief For materials marked unlit (glTF KHR_materials_unlit), without point lights.

	nullptr: they are drawn like the others.
	*/
	ShaderProgram *unlitShader = nullptr;

	/*! \brief As shader, for the materials of skinned meshes: a skinning shader (e.g. LitSkinned).

	The converter gives skinned meshes materials of their own. nullptr: skinned meshes use the
	shaders above and stay in their bind pose.
	*/
	ShaderProgram *skinnedShader = nullptr;

	/*! \brief As lightShader, for skinned meshes (e.g. LitPointSkinned). */
	ShaderProgram *skinnedLightShader = nullptr;
	/*! \brief As unlitShader, for skinned meshes (e.g. UnlitSkinned). */
	ShaderProgram *skinnedUnlitShader = nullptr;

	/*! \brief As shader, for materials with a normal map (glTF normalTexture): a normal-mapped
	shader (e.g. LitNormalMap).

	The converter gives their meshes tangents. nullptr: those materials use the shaders above and
	their normal maps are not used.
	*/
	ShaderProgram *normalMapShader = nullptr;

	/*! \brief As lightShader, for materials with a normal map (e.g. LitPointNormalMap). */
	ShaderProgram *normalMapLightShader = nullptr;
	/*! \brief As normalMapShader, for skinned meshes (e.g. LitNormalMapSkinned). */
	ShaderProgram *skinnedNormalMapShader = nullptr;
	/*! \brief As normalMapLightShader, for skinned meshes (e.g. LitPointNormalMapSkinned). */
	ShaderProgram *skinnedNormalMapLightShader = nullptr;

	/*! \brief The spot light pass (Material::spotShader) beside lightShader (e.g. LitSpot).

	nullptr, here and in the three below: spot lights go through the light shader.
	*/
	ShaderProgram *spotShader = nullptr;

	/*! \brief The spot light pass beside skinnedLightShader (e.g. LitSpotSkinned). */
	ShaderProgram *skinnedSpotShader = nullptr;
	/*! \brief The spot light pass beside normalMapLightShader (e.g. LitSpotNormalMap). */
	ShaderProgram *normalMapSpotShader = nullptr;
	/*! \brief The spot light pass beside skinnedNormalMapLightShader (e.g. LitSpotNormalMapSkinned). */
	ShaderProgram *skinnedNormalMapSpotShader = nullptr;

	/*! \brief For the embedded textures: mipmaps, layout and maxAnisotropy.

	Filter and wrap modes come from the file (the glTF samplers).
	*/
	TextureOptions textureOptions;
};

/*! \brief A model from a .nmdl file, made by <tt>tools/nmdlconv.py</tt> from a glTF 2.0 model.

It holds the node hierarchy of the glTF scene, meshes in RSX memory, each drawn with one of the
model's materials, the materials' textures, and the scene's node animations. Skinned meshes follow
joints, which are nodes of the model: animating those nodes bends the mesh.

The model owns all of them; instantiate() adds it to a scene, as often as needed (the instances
share the meshes, materials and textures; AnimationPlayer animates one instance). Release the model
only after the nodes that draw it are gone and the GPU is done with it (Application::onShutdown, or
after Renderer::finish()).
*/
class Model {
public:
	static constexpr u32 kMaxMeshes = 4096;		/*!< \brief Meshes at most. */
	static constexpr u32 kMaxMaterials = 1024;	/*!< \brief Materials at most. */
	static constexpr u32 kMaxNodes = 4096;		/*!< \brief Nodes at most. */
	static constexpr u32 kMaxAnimations = 1024;	/*!< \brief Animations at most. */
	/*! \brief Animation channels (one value of one node) at most. */
	static constexpr u32 kMaxChannels = 16384;
	static constexpr u32 kMaxNameLength = 31;	/*!< \brief Characters in a node's or animation's name. */

	/*! \brief Creates an empty object. */
	Model() = default;
	/*! \brief Frees everything, as release(). */
	~Model();

	Model(const Model &) = delete;				/*!< \brief Not copyable. */
	Model &operator=(const Model &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates the model from .nmdl data in memory.

	\param data The file's contents (e.g. linked in with bin2o), 4-byte aligned; read during the
	call only.
	\param size Its size in bytes.
	\param options The shaders and texture options.
	\return Result::Ok, ErrInvalidArgument, ErrInvalidData, ErrOutOfMemory or ErrRsxAlloc.
	*/
	Result load(const void *data, u32 size, const ModelOptions &options);

	/*! \brief Reads a whole .nmdl file and creates the model from it.

	\param path The file.
	\param options The shaders and texture options.
	\return As load(), or ErrFileRead.
	*/
	Result loadFile(const char *path, const ModelOptions &options);

	/*! \brief Frees everything. No node may draw it, and the GPU must no longer read it. */
	void release();

	/*! \brief Returns whether a model is loaded. */
	bool valid() const { return meshes_ != nullptr; }
	/*! \brief Returns the number of meshes. */
	u32 meshCount() const { return meshCount_; }

	/*! \brief Returns a mesh.

	\param i Its index, below meshCount().
	\return The mesh.
	*/
	const Mesh &mesh(u32 i) const { return meshes_[i]; }

	/*! \brief The material a mesh is drawn with.

	\param i The mesh's index.
	\return An index for material().
	*/
	u32 meshMaterial(u32 i) const { return meshMaterial_[i]; }

	/*! \brief Returns the number of materials. */
	u32 materialCount() const { return materialCount_; }

	/*! \brief Returns a material, to be changed freely (e.g. the shader or blend mode): every
	instance uses the change.

	\param i Its index, below materialCount().
	\return The material.
	*/
	Material &material(u32 i) { return materials_[i]; }

	/*! \brief Returns a material.

	\param i Its index, below materialCount().
	\return The material.
	*/
	const Material &material(u32 i) const { return materials_[i]; }

	/*! \brief Returns the number of textures. */
	u32 textureCount() const { return textureCount_; }
	/*! \brief Returns the vertices of all meshes together. */
	u32 vertexCount() const;
	/*! \brief Returns the triangles of all meshes together. */
	u32 triangleCount() const;

	/*! \brief Returns the number of nodes; parents come before their children. */
	u32 nodeCount() const { return nodeCount_; }

	/*! \brief Returns a node's name.

	\param i Its index, below nodeCount().
	\return The name, possibly empty.
	*/
	const char *nodeName(u32 i) const { return nodes_[i].name; }

	/*! \brief Returns the index of a node's parent.

	\param i The node's index, below nodeCount().
	\return The parent's index, -1 for a root node of the model.
	*/
	s32 nodeParent(u32 i) const { return nodes_[i].parent; }

	/*! \brief Finds a node by its name.

	\param name The name.
	\return The index of the first node with it, -1 when there is none.
	*/
	s32 findNode(const char *name) const;

	/*! \brief Creates an instance of the model in a scene.

	Move, rotate and scale the node it returns. Below it are the model's nodes with their
	transforms; a node with one mesh draws it, one with several gets a child node per mesh.
	Scene::destroyNode on the returned node removes the instance.

	Skinned meshes follow their joints through nodes (SceneNode::setSkin): it must stay valid while
	the instance is drawn. Without it they stay in their bind pose.

	\param scene The scene.
	\param parent The node to put it under; nullptr: at the scene root.
	\param nodes Optional: nodeCount() entries that receive the scene node of every model node (e.g.
	nodes[findNode("Rotor")] to turn a part).
	\return The instance's root node; nullptr when the scene's pool is full (the nodes made so far
	are destroyed again).
	*/
	SceneNode *instantiate(Scene &scene, SceneNode *parent = nullptr, SceneNode **nodes = nullptr) const;

	/*! \brief Returns the number of animations.

	Each moves some of the model's nodes (translation, rotation, scale) over time; nodes it does not
	move keep their transforms.
	*/
	u32 animationCount() const { return animationCount_; }

	/*! \brief Returns an animation's name.

	\param i Its index, below animationCount().
	\return The name, possibly empty.
	*/
	const char *animationName(u32 i) const { return animations_[i].name; }

	/*! \brief Returns an animation's length: the time of its last key.

	\param i Its index, below animationCount().
	\return Seconds.
	*/
	f32 animationDuration(u32 i) const { return animations_[i].duration; }

	/*! \brief Finds an animation by its name.

	\param name The name.
	\return The index of the first animation with it, -1 when there is none.
	*/
	s32 findAnimation(const char *name) const;

	/*! \brief Poses an instance: sets the transforms an animation moves to their values at a time.

	AnimationPlayer does this every frame.

	\param animation The animation's index.
	\param time Seconds, clamped to 0 .. animationDuration().
	\param nodes The instance's scene nodes, nodeCount() entries, as instantiate() fills them.
	*/
	void applyAnimation(u32 animation, f32 time, SceneNode *const *nodes) const;

	/*! \brief Moves an instance towards a pose: mixes an animation's values into the transforms the
	nodes have.

	Rotations take the shorter way round. AnimationPlayer mixes its animations with it.

	\param animation The animation's index.
	\param time Seconds, clamped to 0 .. animationDuration().
	\param weight The animation's share: 0 changes nothing, 1 is applyAnimation().
	\param nodes The instance's scene nodes, nodeCount() entries, as instantiate() fills them.
	*/
	void blendAnimation(u32 animation, f32 time, f32 weight, SceneNode *const *nodes) const;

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
	static constexpr u8 kPathTranslation = 0;
	static constexpr u8 kPathRotation = 1;
	static constexpr u8 kPathScale = 2;
	static constexpr u8 kInterpolationStep = 1;
	static constexpr u32 channelComponents(u8 path) { return path == kPathRotation ? 4 : 3; }
	struct Channel {
		u32 node;
		u8 path;			// kPathTranslation ...
		u8 interpolation;	// 0 linear, kInterpolationStep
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
