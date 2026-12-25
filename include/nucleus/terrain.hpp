/*! \file nucleus/terrain.hpp
\brief A landscape to draw.
*/

#ifndef NUCLEUS_TERRAIN_HPP
#define NUCLEUS_TERRAIN_HPP

#include <ppu-types.h>

#include <nucleus/height_field.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

class Material;
class Scene;
class SceneNode;

/*! \brief A HeightField as meshes: square patches, each a mesh and a scene node of its own.

So the scene leaves out what is out of view, and lights, decals and fog treat the ground as any
other object. A patch has up to 32 x 32 squares; neighbours share the points of their border, so
there are no gaps.

The texture coordinates run from (0, 0) at the lowest x and z to (1, 1) at the highest, once over
the whole landscape: Material::uvTransform repeats a texture. There are no tangents, for
normal-mapped shaders.

One texture for the ground is a plain material. BuiltinShaders LitGround mixes four, such as grass,
rock, sand and earth, by a weight map that lies once over the landscape (Material::weightMap).

\code
HeightField field;       // see there
Terrain terrain;
Material ground(&lit);
field.create(heights, 257, 257, 1.0f);
terrain.create(field);
ground.diffuseMap = &grass;
ground.uvTransform = Vector4(64.0f, 64.0f, 0.0f, 0.0f);   // repeats every 4 units
ground.castShadows = false;                               // saves shadow map time
terrain.addTo(scene, ground);
\endcode
*/
class Terrain {
public:
	/*! \brief Squares along a patch's side at most. */
	static constexpr u32 kPatchSquares = 32;

	/*! \brief Creates an empty object. */
	Terrain() = default;
	/*! \brief Frees the meshes, as release(). */
	~Terrain();

	Terrain(const Terrain &) = delete;				/*!< \brief Not copyable. */
	Terrain &operator=(const Terrain &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates the meshes. It allocates temporary main memory: call it at load time.

	RSX memory: about 50 bytes a point.

	\param field The heights; only read here, so it may be released afterwards.
	\return Result::Ok, ErrInvalidArgument for an empty field, ErrOutOfMemory or ErrRsxAlloc.
	*/
	Result create(const HeightField &field);

	/*! \brief Frees the meshes. The GPU must no longer read them, and no node may draw them. */
	void release();

	/*! \brief Creates a node per patch. The heights are in the world, so the nodes stay as they
	are, unmoved.

	\param scene The scene: it needs patchCount() free nodes.
	\param material What the ground looks like; not owned, it must outlive the nodes.
	\param nodes Receives the patchCount() nodes, to destroy them before the scene is released;
	nullptr: not needed.
	\return Result::Ok, ErrNotInitialized before create(), or ErrOutOfMemory when the scene has too
	few nodes left (none are created then).
	*/
	Result addTo(Scene &scene, const Material &material, SceneNode **nodes = nullptr) const;

	/*! \brief Returns whether the meshes were created. */
	bool valid() const { return patches_ != nullptr; }
	/*! \brief Returns the number of patches. */
	u32 patchCount() const { return patchCount_; }

	/*! \brief Returns a patch's mesh.

	\param i Its index, below patchCount(): in rows along +X, as the heights.
	*/
	const Mesh &patch(u32 i) const { return patches_[i]; }

private:
	Mesh *patches_ = nullptr;
	u32 patchCount_ = 0;
};

} // namespace nucleus

#endif
