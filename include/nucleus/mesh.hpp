/*! \file nucleus/mesh.hpp
\brief Meshes and their vertex formats.
*/

#ifndef NUCLEUS_MESH_HPP
#define NUCLEUS_MESH_HPP

#include <ppu-types.h>

#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

class Renderer;

/*! \brief The engine's vertex format.

Mesh::draw binds each field to a fixed RSX attribute slot, so any shader that declares the matching
Cg semantics can draw any mesh.
*/
struct Vertex {
	f32 position[3];	/*!< \brief POSITION (slot 0). */
	f32 normal[3];		/*!< \brief NORMAL (slot 2), unit length. */
	f32 uv[2];			/*!< \brief TEXCOORD0 (slot 8), the origin at the top left. */
	u8 color[4];		/*!< \brief COLOR0 (slot 3): R, G, B, A. */
};
static_assert(sizeof(Vertex) == 36, "Vertex layout is shared with the RSX attribute setup");

/*! \brief A skinned mesh's second stream: the joints each vertex follows, and how much. */
struct SkinVertex {
	u8 joints[4];	/*!< \brief BLENDINDICES (slot 7): indices into the mesh's joints. */
	u8 weights[4];	/*!< \brief BLENDWEIGHT (slot 1): they sum to 255; unused influences have weight 0. */
};
static_assert(sizeof(SkinVertex) == 8, "SkinVertex layout is shared with the RSX attribute setup");

/*! \brief A normal-mapped mesh's stream of tangents. */
struct TangentVertex {
	/*! \brief TANGENT (slot 14): the direction of increasing u in xyz, the handedness in w.

	In the mesh's space. w is +1 or -1: bitangent = cross(normal, tangent) * w, pointing along
	decreasing v, up the image: the normal map's green axis, as in glTF.
	*/
	f32 tangent[4];
};
static_assert(sizeof(TangentVertex) == 16, "TangentVertex layout is shared with the RSX attribute setup");

/*! \brief Computes tangents for a mesh from its positions, normals and uvs.

Each vertex averages the uv directions of the triangles around it, made perpendicular to its normal.
Vertices without a usable uv direction (no uvs, degenerate triangles) get any tangent perpendicular
to the normal.

\param vertices The mesh's vertices.
\param vertexCount Their number.
\param indices The triangles, 3 indices each.
\param indexCount The number of indices.
\param tangents Receives vertexCount entries.
*/
void computeTangents(const Vertex *vertices, u32 vertexCount, const u16 *indices, u32 indexCount,
					 TangentVertex *tangents);

/*! \brief A joint of a skinned mesh: a scene node whose movement the vertices follow. */
struct MeshJoint {
	/*! \brief Bind pose: from the mesh's space into the joint's (glTF inverseBindMatrices). */
	Matrix4 inverseBind = Matrix4::identity();
	/*! \brief Index into the node array given to SceneNode::setSkin (Model: the model's node index). */
	u32 node = 0;

	/*! \brief Bounds the skinned mesh for culling.

	The distance from the joint of the farthest vertex that follows it, in the joint's space (bind
	pose).
	*/
	f32 radius = 0.0f;
};

/*! \brief A static indexed triangle list in RSX local memory (16-bit indices, up to 65536
vertices).

A skinned mesh also has a SkinVertex per vertex and its joints: drawn by a skinning shader on a node
with SceneNode::setSkin, every vertex blends the matrices of its joints. A mesh drawn with a
normal-mapped shader needs tangents, a TangentVertex per vertex.

Release a mesh only when the GPU no longer reads it: after Renderer::finish(), or in
Application::onShutdown.
*/
class Mesh {
public:
	/*! \brief Joints per mesh at most, as ShaderProgram::kMaxJoints. */
	static constexpr u32 kMaxJoints = 128;

	/*! \brief Creates an empty object. */
	Mesh() = default;
	/*! \brief Frees the memory, as release(). */
	~Mesh();

	Mesh(const Mesh &) = delete;			/*!< \brief Not copyable. */
	Mesh &operator=(const Mesh &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates a mesh; the data is copied to RSX memory, so the arrays may be freed
	afterwards.

	\param vertices The vertices.
	\param vertexCount Their number, up to 65536.
	\param indices The triangles, 3 indices each, counter-clockwise seen from the front.
	\param indexCount The number of indices, a non-zero multiple of 3.
	\param tangents vertexCount entries, or nullptr.
	\return Result::Ok, ErrInvalidArgument or ErrRsxAlloc.
	*/
	Result create(const Vertex *vertices, u32 vertexCount, const u16 *indices, u32 indexCount,
				  const TangentVertex *tangents = nullptr);

	/*! \brief Creates a skinned mesh; the data, joints included, is copied.

	\param vertices The vertices, in the bind pose.
	\param skin vertexCount entries, each joint index below jointCount.
	\param vertexCount Their number, up to 65536.
	\param indices The triangles, 3 indices each, counter-clockwise seen from the front.
	\param indexCount The number of indices, a non-zero multiple of 3.
	\param joints The joints.
	\param jointCount Their number, 1 to kMaxJoints.
	\param tangents vertexCount entries, or nullptr.
	\return Result::Ok, ErrInvalidArgument, ErrRsxAlloc or ErrOutOfMemory.
	*/
	Result create(const Vertex *vertices, const SkinVertex *skin, u32 vertexCount, const u16 *indices,
				  u32 indexCount, const MeshJoint *joints, u32 jointCount,
				  const TangentVertex *tangents = nullptr);
	/*! \brief Frees the memory. The GPU must no longer read it. */
	void release();

	/*! \brief Returns whether the mesh was created. */
	bool valid() const { return vertices_ != nullptr; }
	/*! \brief Returns whether the mesh has joints. */
	bool skinned() const { return jointCount_ != 0; }
	/*! \brief Returns whether the mesh has tangents. */
	bool hasTangents() const { return tangents_ != nullptr; }
	/*! \brief Returns the number of joints, 0 for a mesh that is not skinned. */
	u32 jointCount() const { return jointCount_; }

	/*! \brief Returns a joint.

	\param i Its index, below jointCount().
	\return The joint.
	*/
	const MeshJoint &joint(u32 i) const { return joints_[i]; }

	/*! \brief Binds the vertex attributes and issues the indexed draw with the bound shader.

	\param renderer The renderer, inside a frame.
	*/
	void draw(Renderer &renderer) const;

	/*! \brief Returns the number of vertices. */
	u32 vertexCount() const { return vertexCount_; }
	/*! \brief Returns the number of indices. */
	u32 indexCount() const { return indexCount_; }
	/*! \brief Returns the number of triangles. */
	u32 triangleCount() const { return indexCount_ / 3; }

	/*! \brief Returns the bounding sphere's centre in model space, for culling (of a skinned mesh:
	in its bind pose).
	*/
	const Point3 &boundsCenter() const { return boundsCenter_; }

	/*! \brief Returns the bounding sphere's radius. */
	f32 boundsRadius() const { return boundsRadius_; }

private:
	Vertex *vertices_ = nullptr;
	SkinVertex *skin_ = nullptr;
	TangentVertex *tangents_ = nullptr;
	u16 *indices_ = nullptr;
	MeshJoint *joints_ = nullptr;	// main memory
	u32 vertexOffset_ = 0;
	u32 skinOffset_ = 0;
	u32 tangentOffset_ = 0;
	u32 indexOffset_ = 0;
	u32 vertexCount_ = 0;
	u32 indexCount_ = 0;
	u32 jointCount_ = 0;
	Point3 boundsCenter_ = Point3(0.0f);
	f32 boundsRadius_ = 0.0f;
};

} // namespace nucleus

#endif
