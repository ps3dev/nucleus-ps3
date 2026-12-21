#ifndef NUCLEUS_MESH_HPP
#define NUCLEUS_MESH_HPP

#include <ppu-types.h>

#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

class Renderer;

// The engine's vertex format. Mesh::draw binds each field to a fixed RSX attribute slot,
// so any shader that declares the matching Cg semantics can draw any mesh:
//   position : POSITION (slot 0)   normal : NORMAL (2)   color : COLOR0 (3)   uv : TEXCOORD0 (8)
struct Vertex {
	f32 position[3];
	f32 normal[3];
	f32 uv[2];
	u8 color[4];	// R, G, B, A
};
static_assert(sizeof(Vertex) == 36, "Vertex layout is shared with the RSX attribute setup");

// Per vertex of a skinned mesh, in a second stream: the joints it follows and how much.
//   weights : BLENDWEIGHT (slot 1)   joints : BLENDINDICES (7), both unsigned normalized bytes
struct SkinVertex {
	u8 joints[4];	// indices into the mesh's joints
	u8 weights[4];	// sum to 255; unused influences have weight 0
};
static_assert(sizeof(SkinVertex) == 8, "SkinVertex layout is shared with the RSX attribute setup");

// Per vertex of a normal-mapped mesh, in a stream of its own: the direction of increasing u in
// the mesh's space, and in w the handedness (+1 or -1: bitangent = cross(normal, tangent) * w,
// pointing along decreasing v, up the image: the normal map's green axis, as in glTF).   tangent : TANGENT (slot 14)
struct TangentVertex {
	f32 tangent[4];
};
static_assert(sizeof(TangentVertex) == 16, "TangentVertex layout is shared with the RSX attribute setup");

// Tangents for a mesh from its positions, normals and uvs: each vertex averages the uv
// directions of the triangles around it, made perpendicular to its normal. Writes vertexCount
// entries. Vertices without a usable uv direction (no uvs, degenerate triangles) get any
// tangent perpendicular to the normal.
void computeTangents(const Vertex *vertices, u32 vertexCount, const u16 *indices, u32 indexCount,
					 TangentVertex *tangents);

// A joint of a skinned mesh: a scene node whose movement the vertices follow.
struct MeshJoint {
	// Bind pose: from the mesh's space into the joint's (glTF inverseBindMatrices).
	Matrix4 inverseBind = Matrix4::identity();
	// Index into the node array given to SceneNode::setSkin (Model: the model's node index).
	u32 node = 0;
	// Distance from the joint of the farthest vertex that follows it, in the joint's space
	// (bind pose): bounds the skinned mesh for culling.
	f32 radius = 0.0f;
};

// Static indexed triangle list in RSX local memory (16-bit indices, up to 65536 vertices).
// A skinned mesh also has a SkinVertex per vertex and its joints: drawn by a skinning shader
// on a node with SceneNode::setSkin, every vertex blends the matrices of its joints.
// A mesh drawn with a normal-mapped shader needs tangents, a TangentVertex per vertex.
class Mesh {
public:
	static constexpr u32 kMaxJoints = 128;	// ShaderProgram::kMaxJoints

	Mesh() = default;
	~Mesh();

	Mesh(const Mesh &) = delete;
	Mesh &operator=(const Mesh &) = delete;

	// Copies the data to RSX memory; the arrays may be freed afterwards.
	// indexCount must be a non-zero multiple of 3. tangents: vertexCount entries, or nullptr.
	Result create(const Vertex *vertices, u32 vertexCount, const u16 *indices, u32 indexCount,
				  const TangentVertex *tangents = nullptr);
	// A skinned mesh: skin has vertexCount entries, each joint index below jointCount
	// (1..kMaxJoints). The joints are copied too.
	Result create(const Vertex *vertices, const SkinVertex *skin, u32 vertexCount, const u16 *indices,
				  u32 indexCount, const MeshJoint *joints, u32 jointCount,
				  const TangentVertex *tangents = nullptr);
	void release();

	bool valid() const { return vertices_ != nullptr; }
	bool skinned() const { return jointCount_ != 0; }
	bool hasTangents() const { return tangents_ != nullptr; }
	u32 jointCount() const { return jointCount_; }
	const MeshJoint &joint(u32 i) const { return joints_[i]; }

	// Binds the vertex attributes and issues the indexed draw with the bound shader.
	void draw(Renderer &renderer) const;

	u32 vertexCount() const { return vertexCount_; }
	u32 indexCount() const { return indexCount_; }
	u32 triangleCount() const { return indexCount_ / 3; }

	// Bounding sphere in model space (for culling; of a skinned mesh: in its bind pose).
	const Point3 &boundsCenter() const { return boundsCenter_; }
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
