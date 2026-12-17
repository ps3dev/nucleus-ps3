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

// Static indexed triangle list in RSX local memory (16-bit indices, up to 65536 vertices).
class Mesh {
public:
	Mesh() = default;
	~Mesh();

	Mesh(const Mesh &) = delete;
	Mesh &operator=(const Mesh &) = delete;

	// Copies the data to RSX memory; the arrays may be freed afterwards.
	// indexCount must be a non-zero multiple of 3.
	Result create(const Vertex *vertices, u32 vertexCount, const u16 *indices, u32 indexCount);
	void release();

	bool valid() const { return vertices_ != nullptr; }

	// Binds the vertex attributes and issues the indexed draw with the bound shader.
	void draw(Renderer &renderer) const;

	u32 vertexCount() const { return vertexCount_; }
	u32 indexCount() const { return indexCount_; }
	u32 triangleCount() const { return indexCount_ / 3; }

	// Bounding sphere in model space (for culling).
	const Point3 &boundsCenter() const { return boundsCenter_; }
	f32 boundsRadius() const { return boundsRadius_; }

private:
	Vertex *vertices_ = nullptr;
	u16 *indices_ = nullptr;
	u32 vertexOffset_ = 0;
	u32 indexOffset_ = 0;
	u32 vertexCount_ = 0;
	u32 indexCount_ = 0;
	Point3 boundsCenter_ = Point3(0.0f);
	f32 boundsRadius_ = 0.0f;
};

} // namespace nucleus

#endif
