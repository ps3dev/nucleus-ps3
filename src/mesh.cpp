#include <nucleus/mesh.hpp>

#include <math.h>
#include <stddef.h>
#include <string.h>

#include <rsx/rsx.h>

#include <nucleus/renderer.hpp>

namespace nucleus {

namespace {

constexpr u32 kBufferAlignment = 128;

} // namespace

Mesh::~Mesh()
{
	release();
}

Result Mesh::create(const Vertex *vertices, u32 vertexCount, const u16 *indices, u32 indexCount)
{
	if (!vertices || !indices || vertexCount == 0 || vertexCount > 65536 ||
		indexCount == 0 || indexCount % 3 != 0)
		return Result::ErrInvalidArgument;
	for (u32 i = 0; i < indexCount; ++i) {
		if (indices[i] >= vertexCount)
			return Result::ErrInvalidArgument;
	}

	release();

	vertices_ = static_cast<Vertex *>(rsxMemalign(kBufferAlignment, vertexCount * sizeof(Vertex)));
	indices_ = static_cast<u16 *>(rsxMemalign(kBufferAlignment, indexCount * sizeof(u16)));
	if (!vertices_ || !indices_) {
		release();
		return Result::ErrRsxAlloc;
	}
	memcpy(vertices_, vertices, vertexCount * sizeof(Vertex));
	memcpy(indices_, indices, indexCount * sizeof(u16));
	rsxAddressToOffset(vertices_, &vertexOffset_);
	rsxAddressToOffset(indices_, &indexOffset_);
	vertexCount_ = vertexCount;
	indexCount_ = indexCount;

	// Bounding sphere around the AABB centre (computed from the source, not RSX memory:
	// PPU reads from local memory are slow).
	Vector3 lo(vertices[0].position[0], vertices[0].position[1], vertices[0].position[2]);
	Vector3 hi = lo;
	for (u32 i = 1; i < vertexCount; ++i) {
		const Vector3 p(vertices[i].position[0], vertices[i].position[1], vertices[i].position[2]);
		lo = minPerElem(lo, p);
		hi = maxPerElem(hi, p);
	}
	const Vector3 c = (lo + hi) * 0.5f;
	f32 r2 = 0.0f;
	for (u32 i = 0; i < vertexCount; ++i) {
		const Vector3 p(vertices[i].position[0], vertices[i].position[1], vertices[i].position[2]);
		const f32 d2 = lengthSqr(p - c);
		if (d2 > r2)
			r2 = d2;
	}
	boundsCenter_ = Point3(c);
	boundsRadius_ = sqrtf(r2);
	return Result::Ok;
}

void Mesh::release()
{
	if (vertices_) {
		rsxFree(vertices_);
		vertices_ = nullptr;
	}
	if (indices_) {
		rsxFree(indices_);
		indices_ = nullptr;
	}
	vertexCount_ = 0;
	indexCount_ = 0;
	boundsRadius_ = 0.0f;
}

void Mesh::draw(Renderer &renderer) const
{
	if (!vertices_)
		return;

	gcmContextData *ctx = renderer.context();
	// Consecutive draws of the same mesh (or of meshes at the same offset) keep the arrays.
	if (!renderer.vertexBindingsMatch(vertexOffset_)) {
		const u8 stride = sizeof(Vertex);
		rsxBindVertexArrayAttrib(ctx, GCM_VERTEX_ATTRIB_POS, 0, vertexOffset_ + offsetof(Vertex, position),
								 stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
		rsxBindVertexArrayAttrib(ctx, GCM_VERTEX_ATTRIB_NORMAL, 0, vertexOffset_ + offsetof(Vertex, normal),
								 stride, 3, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
		rsxBindVertexArrayAttrib(ctx, GCM_VERTEX_ATTRIB_COLOR0, 0, vertexOffset_ + offsetof(Vertex, color),
								 stride, 4, GCM_VERTEX_DATA_TYPE_U8, GCM_LOCATION_RSX);
		rsxBindVertexArrayAttrib(ctx, GCM_VERTEX_ATTRIB_TEX0, 0, vertexOffset_ + offsetof(Vertex, uv),
								 stride, 2, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
		renderer.setVertexBindings(vertexOffset_);
	}

	rsxDrawIndexArray(ctx, GCM_TYPE_TRIANGLES, indexOffset_, indexCount_, GCM_INDEX_TYPE_16B, GCM_LOCATION_RSX);
	renderer.addDraw(triangleCount());
}

} // namespace nucleus
