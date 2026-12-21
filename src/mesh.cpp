#include <nucleus/mesh.hpp>

#include <math.h>
#include <stddef.h>
#include <string.h>

#include <new>

#include <rsx/rsx.h>

#include <nucleus/renderer.hpp>

namespace nucleus {

namespace {

constexpr u32 kBufferAlignment = 128;
// Cg BLENDWEIGHT and BLENDINDICES.
constexpr u8 kAttribWeights = GCM_VERTEX_ATTRIB_WEIGHT;
constexpr u8 kAttribJoints = 7;
// Cg TANGENT.
constexpr u8 kAttribTangent = 14;

} // namespace

Mesh::~Mesh()
{
	release();
}

void computeTangents(const Vertex *vertices, u32 vertexCount, const u16 *indices, u32 indexCount,
					 TangentVertex *tangents)
{
	if (!vertices || !indices || !tangents)
		return;
	// Sums of the triangles' u and v directions (weighted by their uv area, so small and
	// degenerate triangles count little), in tangents and in a scratch array for v.
	Vector3 *bitangents = new (std::nothrow) Vector3[vertexCount];
	for (u32 i = 0; i < vertexCount; ++i) {
		for (u32 k = 0; k < 4; ++k)
			tangents[i].tangent[k] = 0.0f;
		if (bitangents)
			bitangents[i] = Vector3(0.0f);
	}
	for (u32 t = 0; t + 2 < indexCount; t += 3) {
		const u16 i0 = indices[t], i1 = indices[t + 1], i2 = indices[t + 2];
		if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount)
			continue;
		const Vertex &a = vertices[i0], &b = vertices[i1], &c = vertices[i2];
		const Vector3 e1(b.position[0] - a.position[0], b.position[1] - a.position[1], b.position[2] - a.position[2]);
		const Vector3 e2(c.position[0] - a.position[0], c.position[1] - a.position[1], c.position[2] - a.position[2]);
		const f32 du1 = b.uv[0] - a.uv[0], dv1 = b.uv[1] - a.uv[1];
		const f32 du2 = c.uv[0] - a.uv[0], dv2 = c.uv[1] - a.uv[1];
		// u grows along (e1 dv2 - e2 dv1) / det, v along (e2 du1 - e1 du2) / det; times det's
		// sign only, to weight by area. v grows downwards in the image (uv (0, 0) top left);
		// the bitangent points up the image, as the green channel of a glTF normal map.
		const f32 det = du1 * dv2 - du2 * dv1;
		const f32 sign = det < 0.0f ? -1.0f : 1.0f;
		const Vector3 tu = (e1 * dv2 - e2 * dv1) * sign;
		const Vector3 tv = (e1 * du2 - e2 * du1) * sign;
		const u16 idx[3] = { i0, i1, i2 };
		for (u32 k = 0; k < 3; ++k) {
			TangentVertex &tv0 = tangents[idx[k]];
			tv0.tangent[0] += tu.getX();
			tv0.tangent[1] += tu.getY();
			tv0.tangent[2] += tu.getZ();
			if (bitangents)
				bitangents[idx[k]] += tv;
		}
	}
	for (u32 i = 0; i < vertexCount; ++i) {
		const Vector3 n(vertices[i].normal[0], vertices[i].normal[1], vertices[i].normal[2]);
		Vector3 t(tangents[i].tangent[0], tangents[i].tangent[1], tangents[i].tangent[2]);
		t = t - n * dot(n, t);	// perpendicular to the normal
		if (lengthSqr(t) < 1e-12f) {
			// Any perpendicular: across the normal's smallest component.
			const Vector3 axis = fabsf(n.getX()) < 0.9f ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
			t = cross(n, axis);
			if (lengthSqr(t) < 1e-12f)
				t = Vector3(1.0f, 0.0f, 0.0f);
		}
		t = normalize(t);
		const f32 w = bitangents && dot(cross(n, t), bitangents[i]) < 0.0f ? -1.0f : 1.0f;
		tangents[i].tangent[0] = t.getX();
		tangents[i].tangent[1] = t.getY();
		tangents[i].tangent[2] = t.getZ();
		tangents[i].tangent[3] = w;
	}
	delete[] bitangents;
}

Result Mesh::create(const Vertex *vertices, u32 vertexCount, const u16 *indices, u32 indexCount,
					const TangentVertex *tangents)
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
	if (tangents) {
		tangents_ = static_cast<TangentVertex *>(rsxMemalign(kBufferAlignment, vertexCount * sizeof(TangentVertex)));
		if (!tangents_) {
			release();
			return Result::ErrRsxAlloc;
		}
		memcpy(tangents_, tangents, vertexCount * sizeof(TangentVertex));
		rsxAddressToOffset(tangents_, &tangentOffset_);
	}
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

Result Mesh::create(const Vertex *vertices, const SkinVertex *skin, u32 vertexCount, const u16 *indices,
					u32 indexCount, const MeshJoint *joints, u32 jointCount, const TangentVertex *tangents)
{
	if (!skin || !joints || jointCount == 0 || jointCount > kMaxJoints)
		return Result::ErrInvalidArgument;
	for (u32 i = 0; i < vertexCount; ++i) {
		for (u32 k = 0; k < 4; ++k) {
			if (skin[i].joints[k] >= jointCount)
				return Result::ErrInvalidArgument;
		}
	}
	Result r = create(vertices, vertexCount, indices, indexCount, tangents);
	if (!ok(r))
		return r;

	skin_ = static_cast<SkinVertex *>(rsxMemalign(kBufferAlignment, vertexCount * sizeof(SkinVertex)));
	joints_ = new (std::nothrow) MeshJoint[jointCount];
	if (!skin_ || !joints_) {
		release();
		return Result::ErrRsxAlloc;
	}
	memcpy(skin_, skin, vertexCount * sizeof(SkinVertex));
	rsxAddressToOffset(skin_, &skinOffset_);
	for (u32 i = 0; i < jointCount; ++i)
		joints_[i] = joints[i];
	jointCount_ = jointCount;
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
	if (skin_) {
		rsxFree(skin_);
		skin_ = nullptr;
	}
	if (tangents_) {
		rsxFree(tangents_);
		tangents_ = nullptr;
	}
	delete[] joints_;
	joints_ = nullptr;
	jointCount_ = 0;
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
		// The skin stream; without one, the slots are switched off (size 0), so no array of an
		// earlier skinned mesh is fetched past its end.
		if (skin_) {
			const u8 skinStride = sizeof(SkinVertex);
			rsxBindVertexArrayAttrib(ctx, kAttribWeights, 0, skinOffset_ + offsetof(SkinVertex, weights), skinStride,
									 4, GCM_VERTEX_DATA_TYPE_U8, GCM_LOCATION_RSX);
			rsxBindVertexArrayAttrib(ctx, kAttribJoints, 0, skinOffset_ + offsetof(SkinVertex, joints), skinStride,
									 4, GCM_VERTEX_DATA_TYPE_U8, GCM_LOCATION_RSX);
		} else {
			rsxBindVertexArrayAttrib(ctx, kAttribWeights, 0, 0, 0, 0, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
			rsxBindVertexArrayAttrib(ctx, kAttribJoints, 0, 0, 0, 0, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
		}
		// Tangents likewise; a normal-mapped shader on a mesh without them reads the slot's
		// current value.
		if (tangents_)
			rsxBindVertexArrayAttrib(ctx, kAttribTangent, 0, tangentOffset_, sizeof(TangentVertex), 4,
									 GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
		else
			rsxBindVertexArrayAttrib(ctx, kAttribTangent, 0, 0, 0, 0, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
		renderer.setVertexBindings(vertexOffset_);
	}

	rsxDrawIndexArray(ctx, GCM_TYPE_TRIANGLES, indexOffset_, indexCount_, GCM_INDEX_TYPE_16B, GCM_LOCATION_RSX);
	renderer.labelDraw();
	renderer.addDraw(triangleCount());
}

} // namespace nucleus
