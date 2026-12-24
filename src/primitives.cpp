#include <nucleus/primitives.hpp>

#include <math.h>
#include <stdlib.h>

#include <nucleus/math.hpp>

namespace nucleus {
namespace Primitives {

namespace {

constexpr u32 kMaxVertices = 65536;

// Every primitive gets tangents (computeTangents), for normal-mapped shaders; shaders without
// them do not fetch the stream.
Result createWithTangents(Mesh &mesh, const Vertex *vertices, u32 vertexCount, const u16 *indices, u32 indexCount)
{
	TangentVertex *tangents = static_cast<TangentVertex *>(malloc(vertexCount * sizeof(TangentVertex)));
	if (!tangents)
		return Result::ErrOutOfMemory;
	computeTangents(vertices, vertexCount, indices, indexCount, tangents);
	const Result r = mesh.create(vertices, vertexCount, indices, indexCount, tangents);
	free(tangents);
	return r;
}

// Temporary CPU-side geometry, uploaded with Mesh::create.
class Builder {
public:
	Builder(u32 maxVertices, u32 maxIndices, const Color &color)
	{
		color.toRGBA8(rgba_);
		if (maxVertices == 0 || maxVertices > kMaxVertices)
			return;
		vertices_ = static_cast<Vertex *>(malloc(maxVertices * sizeof(Vertex)));
		indices_ = static_cast<u16 *>(malloc(maxIndices * sizeof(u16)));
		maxVertices_ = maxVertices;
		maxIndices_ = maxIndices;
	}

	~Builder()
	{
		free(vertices_);
		free(indices_);
	}

	Builder(const Builder &) = delete;
	Builder &operator=(const Builder &) = delete;

	bool ok() const { return vertices_ && indices_; }

	u16 vertex(f32 px, f32 py, f32 pz, f32 nx, f32 ny, f32 nz, f32 u, f32 v)
	{
		Vertex &out = vertices_[vertexCount_];
		out.position[0] = px; out.position[1] = py; out.position[2] = pz;
		out.normal[0] = nx; out.normal[1] = ny; out.normal[2] = nz;
		out.uv[0] = u; out.uv[1] = v;
		for (u32 k = 0; k < 4; ++k)
			out.color[k] = rgba_[k];
		return static_cast<u16>(vertexCount_++);
	}

	void triangle(u32 a, u32 b, u32 c)
	{
		indices_[indexCount_++] = static_cast<u16>(a);
		indices_[indexCount_++] = static_cast<u16>(b);
		indices_[indexCount_++] = static_cast<u16>(c);
	}

	Result upload(Mesh &mesh)
	{
		if (!ok())
			return Result::ErrInvalidArgument;
		// Generators size their buffers exactly; overflow here is a bug in a generator.
		if (vertexCount_ > maxVertices_ || indexCount_ > maxIndices_)
			return Result::ErrInvalidArgument;
		return createWithTangents(mesh, vertices_, vertexCount_, indices_, indexCount_);
	}

private:
	Vertex *vertices_ = nullptr;
	u16 *indices_ = nullptr;
	u32 maxVertices_ = 0;
	u32 maxIndices_ = 0;
	u32 vertexCount_ = 0;
	u32 indexCount_ = 0;
	u8 rgba_[4];
};

struct Face {
	f32 n[3];	// outward normal
	f32 u[3];	// right, seen from outside
	f32 v[3];	// up, seen from outside (u x v = n, so u, v corners run counter-clockwise)
};

const Face kCubeFaces[6] = {
	{ { 1, 0, 0 }, { 0, 0, -1 }, { 0, 1, 0 } },	// +X
	{ { -1, 0, 0 }, { 0, 0, 1 }, { 0, 1, 0 } },	// -X
	{ { 0, 1, 0 }, { 1, 0, 0 }, { 0, 0, -1 } },	// +Y
	{ { 0, -1, 0 }, { 1, 0, 0 }, { 0, 0, 1 } },	// -Y
	{ { 0, 0, 1 }, { 1, 0, 0 }, { 0, 1, 0 } },	// +Z
	{ { 0, 0, -1 }, { -1, 0, 0 }, { 0, 1, 0 } },	// -Z
};

// Flat disc cap at height y facing +Y (up) or -Y, ring parameterised like the sides.
void addCap(Builder &b, f32 radius, f32 y, u32 slices, bool up)
{
	const f32 ny = up ? 1.0f : -1.0f;
	const u16 centre = b.vertex(0.0f, y, 0.0f, 0.0f, ny, 0.0f, 0.5f, 0.5f);
	const u16 first = static_cast<u16>(centre + 1);
	for (u32 j = 0; j <= slices; ++j) {
		const f32 t = 2.0f * kPi * static_cast<f32>(j) / static_cast<f32>(slices);
		const f32 s = sinf(t), c = cosf(t);
		b.vertex(radius * s, y, radius * c, 0.0f, ny, 0.0f, 0.5f + 0.5f * s, 0.5f - 0.5f * c * ny);
	}
	for (u32 j = 0; j < slices; ++j) {
		if (up)
			b.triangle(centre, first + j, first + j + 1);
		else
			b.triangle(centre, first + j + 1, first + j);
	}
}

} // namespace

Result createCube(Mesh &mesh, f32 size, const Color &color, const Color *faceColors)
{
	const f32 h = size * 0.5f;
	// Corner signs along (u, v), counter-clockwise from bottom-left; UV origin top-left.
	const f32 su[4] = { -1, 1, 1, -1 };
	const f32 sv[4] = { -1, -1, 1, 1 };
	const f32 tu[4] = { 0, 1, 1, 0 };
	const f32 tv[4] = { 1, 1, 0, 0 };

	Vertex vertices[24];
	u16 indices[36];

	for (u32 f = 0; f < 6; ++f) {
		const Face &face = kCubeFaces[f];
		u8 rgba[4];
		(faceColors ? faceColors[f] : color).toRGBA8(rgba);

		for (u32 c = 0; c < 4; ++c) {
			Vertex &v = vertices[f * 4 + c];
			for (u32 k = 0; k < 3; ++k) {
				v.position[k] = h * (face.n[k] + su[c] * face.u[k] + sv[c] * face.v[k]);
				v.normal[k] = face.n[k];
			}
			v.uv[0] = tu[c];
			v.uv[1] = tv[c];
			for (u32 k = 0; k < 4; ++k)
				v.color[k] = rgba[k];
		}

		const u16 base = static_cast<u16>(f * 4);
		u16 *idx = &indices[f * 6];
		idx[0] = base;
		idx[1] = base + 1;
		idx[2] = base + 2;
		idx[3] = base;
		idx[4] = base + 2;
		idx[5] = base + 3;
	}

	return createWithTangents(mesh, vertices, 24, indices, 36);
}

Result createPlane(Mesh &mesh, f32 width, f32 depth, u32 segmentsX, u32 segmentsZ, const Color &color)
{
	if (segmentsX == 0 || segmentsZ == 0)
		return Result::ErrInvalidArgument;
	const u32 cols = segmentsX + 1, rows = segmentsZ + 1;
	if (cols * rows > kMaxVertices)
		return Result::ErrInvalidArgument;

	Builder b(cols * rows, segmentsX * segmentsZ * 6, color);
	if (!b.ok())
		return Result::ErrOutOfMemory;

	for (u32 j = 0; j < rows; ++j) {
		const f32 v = static_cast<f32>(j) / static_cast<f32>(segmentsZ);
		for (u32 i = 0; i < cols; ++i) {
			const f32 u = static_cast<f32>(i) / static_cast<f32>(segmentsX);
			b.vertex((u - 0.5f) * width, 0.0f, (v - 0.5f) * depth, 0.0f, 1.0f, 0.0f, u, v);
		}
	}
	// a = (i, j), b = (i+1, j), c = (i+1, j+1), d = (i, j+1); (a, d, b) faces +Y.
	for (u32 j = 0; j < segmentsZ; ++j) {
		for (u32 i = 0; i < segmentsX; ++i) {
			const u32 a = j * cols + i, bb = a + 1, d = a + cols, c = d + 1;
			b.triangle(a, d, bb);
			b.triangle(bb, d, c);
		}
	}
	return b.upload(mesh);
}

Result createSphere(Mesh &mesh, f32 radius, u32 slices, u32 stacks, const Color &color)
{
	if (slices < 3 || stacks < 2)
		return Result::ErrInvalidArgument;
	const u32 cols = slices + 1, rows = stacks + 1;
	if (cols * rows > kMaxVertices)
		return Result::ErrInvalidArgument;

	Builder b(cols * rows, slices * (stacks - 1) * 6, color);
	if (!b.ok())
		return Result::ErrOutOfMemory;

	// Row i: polar angle from the north pole; column j: azimuth from +Z towards +X.
	// The seam column is duplicated so UVs wrap cleanly.
	for (u32 i = 0; i < rows; ++i) {
		const f32 v = static_cast<f32>(i) / static_cast<f32>(stacks);
		const f32 phi = v * kPi;
		const f32 sp = sinf(phi), cp = cosf(phi);
		for (u32 j = 0; j < cols; ++j) {
			const f32 u = static_cast<f32>(j) / static_cast<f32>(slices);
			const f32 theta = u * 2.0f * kPi;
			const f32 nx = sp * sinf(theta), ny = cp, nz = sp * cosf(theta);
			b.vertex(radius * nx, radius * ny, radius * nz, nx, ny, nz, u, v);
		}
	}
	// a = (i, j), b = (i, j+1), c = (i+1, j+1), d = (i+1, j): (a, d, b) and (b, d, c) face outward.
	// The triangle touching a pole is degenerate there and skipped.
	for (u32 i = 0; i < stacks; ++i) {
		for (u32 j = 0; j < slices; ++j) {
			const u32 a = i * cols + j, bb = a + 1, d = a + cols, c = d + 1;
			if (i != 0)
				b.triangle(a, d, bb);
			if (i != stacks - 1)
				b.triangle(bb, d, c);
		}
	}
	return b.upload(mesh);
}

Result createCapsule(Mesh &mesh, f32 radius, f32 halfHeight, u32 slices, u32 stacks, const Color &color)
{
	if (slices < 3 || stacks < 2 || stacks % 2 || halfHeight < 0.0f)
		return Result::ErrInvalidArgument;
	const u32 cols = slices + 1, rows = stacks + 2;		// the equator twice: at both ends of the cylinder
	if (cols * rows > kMaxVertices)
		return Result::ErrInvalidArgument;

	Builder b(cols * rows, slices * stacks * 6, color);
	if (!b.ok())
		return Result::ErrOutOfMemory;

	// As createSphere, pulled apart at the equator. v: along the surface from pole to pole.
	const f32 length = kPi * radius + 2.0f * halfHeight;
	for (u32 i = 0; i < rows; ++i) {
		const bool upper = i <= stacks / 2;
		const f32 phi = kPi * static_cast<f32>(upper ? i : i - 1) / static_cast<f32>(stacks);
		const f32 sp = sinf(phi), cp = cosf(phi);
		const f32 y = radius * cp + (upper ? halfHeight : -halfHeight);
		const f32 v = (radius * phi + (upper ? 0.0f : 2.0f * halfHeight)) / length;
		for (u32 j = 0; j < cols; ++j) {
			const f32 u = static_cast<f32>(j) / static_cast<f32>(slices);
			const f32 theta = u * 2.0f * kPi;
			const f32 nx = sp * sinf(theta), nz = sp * cosf(theta);
			b.vertex(radius * nx, y, radius * nz, nx, cp, nz, u, v);
		}
	}
	for (u32 i = 0; i + 1 < rows; ++i) {
		for (u32 j = 0; j < slices; ++j) {
			const u32 a = i * cols + j, bb = a + 1, d = a + cols, c = d + 1;
			if (i != 0)
				b.triangle(a, d, bb);
			if (i != rows - 2)
				b.triangle(bb, d, c);
		}
	}
	return b.upload(mesh);
}

Result createCylinder(Mesh &mesh, f32 radius, f32 height, u32 slices, const Color &color)
{
	if (slices < 3)
		return Result::ErrInvalidArgument;
	const u32 cols = slices + 1;
	const u32 capVerts = cols + 1;
	Builder b(2 * cols + 2 * capVerts, slices * 6 + 2 * slices * 3, color);
	if (!b.ok())
		return Result::ErrOutOfMemory;

	const f32 h = height * 0.5f;
	const u16 top = 0;
	for (u32 row = 0; row < 2; ++row) {
		const f32 y = row == 0 ? h : -h;
		for (u32 j = 0; j < cols; ++j) {
			const f32 u = static_cast<f32>(j) / static_cast<f32>(slices);
			const f32 t = u * 2.0f * kPi;
			const f32 s = sinf(t), c = cosf(t);
			b.vertex(radius * s, y, radius * c, s, 0.0f, c, u, static_cast<f32>(row));
		}
	}
	for (u32 j = 0; j < slices; ++j) {
		const u32 a = top + j, bb = a + 1, d = a + cols, c = d + 1;
		b.triangle(a, d, bb);
		b.triangle(bb, d, c);
	}
	addCap(b, radius, h, slices, true);
	addCap(b, radius, -h, slices, false);
	return b.upload(mesh);
}

Result createCone(Mesh &mesh, f32 radius, f32 height, u32 slices, const Color &color)
{
	if (slices < 3 || height <= 0.0f)
		return Result::ErrInvalidArgument;
	const u32 cols = slices + 1;
	Builder b(slices + cols + cols + 1, slices * 3 + slices * 3, color);
	if (!b.ok())
		return Result::ErrOutOfMemory;

	const f32 h = height * 0.5f;
	// Side normal: perpendicular to the slant, (height * dir, radius) normalised.
	const f32 inv = 1.0f / sqrtf(height * height + radius * radius);
	const f32 nr = height * inv, ny = radius * inv;

	// One apex vertex per slice, with the normal of the slice's middle, so shading stays smooth.
	const u16 apex = 0;
	for (u32 j = 0; j < slices; ++j) {
		const f32 u = (static_cast<f32>(j) + 0.5f) / static_cast<f32>(slices);
		const f32 t = u * 2.0f * kPi;
		b.vertex(0.0f, h, 0.0f, nr * sinf(t), ny, nr * cosf(t), u, 0.0f);
	}
	const u16 base = static_cast<u16>(slices);
	for (u32 j = 0; j < cols; ++j) {
		const f32 u = static_cast<f32>(j) / static_cast<f32>(slices);
		const f32 t = u * 2.0f * kPi;
		const f32 s = sinf(t), c = cosf(t);
		b.vertex(radius * s, -h, radius * c, nr * s, ny, nr * c, u, 1.0f);
	}
	for (u32 j = 0; j < slices; ++j)
		b.triangle(apex + j, base + j, base + j + 1);
	addCap(b, radius, -h, slices, false);
	return b.upload(mesh);
}

Result createTorus(Mesh &mesh, f32 majorRadius, f32 minorRadius, u32 majorSegments, u32 minorSegments,
				   const Color &color)
{
	if (majorSegments < 3 || minorSegments < 3)
		return Result::ErrInvalidArgument;
	const u32 cols = majorSegments + 1, rows = minorSegments + 1;
	if (cols * rows > kMaxVertices)
		return Result::ErrInvalidArgument;

	Builder b(cols * rows, majorSegments * minorSegments * 6, color);
	if (!b.ok())
		return Result::ErrOutOfMemory;

	// Row i: angle around the tube (0 = outer equator, increasing upwards);
	// column j: angle around Y from +Z towards +X.
	for (u32 i = 0; i < rows; ++i) {
		const f32 v = static_cast<f32>(i) / static_cast<f32>(minorSegments);
		const f32 phi = v * 2.0f * kPi;
		const f32 sp = sinf(phi), cp = cosf(phi);
		for (u32 j = 0; j < cols; ++j) {
			const f32 u = static_cast<f32>(j) / static_cast<f32>(majorSegments);
			const f32 theta = u * 2.0f * kPi;
			const f32 st = sinf(theta), ct = cosf(theta);
			const f32 ring = majorRadius + minorRadius * cp;
			b.vertex(ring * st, minorRadius * sp, ring * ct, cp * st, sp, cp * ct, u, v);
		}
	}
	// a = (i, j), b = (i, j+1), c = (i+1, j+1), d = (i+1, j): (a, b, d) and (b, c, d) face outward.
	for (u32 i = 0; i < minorSegments; ++i) {
		for (u32 j = 0; j < majorSegments; ++j) {
			const u32 a = i * cols + j, bb = a + 1, d = a + cols, c = d + 1;
			b.triangle(a, bb, d);
			b.triangle(bb, c, d);
		}
	}
	return b.upload(mesh);
}

} // namespace Primitives
} // namespace nucleus
