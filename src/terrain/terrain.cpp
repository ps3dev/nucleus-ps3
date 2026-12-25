#include <nucleus/terrain.hpp>

#include <stdlib.h>

#include <new>

#include <nucleus/scene.hpp>

namespace nucleus {

namespace {

constexpr u32 kSquares = Terrain::kPatchSquares;
constexpr u32 kPatchPoints = (kSquares + 1) * (kSquares + 1);
constexpr u32 kPatchIndices = kSquares * kSquares * 6;
// The triangles go in columns this wide, so that a row's points are still in the GPU's vertex cache
// when the next row needs them.
constexpr u32 kColumn = 8;

struct Buffers {
	Vertex vertices[kPatchPoints];
	u16 indices[kPatchIndices];
};

// The patch from the point (x0, z0) on, w by h squares.
Result createPatch(const HeightField &field, u32 x0, u32 z0, u32 w, u32 h, Buffers &b, Mesh &mesh)
{
	const Point3 &origin = field.origin();
	const f32 du = 1.0f / static_cast<f32>(field.pointsX() - 1), dv = 1.0f / static_cast<f32>(field.pointsZ() - 1);

	// In the world, not from the patch's own corner: the points of a border come out the same to the
	// last bit in both patches, and so do their pixels.
	Vertex *v = b.vertices;
	for (u32 z = z0; z <= z0 + h; ++z) {
		const f32 *row = field.heights() + z * field.pointsX();
		for (u32 x = x0; x <= x0 + w; ++x, ++v) {
			const Vector3 n = field.pointNormal(x, z);
			v->position[0] = origin.getX() + static_cast<f32>(x) * field.spacing();
			v->position[1] = origin.getY() + row[x];
			v->position[2] = origin.getZ() + static_cast<f32>(z) * field.spacing();
			v->normal[0] = n.getX();
			v->normal[1] = n.getY();
			v->normal[2] = n.getZ();
			v->uv[0] = static_cast<f32>(x) * du;
			v->uv[1] = static_cast<f32>(z) * dv;
			for (u32 k = 0; k < 4; ++k)
				v->color[k] = 255;
		}
	}

	u16 *i = b.indices;
	for (u32 from = 0; from < w; from += kColumn) {
		const u32 to = from + kColumn < w ? from + kColumn : w;
		for (u32 z = 0; z < h; ++z) {
			for (u32 x = from; x < to; ++x) {
				const u16 a = static_cast<u16>(z * (w + 1) + x), c = static_cast<u16>(a + w + 1);
				*i++ = a;						// a -- a + 1	+x
				*i++ = c;						// |  /  |
				*i++ = static_cast<u16>(a + 1);	// c -- c + 1
				*i++ = static_cast<u16>(a + 1);	// +z
				*i++ = c;
				*i++ = static_cast<u16>(c + 1);
			}
		}
	}
	return mesh.create(b.vertices, (w + 1) * (h + 1), b.indices, static_cast<u32>(i - b.indices));
}

} // namespace

Terrain::~Terrain()
{
	release();
}

Result Terrain::create(const HeightField &field)
{
	if (!field.valid())
		return Result::ErrInvalidArgument;
	release();

	const u32 squaresX = field.pointsX() - 1, squaresZ = field.pointsZ() - 1;
	const u32 countX = (squaresX + kSquares - 1) / kSquares, countZ = (squaresZ + kSquares - 1) / kSquares;
	Buffers *b = static_cast<Buffers *>(malloc(sizeof(Buffers)));
	patches_ = new (std::nothrow) Mesh[countX * countZ];
	Result r = b && patches_ ? Result::Ok : Result::ErrOutOfMemory;
	patchCount_ = countX * countZ;
	for (u32 i = 0; i < patchCount_ && ok(r); ++i) {
		const u32 x0 = i % countX * kSquares, z0 = i / countX * kSquares;
		const u32 w = squaresX - x0 < kSquares ? squaresX - x0 : kSquares;
		const u32 h = squaresZ - z0 < kSquares ? squaresZ - z0 : kSquares;
		r = createPatch(field, x0, z0, w, h, *b, patches_[i]);
	}
	free(b);
	if (!ok(r))
		release();
	return r;
}

void Terrain::release()
{
	delete[] patches_;
	patches_ = nullptr;
	patchCount_ = 0;
}

Result Terrain::addTo(Scene &scene, const Material &material, SceneNode **nodes) const
{
	if (!patches_)
		return Result::ErrNotInitialized;
	SceneNode **made = nodes ? nodes : static_cast<SceneNode **>(malloc(patchCount_ * sizeof(SceneNode *)));
	if (!made)
		return Result::ErrOutOfMemory;
	Result r = Result::Ok;
	for (u32 i = 0; i < patchCount_ && ok(r); ++i) {
		made[i] = scene.createNode();
		if (made[i]) {
			made[i]->setRenderable(&patches_[i], &material);
			continue;
		}
		while (i > 0)
			scene.destroyNode(made[--i]);
		r = Result::ErrOutOfMemory;
	}
	if (!nodes)
		free(made);
	return r;
}

} // namespace nucleus
