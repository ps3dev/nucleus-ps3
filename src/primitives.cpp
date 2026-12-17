#include <nucleus/primitives.hpp>

namespace nucleus {
namespace Primitives {

namespace {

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

	return mesh.create(vertices, 24, indices, 36);
}

} // namespace Primitives
} // namespace nucleus
