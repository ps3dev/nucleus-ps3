#include "village_view.hpp"

#include <math.h>
#include <stdlib.h>

#include <initializer_list>

#include <nucleus/material.hpp>
#include <nucleus/scene.hpp>

namespace lamplighter {

namespace {

// How many metres a surface's texture covers.
constexpr f32 kMetres[VillageView::kSurfaces] = {3.0f, 2.0f, 3.0f, 1.6f, 1.2f, 2.0f, 1.0f, 1.0f};

struct Builder {
	Vertex *vertices = nullptr;
	u16 *indices = nullptr;
	u32 vertexCount = 0, indexCount = 0;

	void vertex(const Vector3 &p, const Vector3 &n, f32 u, f32 v, const f32 *tint)
	{
		Vertex &x = vertices[vertexCount++];
		x = {{p.getX(), p.getY(), p.getZ()}, {n.getX(), n.getY(), n.getZ()}, {u, v}, {0, 0, 0, 255}};
		for (u32 i = 0; i < 3; ++i)
			x.color[i] = static_cast<u8>(255.0f * tint[i] + 0.5f);
	}
	void triangle(u32 a, u32 b, u32 c)
	{
		for (const u32 i : {a, b, c})
			indices[indexCount++] = static_cast<u16>(i);
	}

	void box(const Box &b, f32 metres)
	{
		const Quat turn = b.tiltX != 0.0f ? Quat::rotationX(b.tiltX) : Quat::rotationZ(b.tiltZ);
		const bool tilted = b.tiltX != 0.0f || b.tiltZ != 0.0f;
		const f32 half[3] = {b.half.getX(), b.half.getY(), b.half.getZ()};
		// Straight boxes take the texture from where they are in the world: neighbours match.
		const f32 origin[3] = {tilted ? 0.0f : b.centre.getX(), tilted ? 0.0f : b.centre.getY(), tilted ? 0.0f : b.centre.getZ()};
		for (u32 axis = 0; axis < 3; ++axis) {
			// The texture's right and up on this side's pair of faces.
			const u32 right = axis == 0 ? 2 : 0, up = axis == 1 ? 2 : 1;
			for (const f32 side : {-1.0f, 1.0f}) {
				if (axis == 1 && side < 0.0f && b.centre.getY() - half[1] < 0.01f)
					continue;	// on the ground: nobody sees it
				f32 n[3] = {};
				n[axis] = side;
				const u32 first = vertexCount;
				for (u32 k = 0; k < 4; ++k) {
					f32 p[3];
					p[axis] = side * half[axis];
					p[right] = (k == 1 || k == 2 ? 1.0f : -1.0f) * half[right];
					p[up] = (k >= 2 ? 1.0f : -1.0f) * half[up];
					f32 u = origin[right] + p[right], v = -(origin[up] + p[up]);
					if (tilted && axis == 1) {	// a roof: down the picture is down the slope
						u = b.tiltX != 0.0f ? p[0] : p[2];
						v = b.tiltX != 0.0f ? (b.tiltX > 0.0f ? p[2] : -p[2]) : (b.tiltZ < 0.0f ? p[0] : -p[0]);
					}
					vertex(Vector3(b.centre) + rotate(turn, Vector3(p[0], p[1], p[2])), rotate(turn, Vector3(n[0], n[1], n[2])), u / metres,
						   v / metres, b.tint);
				}
				// right x up points along +z, -x (axis 0) or -y (axis 1).
				const bool front = (axis == 2) == (side > 0.0f);
				triangle(first, first + (front ? 1 : 2), first + (front ? 2 : 1));
				triangle(first, first + (front ? 2 : 3), first + (front ? 3 : 2));
			}
		}
	}

	void gable(const Gable &g, f32 metres)
	{
		const Vector3 n = normalize(cross(g.b - g.a, g.top - g.a));
		const f32 wide = length(g.b - g.a), high = g.top.getY() - g.a.getY();
		const u32 first = vertexCount;
		vertex(Vector3(g.a), n, 0.0f, 0.0f, g.tint);
		vertex(Vector3(g.b), n, wide / metres, 0.0f, g.tint);
		vertex(Vector3(g.top), n, 0.5f * wide / metres, -high / metres, g.tint);
		triangle(first, first + 1, first + 2);
	}
};

u32 quarter(const Point3 &p) { return (p.getX() > 0.0f ? 1 : 0) + (p.getZ() > 0.0f ? 2 : 0); }

} // namespace

Result VillageView::create(const Village &village, Scene &scene, const Material *const materials[kSurfaces])
{
	Builder b;
	b.vertices = static_cast<Vertex *>(malloc(Village::kMaxBoxes * 24 * sizeof(Vertex)));
	b.indices = static_cast<u16 *>(malloc(Village::kMaxBoxes * 36 * sizeof(u16)));
	Result r = b.vertices && b.indices ? Result::Ok : Result::ErrOutOfMemory;
	for (u32 s = 0; s < kSurfaces && ok(r); ++s) {
		for (u32 q = 0; q < kQuarters && ok(r); ++q) {
			b.vertexCount = b.indexCount = 0;
			for (u32 i = 0; i < village.boxCount(); ++i) {
				const Box &x = village.box(i);
				if (static_cast<u32>(x.surface) == s && quarter(x.centre) == q)
					b.box(x, kMetres[s]);
			}
			for (u32 i = 0; static_cast<Surface>(s) == Surface::Plaster && i < village.gableCount(); ++i)
				if (quarter(village.gable(i).a) == q)
					b.gable(village.gable(i), kMetres[s]);
			if (!b.indexCount)
				continue;
			r = meshes_[s][q].create(b.vertices, b.vertexCount, b.indices, b.indexCount);
			if (!ok(r))
				break;
			SceneNode *n = scene.createNode();
			if (!n)
				r = Result::ErrOutOfMemory;
			else
				n->setRenderable(&meshes_[s][q], materials[s]);
		}
	}
	free(b.indices);
	free(b.vertices);
	return r;
}

void VillageView::release()
{
	for (auto &surface : meshes_)
		for (Mesh &m : surface)
			m.release();
}

} // namespace lamplighter
