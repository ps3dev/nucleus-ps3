// The terrain's tests, on the PC: HeightField and the patches that Terrain makes of it. Mesh is the
// engine's class with its data kept here instead of in RSX memory.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <vector>

#include <nucleus/scene.hpp>
#include <nucleus/terrain.hpp>

using namespace nucleus;

struct Kept {
	const Mesh *mesh;
	std::vector<Vertex> vertices;
	std::vector<u16> indices;
};
static std::vector<Kept> gMeshes;
static u32 gRoom = ~0u;	// meshes until RSX memory is full

namespace nucleus {
Mesh::~Mesh() { release(); }
Result Mesh::create(const Vertex *v, u32 vertexCount, const u16 *i, u32 indexCount, const TangentVertex *)
{
	if (gMeshes.size() >= gRoom)
		return Result::ErrRsxAlloc;
	for (u32 k = 0; k < indexCount; ++k) {
		if (i[k] >= vertexCount)
			return Result::ErrInvalidArgument;
	}
	gMeshes.push_back({ this, std::vector<Vertex>(v, v + vertexCount), std::vector<u16>(i, i + indexCount) });
	return Result::Ok;
}
void Mesh::release()
{
	for (size_t k = 0; k < gMeshes.size(); ++k) {
		if (gMeshes[k].mesh == this) {
			gMeshes.erase(gMeshes.begin() + static_cast<long>(k));
			return;
		}
	}
}
} // namespace nucleus

static int gFailed;
#define CHECK(c) do { if (!(c)) { printf("  %s:%d: %s\n", __FILE__, __LINE__, #c); ++gFailed; } } while (0)
static bool near(f32 a, f32 b, f32 by = 1e-4f) { return fabsf(a - b) <= by; }

static f32 hill(f32 x, f32 z) { return 6.0f * sinf(x * 0.11f) * cosf(z * 0.07f) + 0.8f * sinf(x * 0.7f + z * 0.5f); }

static std::vector<f32> hills(u32 nx, u32 nz, f32 spacing)
{
	std::vector<f32> h(nx * nz);
	for (u32 z = 0; z < nz; ++z)
		for (u32 x = 0; x < nx; ++x)
			h[z * nx + x] = hill(static_cast<f32>(x) * spacing, static_cast<f32>(z) * spacing);
	return h;
}

static void arguments()
{
	HeightField f;
	const f32 flat[4] = { 1, 2, 3, 4 };
	const f32 bad[4] = { 1, NAN, 3, 4 }, huge[4] = { 1, 2, INFINITY, 4 };
	CHECK(f.create(nullptr, 2, 2) == Result::ErrInvalidArgument);
	CHECK(f.create(flat, 1, 4) == Result::ErrInvalidArgument);
	CHECK(f.create(flat, 2, HeightField::kMaxPoints + 1) == Result::ErrInvalidArgument);
	CHECK(f.create(flat, 2, 2, 0.0f) == Result::ErrInvalidArgument);
	CHECK(f.create(flat, 2, 2, NAN) == Result::ErrInvalidArgument);
	CHECK(f.create(bad, 2, 2) == Result::ErrInvalidArgument && !f.valid());
	CHECK(f.create(huge, 2, 2) == Result::ErrInvalidArgument && !f.valid());
	CHECK(f.height(0, 0) == 0.0f && f.normal(0, 0).getY() == 1.0f && !f.contains(0, 0));
	CHECK(ok(f.create(flat, 2, 2, 2.0f, Point3(10.0f, 5.0f, -3.0f))));
	CHECK(f.lowest() == 1.0f && f.highest() == 4.0f);
	CHECK(f.origin().getX() == 9.0f && f.origin().getY() == 5.0f && f.origin().getZ() == -4.0f);
	Terrain t;
	HeightField none;
	CHECK(t.create(none) == Result::ErrInvalidArgument && !t.valid());
}

static void heights()
{
	HeightField f;
	const f32 h[4] = { 1, 2, 3, 7 };	// a, b (+x), c (+z), d
	CHECK(ok(f.create(h, 2, 2, 2.0f, Point3(10.0f, 5.0f, -3.0f))));
	CHECK(near(f.height(9, -4), 6) && near(f.height(11, -4), 7) && near(f.height(9, -2), 8) && near(f.height(11, -2), 12));
	CHECK(near(f.height(10, -3), 7.5f));			// on the diagonal, b to c
	CHECK(near(f.height(9.5f, -3.5f), 5 + 1.75f));	// in a b c
	CHECK(near(f.height(10.5f, -2.5f), 5 + 4.75f));	// in b c d
	CHECK(f.contains(9, -4) && f.contains(11, -2) && !f.contains(8.9f, -3) && !f.contains(10, -1.9f));
	CHECK(near(f.height(-100, -100), 6) && near(f.height(100, 100), 12) && near(f.height(NAN, NAN), 6));

	// a slope: the same height and direction everywhere
	std::vector<f32> s(20 * 30);
	for (u32 i = 0; i < s.size(); ++i)
		s[i] = 0.5f * static_cast<f32>(i % 20) - 0.25f * static_cast<f32>(i / 20);
	CHECK(ok(f.create(s.data(), 20, 30)));
	for (int i = 0; i < 1000; ++i) {
		const f32 x = -9.5f + 19.0f * static_cast<f32>(rand()) / static_cast<f32>(RAND_MAX);
		const f32 z = -14.5f + 29.0f * static_cast<f32>(rand()) / static_cast<f32>(RAND_MAX);
		const Vector3 n = f.normal(x, z);
		const f32 l = sqrtf(0.25f + 0.0625f + 1.0f);
		CHECK(near(f.height(x, z), 0.5f * (x + 9.5f) - 0.25f * (z + 14.5f)));
		CHECK(near(n.getX(), -0.5f / l) && near(n.getY(), 1.0f / l) && near(n.getZ(), 0.25f / l));
	}
}

// What is drawn: every triangle faces up, covers its part of the field once, lies where height() says,
// and the points of a border are the same in all patches, to the last bit.
static void patches(u32 nx, u32 nz, f32 spacing)
{
	HeightField f;
	Terrain t;
	const std::vector<f32> h = hills(nx, nz, spacing);
	CHECK(ok(f.create(h.data(), nx, nz, spacing, Point3(3.0f, -2.0f, 7.0f))));
	CHECK(ok(t.create(f)));
	CHECK(t.patchCount() == ((nx + 30) / 32) * ((nz + 30) / 32) && gMeshes.size() == t.patchCount());

	std::vector<Vertex> seen(nx * nz);
	std::vector<u8> has(nx * nz, 0), covered((nx - 1) * (nz - 1), 0);
	double area = 0.0;
	u32 different = 0, down = 0, off = 0, misses = 0, triangles = 0;
	for (const Kept &m : gMeshes) {
		u32 cache[24], at = 0;	// the GPU's vertex cache, as first in, first out
		memset(cache, 0xff, sizeof(cache));
		for (const Vertex &v : m.vertices) {
			const u32 x = static_cast<u32>(lroundf(v.uv[0] * static_cast<f32>(nx - 1)));
			const u32 z = static_cast<u32>(lroundf(v.uv[1] * static_cast<f32>(nz - 1)));
			const u32 i = z * nx + x;
			if (has[i] && memcmp(&seen[i], &v, sizeof(v)))
				++different;
			seen[i] = v;
			has[i] = 1;
		}
		for (size_t k = 0; k < m.indices.size(); k += 3) {
			const f32 *p[3];
			for (u32 c = 0; c < 3; ++c) {
				const u32 i = m.indices[k + c];
				p[c] = m.vertices[i].position;
				bool found = false;
				for (u32 e : cache)
					found = found || e == i;
				if (!found) {
					cache[at++ % 24] = i;
					++misses;
				}
			}
			const f32 up = (p[1][2] - p[0][2]) * (p[2][0] - p[0][0]) - (p[1][0] - p[0][0]) * (p[2][2] - p[0][2]);
			if (up <= 0.0f)
				++down;
			area += 0.5 * up;
			++triangles;
			const f32 mx = (p[0][0] + p[1][0] + p[2][0]) / 3, my = (p[0][1] + p[1][1] + p[2][1]) / 3;
			const f32 mz = (p[0][2] + p[1][2] + p[2][2]) / 3;
			if (!near(f.height(mx, mz), my, 2e-3f))
				++off;
			const u32 sx = static_cast<u32>((mx - f.origin().getX()) / spacing);
			const u32 sz = static_cast<u32>((mz - f.origin().getZ()) / spacing);
			++covered[sz * (nx - 1) + sx];
		}
	}
	u32 missing = 0, wrong = 0;
	for (u8 b : has)
		missing += !b;
	for (u8 b : covered)
		wrong += b != 2;
	CHECK(!different && !down && !off && !missing && !wrong);
	CHECK(fabs(area / (static_cast<double>(spacing) * spacing * (nx - 1) * (nz - 1)) - 1.0) < 1e-4);
	printf("  %u x %u: %u patches, %u triangles, %.2f vertices each through a cache of 24\n", nx, nz, t.patchCount(),
		   triangles, static_cast<double>(misses) / triangles);
	t.release();
	CHECK(gMeshes.empty() && !t.valid());
}

static void nodes()
{
	HeightField f;
	Terrain t;
	Scene small(3), large(64);
	int stand;
	const Material &material = reinterpret_cast<const Material &>(stand);
	const std::vector<f32> h = hills(65, 65, 1.0f);
	CHECK(t.addTo(large, material) == Result::ErrNotInitialized);
	CHECK(ok(f.create(h.data(), 65, 65)) && ok(t.create(f)) && t.patchCount() == 4);
	CHECK(t.addTo(small, material) == Result::ErrOutOfMemory);
	for (const SceneNode &n : small.nodes)
		CHECK(!n.used);
	SceneNode *made[4];
	CHECK(ok(t.addTo(large, material, made)));
	for (u32 i = 0; i < 4; ++i)
		CHECK(made[i] == &large.nodes[i] && made[i]->mesh == &t.patch(i) && made[i]->material == &material);
	CHECK(ok(t.addTo(large, material)) && large.nodes[7].used && !large.nodes[8].used);
	gRoom = 2;	// no RSX memory for the third patch
	CHECK(t.create(f) == Result::ErrRsxAlloc && !t.valid() && gMeshes.empty());
	gRoom = ~0u;
}

static void rawFile(const char *path)
{
	HeightField f;
	u8 raw[12] = { 0, 0, 0xff, 0xff, 0x00, 0x80, 1, 0, 0, 1, 0x34, 0x12 };
	FILE *o = fopen(path, "wb");
	CHECK(o && fwrite(raw, 1, 12, o) == 12);
	if (o)
		fclose(o);
	CHECK(ok(f.loadRaw16(path, 3, 2, 1.0f, 0.0f, 65535.0f)));
	const f32 expected[6] = { 0, 65535, 32768, 1, 256, 0x1234 };
	for (u32 i = 0; i < 6 && f.valid(); ++i)
		CHECK(near(f.heights()[i], expected[i], 0.01f));
	CHECK(ok(f.loadRaw16(path, 2, 3, 1.0f, -10.0f, 10.0f)) && near(f.lowest(), -10) && near(f.highest(), 10));
	CHECK(f.loadRaw16(path, 2, 2, 1.0f, 0.0f, 1.0f) == Result::ErrInvalidData && !f.valid());
	CHECK(f.loadRaw16(path, 4, 2, 1.0f, 0.0f, 1.0f) == Result::ErrInvalidData);
	CHECK(f.loadRaw16("/nowhere/at/all", 2, 2, 1.0f, 0.0f, 1.0f) == Result::ErrFileRead);
	remove(path);
}

int main(int argc, char **argv)
{
	arguments();
	heights();
	patches(257, 257, 1.0f);
	patches(2, 2, 0.5f);
	patches(34, 100, 0.75f);
	patches(33, 32, 2.0f);
	nodes();
	rawFile(argc > 1 ? argv[1] : "heights.raw");
	printf("test_terrain: %s\n", gFailed ? "FAILED" : "all passed");
	return gFailed != 0;
}
