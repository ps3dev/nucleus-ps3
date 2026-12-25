// terrain: hills made of a grid of heights, with columns standing on them.
// HeightField keeps the heights and answers how high the ground is at a place; Terrain draws them, in
// patches, so that the scene leaves out what is out of view.
//
// Sticks: fly (see FlyCameraController)   Cross: stay on the ground, or fly   Start: quit

#include <math.h>
#include <stdlib.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

// Random values at whole numbers, smooth in between; the same again after `period`.
static f32 noise(f32 x, f32 y, u32 period)
{
	const f32 fx = floorf(x), fy = floorf(y);
	const f32 tx = x - fx, ty = y - fy, sx = tx * tx * (3.0f - 2.0f * tx), sy = ty * ty * (3.0f - 2.0f * ty);
	const auto value = [&](u32 dx, u32 dy) {
		u32 h = (static_cast<u32>(fx) + dx) % period * 374761393u + (static_cast<u32>(fy) + dy) % period * 668265263u;
		h = (h ^ (h >> 13)) * 1274126177u;
		return static_cast<f32>((h ^ (h >> 16)) & 0xffff) / 65535.0f;
	};
	const f32 a = value(0, 0) + (value(1, 0) - value(0, 0)) * sx;
	const f32 b = value(0, 1) + (value(1, 1) - value(0, 1)) * sx;
	return a + (b - a) * sy;
}

class TerrainExample : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.55f, 0.7f, 0.9f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = createHeights();
		if (ok(r)) r = terrain_.create(field_);
		if (ok(r)) r = createGrass();
		if (ok(r)) r = Primitives::createCylinder(column_, 0.4f, 5.0f);
		if (ok(r)) r = scene_.init(128, 128);
		if (ok(r)) r = scene_.initShadows(renderer());
		if (!ok(r))
			return r;

		ground_.shader = &lit_;
		ground_.diffuseMap = &grass_;
		ground_.uvTransform = Vector4(64.0f, 64.0f, 0.0f, 0.0f);	// repeats every 4 units
		ground_.specular = Color(0.0f, 0.0f, 0.0f);
		ground_.castShadows = false;	// the hills take shadows, but cast none: saves GPU time
		r = terrain_.addTo(scene_, ground_);
		if (!ok(r))
			return r;

		stone_.shader = &lit_;
		stone_.diffuse = Color(0.75f, 0.7f, 0.65f);
		for (u32 i = 0; i < 24; ++i) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			const f32 a = static_cast<f32>(i) * 2.4f, d = 7.0f * sqrtf(static_cast<f32>(i) + 1.0f);
			const f32 x = cosf(a) * d, z = sinf(a) * d;
			n->setPosition(Vector3(x, field_.height(x, z) + 2.0f, z));	// half a unit deep in the ground
			n->setRenderable(&column_, &stone_);
		}

		Lighting &lighting = scene_.lighting();
		lighting.ambient = Color(0.25f, 0.3f, 0.35f);
		DirectionalLight &sun = lighting.directional;
		sun.direction = Vector3(-0.6f, -0.7f, -0.4f);
		sun.color = Color(1.0f, 0.95f, 0.85f);
		sun.castShadows = true;
		sun.shadowDistance = 80.0f;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.2f, 400.0f);
		const f32 y = field_.height(0.0f, 40.0f);
		camera_.lookAt(Point3(0.0f, y + 12.0f, 40.0f), Point3(0.0f, y, 0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCross))
			walk_ = !walk_;
		fly_.update(input(), dt, camera_);
		// Eyes 1.7 above the ground on foot; in the air, not below it.
		Point3 p = camera_.position();
		const f32 eyes = field_.height(p.getX(), p.getZ()) + 1.7f;
		if (walk_ || p.getY() < eyes)
			camera_.setPosition(Point3(p.getX(), eyes, p.getZ()));
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
		debugText().printf(0, 2 * debugText().lineHeight(), "%s   sticks: move  X: walk or fly  START: quit",
						   walk_ ? "on foot" : "flying");
	}

	void onShutdown() override
	{
		scene_.release();
		terrain_.release();
		field_.release();
		column_.release();
		grass_.release();
		lit_.release();
	}

private:
	// Hills of 64 units, with smaller ones on them.
	Result createHeights()
	{
		constexpr u32 kPoints = 257;
		f32 *heights = static_cast<f32 *>(malloc(kPoints * kPoints * sizeof(f32)));
		if (!heights)
			return Result::ErrOutOfMemory;
		for (u32 z = 0; z < kPoints; ++z)
			for (u32 x = 0; x < kPoints; ++x) {
				f32 h = 0.0f, size = 64.0f, rise = 16.0f;
				for (u32 k = 0; k < 4; ++k, size *= 0.5f, rise *= 0.4f)
					h += rise * noise(static_cast<f32>(x) / size, static_cast<f32>(z) / size, 1024);
				heights[z * kPoints + x] = h;
			}
		const Result r = field_.create(heights, kPoints, kPoints, 1.0f);
		free(heights);
		return r;
	}

	Result createGrass()
	{
		constexpr u32 kSize = 256;
		u32 *pixels = static_cast<u32 *>(malloc(kSize * kSize * sizeof(u32)));
		if (!pixels)
			return Result::ErrOutOfMemory;
		for (u32 y = 0; y < kSize; ++y)
			for (u32 x = 0; x < kSize; ++x) {
				const f32 u = static_cast<f32>(x), v = static_cast<f32>(y);
				const f32 n = 0.5f * noise(u / 32.0f, v / 32.0f, 8) + 0.5f * noise(u / 2.0f, v / 2.0f, 128);
				pixels[y * kSize + x] = Color(0.2f + 0.2f * n, 0.32f + 0.25f * n, 0.12f + 0.1f * n).toARGB32();
			}
		TextureOptions options;
		options.sampler.maxAnisotropy = 4;	// the ground is mostly seen at a flat angle
		const Result r = grass_.create(pixels, kSize, kSize, options);
		free(pixels);
		return r;
	}

	ShaderProgram lit_;
	HeightField field_;
	Terrain terrain_;
	Mesh column_;
	Texture grass_;
	Material ground_, stone_;
	Scene scene_;
	Camera camera_;
	FlyCameraController fly_;
	bool walk_ = false;
};

int main(int, const char **)
{
	static TerrainExample example;
	return example.run();
}
