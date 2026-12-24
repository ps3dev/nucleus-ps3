// decals: scorch marks and dents projected onto surfaces.
// A Decal is a box in the world: the surfaces inside it get its texture, whatever their shape. With
// a normal map it also bends the light on them (in the deferred lighting modes).
//
// Cross: decals on / off   Start: quit

#include <math.h>
#include <stdlib.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class Decals : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.1f, 0.1f, 0.12f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litPoint_, BuiltinShaders::Id::LitPoint);
		if (ok(r)) r = Primitives::createPlane(floor_, 20.0f, 20.0f);
		if (ok(r)) r = Primitives::createCube(cube_, 1.5f);
		if (ok(r)) r = createMark();
		if (ok(r)) r = scene_.init(16, 16);
		if (ok(r)) r = scene_.initDeferred(renderer());	// for the relief
		if (ok(r)) r = scene_.setLightingMode(LightingMode::Deferred);
		if (!ok(r))
			return r;

		material_.shader = &lit_;
		material_.lightShader = &litPoint_;
		material_.diffuse = Color(0.7f, 0.68f, 0.6f);
		SceneNode *floor = scene_.createNode();
		SceneNode *cube = scene_.createNode();
		if (!cube)
			return Result::ErrOutOfMemory;
		floor->setRenderable(&floor_, &material_);
		cube->setPosition(Vector3(-1.5f, 0.75f, 0.0f));
		cube->setRenderable(&cube_, &material_);

		// A scorch mark half on the cube, half on the floor: the box reaches both.
		decals_[0].position = Point3(-0.8f, 0.75f, 0.6f);
		decals_[0].size = Vector3(2.0f, 2.0f, 2.0f);
		decals_[0].texture = &mark_;
		decals_[0].color = Color(0.1f, 0.08f, 0.06f, 0.9f);
		// On the cube's front: the box turned, so its y axis points out of the wall.
		decals_[1].position = Point3(-1.5f, 0.8f, 0.75f);
		decals_[1].orientation = Quat::rotationX(degToRad(90.0f));
		decals_[1].size = Vector3(0.8f, 0.4f, 0.8f);
		decals_[1].texture = &mark_;
		decals_[1].color = Color(0.7f, 0.1f, 0.05f);
		// A dent in the floor: only relief, no colour.
		decals_[2].position = Point3(1.5f, 0.0f, 0.5f);
		decals_[2].size = Vector3(2.0f, 0.5f, 2.0f);
		decals_[2].normalMap = &dent_;
		for (const Decal &d : decals_)
			if (!scene_.addDecal(&d))	// kept by pointer
				return Result::ErrOutOfMemory;

		scene_.lighting().directional.intensity = 0.5f;
		PointLight &light = scene_.lighting().points[0];	// circles low, which shows the relief
		light.range = 8.0f;
		light.enabled = true;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.5f, 3.0f, 5.0f), Point3(0.0f, 0.3f, 0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCross))
			for (Decal &d : decals_)
				d.visible = !d.visible;
		time_ += dt;
		scene_.lighting().points[0].position = Point3(1.5f + cosf(time_) * 2.0f, 0.8f, 0.5f + sinf(time_) * 2.0f);
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
	}

	void onShutdown() override
	{
		scene_.release();
		dent_.release();
		mark_.release();
		cube_.release();
		floor_.release();
		litPoint_.release();
		lit_.release();
	}

private:
	// A round mark whose alpha fades to 0 at the border, and a round dent, flat at the border.
	Result createMark()
	{
		constexpr u32 kSize = 128;
		Result r = Textures::createParticle(mark_, kSize, 0.3f);
		f32 *heights = static_cast<f32 *>(malloc(kSize * kSize * sizeof(f32)));
		if (!heights)
			return Result::ErrOutOfMemory;
		for (u32 y = 0; y < kSize; ++y) {
			for (u32 x = 0; x < kSize; ++x) {
				const f32 dx = (static_cast<f32>(x) + 0.5f) / (kSize / 2) - 1.0f;
				const f32 dy = (static_cast<f32>(y) + 0.5f) / (kSize / 2) - 1.0f;
				const f32 d = sqrtf(dx * dx + dy * dy) / 0.9f;
				heights[y * kSize + x] = d < 1.0f ? -0.5f - 0.5f * cosf(d * kPi) : 0.0f;	// -1 in the middle
			}
		}
		if (ok(r)) r = Textures::createNormalMap(dent_, heights, kSize, kSize, 25.0f);
		free(heights);
		return r;
	}

	ShaderProgram lit_, litPoint_;
	Mesh floor_, cube_;
	Texture mark_, dent_;
	Material material_;
	Decal decals_[3];
	Scene scene_;
	Camera camera_;
	f32 time_ = 0.0f;
};

int main(int, const char **)
{
	static Decals example;
	return example.run();
}
