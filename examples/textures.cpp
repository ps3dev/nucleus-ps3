// textures: textures from code and from a PNG, tiling, and a normal map.
// The PNG is linked into the program (bin2o, see the Makefile); Textures::loadFile() reads one
// from a file instead, and takes JPEG and DDS too.
//
// Start: quit

#include <math.h>
#include <stdlib.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

#include "emblem_png.h"	// data/emblem.png of texture_demo, linked in with bin2o

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class TexturesExample : public Application {
protected:
	Result onInit() override
	{
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litNormalMap_, BuiltinShaders::Id::LitNormalMap);
		if (ok(r)) r = Primitives::createCube(cube_, 1.5f);
		if (ok(r)) r = Primitives::createPlane(floor_, 40.0f, 40.0f);
		if (ok(r)) r = scene_.init(16, 16);

		// How it is made and sampled: mip levels are on by default.
		TextureOptions options;
		options.sampler.maxAnisotropy = 8;	// sharper at a flat angle, such as a floor
		if (ok(r)) r = Textures::createChecker(checker_, 256, 8, Color(0.8f, 0.8f, 0.8f), Color(0.4f, 0.4f, 0.45f), options);
		if (ok(r)) r = Textures::load(emblem_, emblem_png, emblem_png_size);
		if (ok(r)) r = createBumps();
		if (!ok(r))
			return r;

		floorMaterial_.shader = &lit_;
		floorMaterial_.diffuseMap = &checker_;
		floorMaterial_.uvTransform = Vector4(10.0f, 10.0f, 0.0f, 0.0f);	// tiled 10 x 10 times
		imageMaterial_.shader = &lit_;
		imageMaterial_.diffuseMap = &emblem_;
		bumpMaterial_.shader = &litNormalMap_;	// only the normal-mapped shaders read normalMap
		bumpMaterial_.normalMap = &bumps_;
		bumpMaterial_.diffuse = Color(0.7f, 0.45f, 0.3f);

		SceneNode *floor = scene_.createNode();
		for (SceneNode *&n : cubes_)
			n = scene_.createNode();
		if (!cubes_[1])
			return Result::ErrOutOfMemory;
		floor->setPosition(Vector3(0.0f, -1.0f, 0.0f));
		floor->setRenderable(&floor_, &floorMaterial_);
		cubes_[0]->setPosition(Vector3(-1.5f, 0.2f, 0.0f));
		cubes_[0]->setRenderable(&cube_, &imageMaterial_);
		cubes_[1]->setPosition(Vector3(1.5f, 0.2f, 0.0f));
		cubes_[1]->setRenderable(&cube_, &bumpMaterial_);

		scene_.lighting().directional.direction = Vector3(-0.6f, -1.0f, -0.5f);
		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 1.5f, 5.0f), Point3(0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		angle_ += dt * 0.5f;
		for (SceneNode *n : cubes_)
			n->setRotation(Quat::rotationY(angle_));
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
	}

	void onShutdown() override
	{
		scene_.release();
		bumps_.release();
		emblem_.release();
		checker_.release();
		floor_.release();
		cube_.release();
		litNormalMap_.release();
		lit_.release();
	}

private:
	// A normal map from a height field: round bumps that repeat without a seam.
	Result createBumps()
	{
		constexpr u32 kSize = 128;
		f32 *heights = static_cast<f32 *>(malloc(kSize * kSize * sizeof(f32)));
		if (!heights)
			return Result::ErrOutOfMemory;
		const f32 step = 2.0f * kPi * 4.0f / kSize;	// 4 waves
		for (u32 y = 0; y < kSize; ++y)
			for (u32 x = 0; x < kSize; ++x)
				heights[y * kSize + x] = sinf(static_cast<f32>(x) * step) * sinf(static_cast<f32>(y) * step);
		const Result r = Textures::createNormalMap(bumps_, heights, kSize, kSize, 3.0f);
		free(heights);
		return r;
	}

	ShaderProgram lit_, litNormalMap_;
	Mesh cube_, floor_;
	Texture checker_, emblem_, bumps_;
	Material floorMaterial_, imageMaterial_, bumpMaterial_;
	Scene scene_;
	SceneNode *cubes_[2] = {};
	Camera camera_;
	f32 angle_ = 0.0f;
};

int main(int, const char **)
{
	static TexturesExample example;
	return example.run();
}
