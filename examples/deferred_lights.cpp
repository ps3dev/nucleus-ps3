// deferred_lights: 100 moving point lights, lit by the SPUs.
// With many lights the deferred modes are the ones to use: LightingMode::Deferred lights the
// picture on the GPU, DeferredSpu on the SPUs, which can add ambient occlusion. The materials stay
// the same in every mode.
//
// Cross: next lighting mode   Circle: ambient occlusion (DeferredSpu)   Start: quit

#include <math.h>
#include <stdio.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class DeferredLights : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.0f, 0.0f, 0.0f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litPoint_, BuiltinShaders::Id::LitPoint);
		if (ok(r)) r = Primitives::createPlane(floor_, 40.0f, 40.0f);
		if (ok(r)) r = Primitives::createCube(cube_);
		if (ok(r)) r = scene_.init(256, 256);
		if (ok(r)) r = jobs_.init();	// the SPUs' job queue
		if (ok(r)) r = scene_.initDeferred(renderer(), &jobs_);
		if (!ok(r))
			return r;
		// False when the mode's buffers did not fit: then the GPU lights.
		setMode(scene_.deferredSpuReady() ? LightingMode::DeferredSpu : LightingMode::Deferred);
		setOcclusion(true);

		material_.shader = &lit_;
		material_.lightShader = &litPoint_;	// used in Forward
		material_.diffuse = Color(0.8f, 0.8f, 0.8f);
		SceneNode *floor = scene_.createNode();
		if (!floor)
			return Result::ErrOutOfMemory;
		floor->setRenderable(&floor_, &material_);
		for (u32 i = 0; i < 100; ++i) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setPosition(Vector3(static_cast<f32>(i % 10) * 2.5f - 11.25f, 0.5f, static_cast<f32>(i / 10) * 2.5f - 11.25f));
			n->setRenderable(&cube_, &material_);
		}

		Lighting &lighting = scene_.lighting();
		lighting.ambient = Color(0.08f, 0.08f, 0.1f);
		lighting.directional.enabled = false;
		for (u32 i = 0; i < kLights; ++i) {
			PointLight &light = lighting.points[i];
			const f32 hue = static_cast<f32>(i) * 2.4f;
			light.color = Color(0.5f + 0.5f * cosf(hue), 0.5f + 0.5f * cosf(hue + 2.1f), 0.5f + 0.5f * cosf(hue + 4.2f));
			light.range = 3.5f;
			light.enabled = true;
		}

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 9.0f, 16.0f), Point3(0.0f, 0.0f, 1.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCross)) {
			const LightingMode mode = scene_.lightingMode();
			setMode(mode == LightingMode::Forward	 ? LightingMode::Deferred
					: mode == LightingMode::Deferred && scene_.deferredSpuReady() ? LightingMode::DeferredSpu
																				  : LightingMode::Forward);
		}
		if (input().pressed(BtnCircle))
			setOcclusion(!scene_.ambientOcclusion());

		time_ += dt;
		for (u32 i = 0; i < kLights; ++i) {
			const f32 a = static_cast<f32>(i) * 2.4f + time_ * 0.3f;
			const f32 radius = 1.2f * sqrtf(static_cast<f32>(i));
			scene_.lighting().points[i].position = Point3(cosf(a) * radius, 1.3f, sinf(a) * radius);
		}
	}

	void onRender(f32) override
	{
		static const char *const kNames[] = { "Forward", "Deferred", "DeferredSpu" };
		scene_.render(renderer(), camera_);
		debugText().printf(0, 2 * debugText().lineHeight(), "%s, occlusion %s   X: mode  O: occlusion  START: quit",
						   kNames[static_cast<u32>(scene_.lightingMode())], scene_.ambientOcclusion() ? "on" : "off");
	}

	void onShutdown() override
	{
		scene_.release();	// before the queue its jobs run on
		jobs_.release();
		cube_.release();
		floor_.release();
		litPoint_.release();
		lit_.release();
	}

private:
	static constexpr u32 kLights = 100;

	void setMode(LightingMode mode)
	{
		const Result r = scene_.setLightingMode(mode);
		if (!ok(r))
			printf("lighting mode: %s\n", resultString(r));
	}

	void setOcclusion(bool on)
	{
		Scene::AmbientOcclusion ao;
		ao.radius = 1.0f;
		ao.strength = 2.0f;
		scene_.setAmbientOcclusion(on ? &ao : nullptr);	// copied
	}

	SpuJobs jobs_;
	ShaderProgram lit_, litPoint_;
	Mesh floor_, cube_;
	Material material_;
	Scene scene_;
	Camera camera_;
	f32 time_ = 0.0f;
};

int main(int, const char **)
{
	static DeferredLights example;
	AppConfig config;
	// Room for DeferredSpu's buffers in main memory; the default 16 MB is too little for them.
	config.renderer.hostBufferSize = 48 * 1024 * 1024;
	return example.run(config);
}
