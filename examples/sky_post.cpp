// sky_post: a sky that the scene reflects, tone mapping, bloom and fog.
// Scene::setSky() draws a cube map behind everything, Scene::setEnvironment() has materials with an
// envShader reflect it. PostProcess draws the frame in half floats, so light may exceed 1: the
// bright parts glow (bloom) and are bent into the screen's range (tone mapping).
//
// Cross: post-processing   Circle: fog   Square: FXAA   Up / Down: exposure   Start: quit

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class SkyPost : public Application {
protected:
	Result onInit() override
	{
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litEnv_, BuiltinShaders::Id::LitEnv);
		if (ok(r)) r = Primitives::createSphere(sphere_, 1.0f, 40, 24);
		if (ok(r)) r = Primitives::createPlane(floor_, 200.0f, 200.0f);
		if (ok(r)) r = scene_.init(64, 64);
		if (ok(r)) r = post_.init(renderer());	// on from here
		if (!ok(r))
			return r;

		// The sky, with the sun where the light comes from. Two cube maps: half floats to look
		// at, 8 bits to reflect (faster to read).
		DirectionalLight &sun = scene_.lighting().directional;
		sun.direction = Vector3(0.3f, -0.3f, 0.9f);
		sun.color = Color(1.0f, 0.95f, 0.85f);
		Textures::SkyDesc sky;
		sky.sunDirection[0] = -0.3f;
		sky.sunDirection[1] = 0.3f;
		sky.sunDirection[2] = -0.9f;
		r = Textures::createSky(skyTexture_, 256, sky);
		sky.halfFloat = false;
		if (ok(r)) r = Textures::createSky(envTexture_, 128, sky);
		if (!ok(r))
			return r;
		scene_.setSky(&skyTexture_);
		scene_.setEnvironment(&envTexture_, 0.8f);
		scene_.lighting().ambient = Color(0.12f, 0.15f, 0.2f);			// from the sky
		scene_.lighting().ambientGround = Color(0.08f, 0.07f, 0.06f);	// from the ground

		floorMaterial_.shader = &lit_;
		floorMaterial_.envShader = &litEnv_;
		floorMaterial_.diffuse = Color(0.35f, 0.35f, 0.32f);
		floorMaterial_.specular = Color(0.05f, 0.05f, 0.05f);
		SceneNode *floor = scene_.createNode();
		if (!floor)
			return Result::ErrOutOfMemory;
		floor->setRenderable(&floor_, &floorMaterial_);
		// From satin to polished: shininess decides how blurred the reflection is (much below 32 the
		// cube map's faces begin to show).
		for (u32 i = 0; i < kBalls; ++i) {
			Material &m = ballMaterials_[i];
			m.shader = &lit_;
			m.envShader = &litEnv_;	// drawn instead of shader while there is an environment
			m.diffuse = Color(0.15f, 0.15f, 0.18f);
			m.specular = Color(0.8f, 0.7f, 0.5f);
			m.shininess = 32.0f * static_cast<f32>(1u << i);	// 32 to 512
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setPosition(Vector3(static_cast<f32>(i) * 2.5f - 5.0f, 1.0f, static_cast<f32>(i) * -4.0f));
			n->setRenderable(&sphere_, &m);
		}
		setFog(true);

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 300.0f);
		camera_.lookAt(Point3(-3.0f, 2.0f, 8.0f), Point3(-1.0f, 2.5f, -4.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCross))
			post_.setEnabled(!post_.enabled());
		if (input().pressed(BtnCircle))
			setFog(post_.fog() == nullptr);
		if (input().pressed(BtnSquare))
			post_.setFxaa(!post_.fxaa());
		if (input().held(BtnUp))
			post_.setExposure(post_.exposure() * (1.0f + dt));
		if (input().held(BtnDown))
			post_.setExposure(post_.exposure() / (1.0f + dt));
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
		post_.apply(renderer(), &camera_);	// once the scene is drawn; text goes on top, untouched
		debugText().printf(0, 2 * debugText().lineHeight(), "post %s  fog %s  FXAA %s  exposure %.2f",
						   post_.enabled() ? "on" : "off", post_.fog() ? "on" : "off", post_.fxaa() ? "on" : "off",
						   post_.exposure());
	}

	void onShutdown() override
	{
		post_.release();
		scene_.release();
		envTexture_.release();
		skyTexture_.release();
		floor_.release();
		sphere_.release();
		litEnv_.release();
		lit_.release();
	}

private:
	static constexpr u32 kBalls = 5;

	void setFog(bool on)
	{
		Fog fog;
		fog.start = 10.0f;
		fog.density = 0.02f;
		fog.cubeMap = &envTexture_;	// the fog has the sky's colours
		post_.setFog(on ? &fog : nullptr);	// copied
	}

	ShaderProgram lit_, litEnv_;
	Mesh sphere_, floor_;
	Texture skyTexture_, envTexture_;
	Material floorMaterial_, ballMaterials_[kBalls];
	Scene scene_;
	PostProcess post_;
	Camera camera_;
};

int main(int, const char **)
{
	static SkyPost example;
	return example.run();
}
