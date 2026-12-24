// lights_shadows: a sun, a point light and a spot light, with shadows.
// A material receives point lights when it has a lightShader and spot lights when it has a
// spotShader. The sun and spot lights cast shadows once the scene has their shadow maps.
//
// Cross: sun   Circle: point light   Square: spot light   Start: quit

#include <math.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class LightsShadows : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.02f, 0.02f, 0.04f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litPoint_, BuiltinShaders::Id::LitPoint);
		if (ok(r)) r = BuiltinShaders::load(litSpot_, BuiltinShaders::Id::LitSpot);
		if (ok(r)) r = Primitives::createPlane(floor_, 30.0f, 30.0f);
		if (ok(r)) r = Primitives::createTorus(torus_, 0.8f, 0.3f);
		if (ok(r)) r = Primitives::createCylinder(column_, 0.3f, 2.0f);
		if (ok(r)) r = scene_.init(32, 32);
		if (ok(r)) r = scene_.initShadows(renderer());		// the sun's
		if (ok(r)) r = scene_.initSpotShadows(renderer());	// spot lights'
		if (!ok(r))
			return r;

		material_.shader = &lit_;
		material_.lightShader = &litPoint_;
		material_.spotShader = &litSpot_;
		material_.diffuse = Color(0.8f, 0.8f, 0.8f);

		SceneNode *floor = scene_.createNode();
		torusNode_ = scene_.createNode();
		if (!torusNode_)
			return Result::ErrOutOfMemory;
		floor->setRenderable(&floor_, &material_);
		torusNode_->setPosition(Vector3(0.0f, 1.4f, 0.0f));
		torusNode_->setRenderable(&torus_, &material_);
		for (u32 i = 0; i < 6; ++i) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			const f32 a = static_cast<f32>(i) * kPi / 3.0f;
			n->setPosition(Vector3(cosf(a) * 3.0f, 1.0f, sinf(a) * 3.0f));
			n->setRenderable(&column_, &material_);
		}

		Lighting &lighting = scene_.lighting();
		lighting.ambient = Color(0.05f, 0.05f, 0.08f);

		DirectionalLight &sun = lighting.directional;
		sun.direction = Vector3(-0.5f, -1.0f, -0.4f);
		sun.intensity = 0.5f;
		sun.castShadows = true;
		sun.shadowDistance = 25.0f;	// shorter: sharper

		PointLight &point = lighting.points[0];
		point.color = Color(1.0f, 0.5f, 0.2f);
		point.range = 5.0f;
		point.enabled = true;

		PointLight &spot = lighting.points[1];
		spot.position = Point3(0.0f, 6.0f, 2.0f);
		spot.direction = Vector3(0.0f, -1.0f, -0.35f);
		spot.color = Color(0.4f, 0.7f, 1.0f);
		spot.intensity = 2.0f;
		spot.range = 12.0f;
		spot.spotAngle = degToRad(28.0f);	// makes it a spot light: half the cone's angle
		spot.castShadows = true;
		spot.enabled = true;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 5.0f, 8.0f), Point3(0.0f, 0.5f, 0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		Lighting &lighting = scene_.lighting();	// may change every frame
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCross))
			lighting.directional.enabled = !lighting.directional.enabled;
		if (input().pressed(BtnCircle))
			lighting.points[0].enabled = !lighting.points[0].enabled;
		if (input().pressed(BtnSquare))
			lighting.points[1].enabled = !lighting.points[1].enabled;

		time_ += dt;
		lighting.points[0].position = Point3(cosf(time_) * 2.0f, 0.7f, sinf(time_) * 2.0f);
		torusNode_->setRotation(Quat::rotationY(time_ * 0.5f) * Quat::rotationX(degToRad(60.0f)));
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
		debugText().print(0, 2 * debugText().lineHeight(), "X: sun  O: point light  SQ: spot light  START: quit");
	}

	void onShutdown() override
	{
		scene_.release();
		column_.release();
		torus_.release();
		floor_.release();
		litSpot_.release();
		litPoint_.release();
		lit_.release();
	}

private:
	ShaderProgram lit_, litPoint_, litSpot_;
	Mesh floor_, torus_, column_;
	Material material_;
	Scene scene_;
	SceneNode *torusNode_ = nullptr;
	Camera camera_;
	f32 time_ = 0.0f;
};

int main(int, const char **)
{
	static LightsShadows example;
	return example.run();
}
