// scene_nodes: a hierarchy of nodes, a sun with a planet and its moon.
// A child node moves, turns and scales with its parent, so each part only knows its own motion.
// Hiding a node hides its children too.
//
// Cross: hide / show the planet and its moon   Start: quit

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class SceneNodes : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.02f, 0.02f, 0.05f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litPoint_, BuiltinShaders::Id::LitPoint);
		if (ok(r)) r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r)) r = Primitives::createSphere(sphere_, 1.0f, 32, 20);
		if (ok(r)) r = scene_.init(16, 16);
		if (!ok(r))
			return r;

		sunMaterial_.shader = &unlit_;	// it shines itself
		sunMaterial_.diffuse = Color(1.0f, 0.85f, 0.4f);
		planetMaterial_.shader = &lit_;
		planetMaterial_.lightShader = &litPoint_;	// takes the light from the sun
		planetMaterial_.diffuse = Color(0.3f, 0.5f, 0.9f);
		moonMaterial_ = planetMaterial_;
		moonMaterial_.diffuse = Color(0.7f, 0.7f, 0.7f);

		// sun
		//   orbit          turns: carries the planet around the sun
		//     planet
		//     moonOrbit    turns: carries the moon around the planet
		//       moon
		SceneNode *sun = scene_.createNode();
		orbit_ = scene_.createNode(sun);
		planet_ = scene_.createNode(orbit_);
		moonOrbit_ = scene_.createNode(orbit_);
		SceneNode *moon = scene_.createNode(moonOrbit_);
		if (!moon)	// the pool is full: then the last one fails too
			return Result::ErrOutOfMemory;
		sun->setRenderable(&sphere_, &sunMaterial_);
		planet_->setRenderable(&sphere_, &planetMaterial_);
		planet_->setPosition(Vector3(5.0f, 0.0f, 0.0f));	// all relative to the parent
		planet_->setScale(0.5f);
		moonOrbit_->setPosition(planet_->position());
		moon->setRenderable(&sphere_, &moonMaterial_);
		moon->setPosition(Vector3(1.2f, 0.0f, 0.0f));
		moon->setScale(0.15f);

		scene_.lighting().directional.enabled = false;
		PointLight &light = scene_.lighting().points[0];
		light.node = sun;	// at the sun, wherever it goes
		light.range = 20.0f;
		light.enabled = true;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 5.0f, 9.0f), Point3(0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCross))
			orbit_->setVisible(!orbit_->visible());
		time_ += dt;
		orbit_->setRotation(Quat::rotationY(time_ * 0.4f));
		planet_->setRotation(Quat::rotationY(time_ * 2.0f));
		moonOrbit_->setRotation(Quat::rotationY(time_ * 1.5f));
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
	}

	void onShutdown() override
	{
		scene_.release();
		sphere_.release();
		unlit_.release();
		litPoint_.release();
		lit_.release();
	}

private:
	ShaderProgram lit_, litPoint_, unlit_;
	Mesh sphere_;
	Material sunMaterial_, planetMaterial_, moonMaterial_;
	Scene scene_;
	SceneNode *orbit_ = nullptr;
	SceneNode *planet_ = nullptr;
	SceneNode *moonOrbit_ = nullptr;
	Camera camera_;
	f32 time_ = 0.0f;
};

int main(int, const char **)
{
	static SceneNodes example;
	return example.run();
}
