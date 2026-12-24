// materials: opaque, cut-out, glass and glowing surfaces.
// Material::blend chooses how a surface combines with what is behind it. The scene draws opaque
// objects first, then cut-out ones, then the blended ones from back to front.
//
// Start: quit

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class Materials : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.1f, 0.12f, 0.18f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r)) r = Primitives::createSphere(sphere_, 0.8f, 32, 20);
		if (ok(r)) r = Primitives::createCube(cube_, 1.3f);
		if (ok(r)) r = Primitives::createPlane(wall_, 12.0f, 5.0f);
		// Every other cell has alpha 0: holes for the cut-out material.
		if (ok(r)) r = Textures::createChecker(holes_, 64, 4, Color(0.8f, 0.7f, 0.3f), Color(0.8f, 0.7f, 0.3f, 0.0f));
		if (ok(r)) r = Textures::createChecker(checker_, 128, 8, Color(0.5f, 0.5f, 0.55f), Color(0.3f, 0.3f, 0.35f));
		if (ok(r)) r = scene_.init(16, 16);
		if (!ok(r))
			return r;

		wallMaterial_.shader = &lit_;
		wallMaterial_.diffuseMap = &checker_;

		// Opaque: a small, bright highlight.
		shiny_.shader = &lit_;
		shiny_.diffuse = Color(0.7f, 0.1f, 0.1f);
		shiny_.specular = Color(1.0f, 1.0f, 1.0f);
		shiny_.shininess = 80.0f;

		// AlphaTest: pixels below alphaCutoff are left out; seen from both sides.
		cutOut_.shader = &lit_;
		cutOut_.diffuseMap = &holes_;
		cutOut_.blend = BlendMode::AlphaTest;
		cutOut_.alphaCutoff = 0.5f;
		cutOut_.doubleSided = true;

		// AlphaBlend: diffuse.a is the opacity.
		glass_.shader = &lit_;
		glass_.diffuse = Color(0.4f, 0.8f, 1.0f, 0.35f);
		glass_.blend = BlendMode::AlphaBlend;

		// Additive: adds its light to what is behind it.
		glow_.shader = &unlit_;
		glow_.diffuse = Color(0.2f, 0.9f, 0.3f, 0.6f);
		glow_.blend = BlendMode::Additive;

		if (!add(wall_, wallMaterial_, Vector3(0.0f, 0.0f, -2.0f), Quat::rotationX(degToRad(90.0f))) ||
			!add(sphere_, shiny_, Vector3(-3.0f, 0.0f, 0.0f)) || !(cutOutNode_ = add(cube_, cutOut_, Vector3(-1.0f, 0.0f, 0.0f))) ||
			!add(sphere_, glass_, Vector3(1.0f, 0.0f, 0.0f)) || !add(sphere_, glow_, Vector3(3.0f, 0.0f, 0.0f)))
			return Result::ErrOutOfMemory;

		scene_.lighting().directional.direction = Vector3(-0.3f, -0.6f, -1.0f);
		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 0.8f, 5.0f), Point3(0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		angle_ += dt * 0.6f;
		cutOutNode_->setRotation(Quat::rotationY(angle_) * Quat::rotationX(0.4f));
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
	}

	void onShutdown() override
	{
		scene_.release();
		checker_.release();
		holes_.release();
		wall_.release();
		cube_.release();
		sphere_.release();
		unlit_.release();
		lit_.release();
	}

private:
	SceneNode *add(const Mesh &mesh, const Material &material, const Vector3 &position, const Quat &rotation = Quat::identity())
	{
		SceneNode *n = scene_.createNode();
		if (n) {
			n->setPosition(position);
			n->setRotation(rotation);
			n->setRenderable(&mesh, &material);
		}
		return n;
	}

	ShaderProgram lit_, unlit_;
	Mesh sphere_, cube_, wall_;
	Texture holes_, checker_;
	Material wallMaterial_, shiny_, cutOut_, glass_, glow_;
	Scene scene_;
	SceneNode *cutOutNode_ = nullptr;
	Camera camera_;
	f32 angle_ = 0.0f;
};

int main(int, const char **)
{
	static Materials example;
	return example.run();
}
