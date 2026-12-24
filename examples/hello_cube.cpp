// hello_cube: the smallest scene, a lit cube that turns.
// Every nucleus program has this shape: a class derived from Application with a few hooks, and a
// main() that runs it. onInit() creates things, onUpdate() moves them, onRender() draws them and
// onShutdown() releases them.
//
// Start: quit

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class HelloCube : public Application {
protected:
	Result onInit() override
	{
		// Every call that can fail returns a Result; ok() tests it.
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = Primitives::createCube(cube_);
		if (ok(r)) r = scene_.init();
		if (!ok(r))
			return r;	// run() prints it, shuts down and returns 1

		// A material: a shader and what it makes the surface look like.
		material_.shader = &lit_;
		material_.diffuse = Color(0.9f, 0.4f, 0.2f);

		// A node: a place in the scene that draws a mesh with a material.
		node_ = scene_.createNode();
		if (!node_)
			return Result::ErrOutOfMemory;
		node_->setRenderable(&cube_, &material_);

		scene_.lighting().directional.direction = Vector3(-0.4f, -1.0f, -0.6f);

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 1.2f, 2.5f), Point3(0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		angle_ += dt;	// radians: one per second
		node_->setRotation(Quat::rotationY(angle_));
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
	}

	void onShutdown() override
	{
		// The GPU is idle here: what it read may go.
		scene_.release();
		cube_.release();
		lit_.release();
	}

private:
	ShaderProgram lit_;
	Mesh cube_;
	Material material_;
	Scene scene_;
	SceneNode *node_ = nullptr;
	Camera camera_;
	f32 angle_ = 0.0f;
};

int main(int, const char **)
{
	static HelloCube example;
	return example.run();
}
