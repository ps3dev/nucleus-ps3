// model_animation: a glTF model with its animations, and a skinned one.
// tools/nmdlconv.py turns a glTF 2.0 file into the engine's .nmdl format at build time (see the
// Makefile); here the models are linked into the program, Model::loadFile() reads one from a file.
// These are model_demo's.
//
// Cross: pause   Up / Down: speed   Start: quit

#include <stdio.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

#include "tentacle_nmdl.h"	// samples/model_demo/models, converted and linked in
#include "windmill_nmdl.h"

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class ModelAnimation : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.45f, 0.6f, 0.8f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litSkinned_, BuiltinShaders::Id::LitSkinned);
		if (ok(r)) r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r)) r = scene_.init(64, 64);

		// The shaders the models' materials get.
		ModelOptions options;
		options.shader = &lit_;
		options.skinnedShader = &litSkinned_;	// for meshes that follow joints
		options.unlitShader = &unlit_;			// for materials marked unlit
		if (ok(r)) r = windmill_.load(windmill_nmdl, windmill_nmdl_size, options);
		if (ok(r)) r = tentacle_.load(tentacle_nmdl, tentacle_nmdl_size, options);
		if (!ok(r))
			return r;
		if (windmill_.nodeCount() > kMaxNodes || tentacle_.nodeCount() > kMaxNodes)
			return Result::ErrInvalidData;

		// An instance: nodes for the model's nodes, below one that places it all. The arrays get
		// them, for the players and for the skinned mesh's joints; they must stay.
		SceneNode *windmill = windmill_.instantiate(scene_, nullptr, windmillNodes_);
		SceneNode *tentacle = tentacle_.instantiate(scene_, nullptr, tentacleNodes_);
		if (!windmill || !tentacle)
			return Result::ErrOutOfMemory;
		windmill->setPosition(Vector3(-2.0f, 0.0f, -3.0f));
		tentacle->setPosition(Vector3(2.0f, 0.0f, 0.0f));

		// A player for each animation that runs at the same time.
		play(spin_, windmill_, windmillNodes_, "Spin");
		play(lamp_, windmill_, windmillNodes_, "Lamp");
		play(sway_, tentacle_, tentacleNodes_, "Sway");

		scene_.lighting().ambient = Color(0.2f, 0.2f, 0.25f);
		scene_.lighting().directional.direction = Vector3(0.4f, -1.0f, -0.5f);
		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 3.0f, 8.0f), Point3(0.0f, 2.0f, 0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		AnimationPlayer *const players[] = { &spin_, &lamp_, &sway_ };
		for (AnimationPlayer *p : players) {
			if (input().pressed(BtnCross))
				p->setPaused(!p->paused());
			if (input().pressed(BtnUp))
				p->setSpeed(p->speed() * 2.0f);
			if (input().pressed(BtnDown))
				p->setSpeed(p->speed() * 0.5f);
			p->update(dt);	// moves the instance's nodes
		}
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
		debugText().printf(0, 2 * debugText().lineHeight(), "Spin %.2f s, speed %.2f%s", spin_.time(), spin_.speed(),
						   spin_.paused() ? ", paused" : "");
	}

	void onShutdown() override
	{
		scene_.release();	// the nodes that draw the models first
		tentacle_.release();
		windmill_.release();
		unlit_.release();
		litSkinned_.release();
		lit_.release();
	}

private:
	static constexpr u32 kMaxNodes = 16;

	static void play(AnimationPlayer &player, const Model &model, SceneNode *const *nodes, const char *name)
	{
		const s32 animation = model.findAnimation(name);
		player.bind(&model, nodes);
		if (animation >= 0)
			player.play(static_cast<u32>(animation));
		else
			printf("no animation %s\n", name);
	}

	ShaderProgram lit_, litSkinned_, unlit_;
	Model windmill_, tentacle_;
	SceneNode *windmillNodes_[kMaxNodes] = {};
	SceneNode *tentacleNodes_[kMaxNodes] = {};
	AnimationPlayer spin_, lamp_, sway_;
	Scene scene_;
	Camera camera_;
};

int main(int, const char **)
{
	static ModelAnimation example;
	return example.run();
}
