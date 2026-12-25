# Writing a game {#guide_start}

Reference: [Application](@ref nucleus::Application), [AppConfig](@ref nucleus::AppConfig).

Derive from `nucleus::Application`, override the hooks you need and call `run()`. The hooks
reach the engine through `renderer()`, `input()` and `debugText()`.

```cpp
#include <sys/process.h>
#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class Game : public Application {
protected:
	Result onInit() override
	{
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litPoint_, BuiltinShaders::Id::LitPoint);
		if (ok(r)) r = Primitives::createCube(cube_, 1.0f);
		if (ok(r)) r = scene_.init(256, 256);
		if (!ok(r))
			return r;	// run() shuts down and returns 1

		material_.shader = &lit_;
		material_.lightShader = &litPoint_;	// receive point lights
		material_.diffuse = Color(0.8f, 0.3f, 0.2f);

		node_ = scene_.createNode();
		if (!node_)
			return Result::ErrOutOfMemory;
		node_->setRenderable(&cube_, &material_);

		PointLight &light = scene_.lighting().points[0];
		light.position = Point3(2.0f, 2.0f, 2.0f);
		light.range = 8.0f;
		light.enabled = true;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 2.0f, 5.0f), Point3(0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		angle_ += dt;
		node_->setRotation(Quat::rotationY(angle_));
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
		debugText().print(0, 2 * debugText().lineHeight(), "hello nucleus");
	}

	void onShutdown() override
	{
		scene_.release();
		cube_.release();
		litPoint_.release();
		lit_.release();
	}

private:
	ShaderProgram lit_, litPoint_;
	Mesh cube_;
	Material material_;
	Scene scene_;
	SceneNode *node_ = nullptr;
	Camera camera_;
	f32 angle_ = 0.0f;
};

int main(int, const char **)
{
	Game game;
	return game.run();
}
```

`samples/crate_game` is a whole game to read next: walking, physics, sounds, score and rounds in about
1400 lines, with its rules apart from picture and sound. `samples/lamplighter` is one in third person:
animated characters, a camera that follows, guards that find their way and chase, and many lamps. Its
rules, guards and an autopilot are tested on the PC, where they play whole games in a few seconds.

## The build

Copy `samples/camera_demo/Makefile` for the build. It finds the engine through `NUCLEUS` (by
default two directories up) and links `-lnucleus` with the libraries the engine needs:

```
-laudiomix -lspumarsjq -lspumars -laudio -lrsxcgc -lsimdmath -lrsx -lgcm_sys -lpngdec -ljpgdec -lsysmodule -lio -lsysutil -lrt -llv2 -lm
```

A game without audio may leave out `-laudiomix` and `-laudio`.

## The frame

Each frame, `run()`:
1. polls the pad and the system (XMB "Quit Game" ends the loop);
2. calls `onFixedUpdate(dt)` zero or more times (`AppConfig::fixedStep`, 1/60 s by default);
3. calls `onUpdate(dt)` once with the real frame time;
4. calls `onRender(alpha)` and flips; `alpha` is how far the frame lies between the last two
   fixed steps.

`quit()` leaves the loop after the frame; `onShutdown()` runs before the engine shuts down.

## Conventions

- Fallible calls return `Result`: test it with `ok(r)`, print it with `resultString(r)`.
- Objects are constructed, then `init()` / `create()`; `release()` or the destructor frees
  them. Engine objects are not copyable. Nothing is allocated per frame.
- Math is vectormath via `nucleus/math.hpp`: right-handed, column vectors (`P * V * M * v`); the
  camera looks down -Z. Colours are linear RGBA in [0, 1].
