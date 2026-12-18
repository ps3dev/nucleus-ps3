# nucleus-ps3

A small C++ 3D render engine library for the PlayStation 3, built on
[PSL1GHT](https://github.com/ps3dev/PSL1GHT). It gives a game a fixed-step game loop, gamepad
input, a scene graph with frustum culling and a sorted render queue, a quaternion camera, basic
shapes, Cg shaders (offline or compiled at run time) and per-pixel Blinn-Phong lighting with a
directional light and point lights.

It targets real hardware. The library is plain C++17 without exceptions or RTTI.

```
libnucleus.a            the engine (namespace nucleus)
include/nucleus/        public headers; nucleus.hpp includes them all
src/                    engine sources
shaders/                built-in Cg shaders, compiled offline and linked into the library
samples/camera_demo/    fly-camera demo: shapes, a parent/child orrery, 12 point lights
```

## Building

You need the [ps3toolchain](https://github.com/ps3dev/ps3toolchain) with PSL1GHT and its
`rsx-cgc` shader compiler, and the environment it sets up:

```sh
export PS3DEV=/path/to/ps3dev
export PSL1GHT=$PS3DEV
export PATH=$PATH:$PS3DEV/bin:$PS3DEV/ppu/bin
```

Then, from the repository root:

```sh
make            # lib/libnucleus.a and every sample
make lib        # the library only
make clean
```

Each sample builds a `.self`. To run it on a console with a loader:

```sh
cd samples/camera_demo
make run        # ps3load camera_demo.self
make pkg        # camera_demo.pkg, to install from the XMB
```

### camera_demo controls

| Input | Action |
|---|---|
| Left stick | move forward / back, strafe |
| Right stick | yaw / pitch |
| L1 / R1 | roll |
| L2 / R2 | move down / up |
| L3 (hold) | boost |
| R3 | reset the camera |
| D-pad left | invert Y |
| D-pad up / down | shininess |
| Circle | directional light on / off |
| Cross | point lights on / off |
| Triangle | cycle cull mode |
| Square | pause the animation |
| Select | stats overlay |
| Start | quit |

## Writing a game

Derive from `nucleus::Application`, override the hooks you need and call `run()`. The engine
owns the renderer, the input and the debug text; the hooks reach them through `renderer()`,
`input()` and `debugText()`.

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

Copy `samples/camera_demo/Makefile` for the build: it links `-lnucleus` and the PSL1GHT
libraries the engine needs (`-lrsxcgc -lsimdmath -lrsx -lgcm_sys -lio -lsysutil -lrt -llv2 -lm`)
and finds the engine through `NUCLEUS`, by default two directories up.

### The frame

`run()` initialises the engine, calls `onInit()`, then per frame:

1. polls the pad and the system (XMB "Quit Game" ends the loop);
2. calls `onFixedUpdate(dt)` zero or more times with a fixed `dt` (`AppConfig::fixedStep`,
   1/60 s by default, at most `maxStepsPerFrame` times);
3. calls `onUpdate(dt)` once with the real frame time;
4. starts the frame (clear), calls `onRender(alpha)`, draws the stats overlay and flips.
   `alpha` is how far the frame is between the last two fixed steps, for interpolation.

`quit()` leaves the loop after the current frame; `onShutdown()` runs before the engine shuts
down.

## Engine API

### Conventions

- **Errors:** fallible calls return `Result`; test with `ok(r)` and print with
  `resultString(r)`. Objects are constructed, then `init()` / `create()`; `release()` (or the
  destructor) frees them. Engine objects are not copyable.
- **Memory:** no allocation per frame. `Scene` has a fixed node pool and render queue, meshes
  live in RSX memory, and `Renderer::allocHostMemory()` gives RSX-visible main memory for data
  the PPU rewrites.
- **Math:** Sony's vectormath (`Matrix4`, `Vector3`, `Point3`, `Quat`, ...) via
  `nucleus/math.hpp`. Right-handed, column vectors, `P * V * M * v`; the camera looks down -Z.
  Colours (`Color`) are linear RGBA in [0, 1].

### Renderer and input

- `Renderer`: RSX context, tiled colour and depth buffers with Zcull, triple buffering with
  flips at vblank. The CPU builds up to `kFramesInFlight` (2) frames ahead of the GPU. It picks
  960x1080, 720p, 480 or 576 lines, whichever the display takes first. Set
  `setClearColor()` and `setCullMode()`; `lastFrameStats()` gives draws, vertex binds and
  triangles.
- `Input`: up to 7 pads. `held()`, `pressed()` and `released()` take a mask of `Btn*` values;
  `leftStick()` / `rightStick()` return [-1, 1] with a radial dead zone.
- `DebugText`: on-screen text inside the TV safe area, `print()` / `printf()` return the y of
  the next line. Lines 0 and 1 belong to the stats overlay (Select toggles it).
- `Clock`, `System`: frame timing on the PPU timebase and the XMB exit request; the
  application runs both for you.

### Meshes and shapes

`Mesh` is a static indexed triangle list in RSX memory, built from `Vertex` (position, normal,
uv, RGBA colour) and 16-bit indices. It keeps a bounding sphere for culling.
`Primitives::createCube`, `createPlane`, `createSphere`, `createCylinder`, `createCone` and
`createTorus` fill a mesh with a shape centred on the origin.

### Shaders

`ShaderProgram` is a Cg vertex + fragment program pair:

- `BuiltinShaders::load(program, id)` uses the shaders in `shaders/`, compiled offline:
  `Unlit` (vertex colour x diffuse), `Normals` (debug view), `Lit` and `LitPoint` (lighting,
  see below).
- `load(name, vpo, fpo)` uses your own programs compiled offline with `rsx-cgc -bin`.
- `compile()` / `compileFiles()` compile Cg source on the console, with `-D` defines.

The scene renderer fills these constants when a program declares them, matched by name (see
`ShaderProgram::StandardParams`):

| Constant | Program | Value |
|---|---|---|
| `modelViewProj`, `modelView`, `model`, `normalMatrix` | vertex | per object, `float4x4` |
| `materialDiffuse`, `materialSpecular` | vertex | per material; specular w = shininess |
| `lightPosition`, `lightColor` | vertex | per point light pass, view space; position w = 1 / range² |
| `ambientColor`, `dirLightDirection`, `dirLightColor` | fragment | per frame, view space |

Meshes bind `POSITION`, `NORMAL`, `COLOR0` and `TEXCOORD0`. Fragment program constants live
inside the fragment ucode on RSX and are patched once per frame; keep per-object and per-light
data in vertex constants.

### Scenes, materials and lights

- `Scene::init(maxNodes, maxDraws)` reserves everything up front. `createNode(parent)` returns
  a `SceneNode` (position, rotation, scale, children; `nullptr` when the pool is full),
  `destroyNode()` removes it and its children.
- `SceneNode::setRenderable(mesh, material)` makes it draw; `setVisible(false)` hides it and
  its children. Mesh and material are not owned.
- `Material`: `shader`, `lightShader`, `diffuse`, `specular`, `shininess`.
- `Scene::render(renderer, camera)` updates world matrices, frustum-culls bounding spheres,
  sorts by shader, material and depth, and draws. `stats()` reports what was culled and drawn.
- `Scene::lighting()`: `ambient`, one `directional` light, and up to `kMaxPointLights` (16)
  `points`. A point light has a world position, colour, intensity and range, and can follow a
  node (`PointLight::node`).

Lighting is multi-pass forward. The material's `shader` draws the base pass: ambient plus the
directional light (built-in `Lit`). Then every enabled point light that is in view draws the
objects inside its range once more with their `lightShader` (built-in `LitPoint`), blended
additively and limited to the light's screen rectangle. A light costs one pass over the
objects it reaches; a material without `lightShader` gets no point light. The falloff
`(1 - (d / range)²)²` reaches zero exactly at the range.

### Camera

`Camera` holds a position and a `Quat` orientation. `yaw()`, `pitch()` and `roll()` turn it
about its own axes, `moveLocal()` moves along them, `lookAt()` aims it.
`FlyCameraController::update(input, dt, camera)` flies it with the gamepad (mapping as in the
demo table above); its `Settings` set speeds, smoothing and invert Y.

## Notes

- The PS3 must run the program from start to exit: stop it with Start (or the XMB) before
  loading the next build.
- Older `rsx-cgc` builds compile `lit()` to the `LIT` instruction, which renders wrong on RSX.
  If lighting looks flat or too bright, check the compiled `.fp` listing for `LIT` and update
  the compiler.
- Not done yet: textures, model loading, shadows, audio, SPU jobs.
