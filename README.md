# nucleus-ps3

A small C++ 3D render engine library for the PlayStation 3, built on
[PSL1GHT](https://github.com/ps3dev/PSL1GHT). It gives a game a fixed-step game loop, gamepad
input, a scene graph with frustum culling and a sorted render queue, a quaternion camera, basic
shapes, textures (procedural or loaded from PNG and JPEG), glTF 2.0 models with node animation
and skinning (converted offline), Cg shaders (offline or compiled at run time) and per-pixel Blinn-Phong lighting with a
directional light and point lights.

It targets real hardware. The library is plain C++17 without exceptions or RTTI.

```
libnucleus.a            the engine (namespace nucleus)
include/nucleus/        public headers; nucleus.hpp includes them all
src/                    engine sources
shaders/                built-in Cg shaders, compiled offline and linked into the library
spu/                    built-in SPU jobs (one MARS job per .c), built with spu-gcc and linked in
tools/nmdlconv.py       converts glTF 2.0 models into the engine's .nmdl format
samples/camera_demo/    fly-camera demo: textured shapes, a parent/child orrery, 12 point lights
                        (forward or deferred), a cut-out fence, glass panes and light halos
samples/texture_demo/   texture tests: layouts, mip levels, filtering, PNG and JPEG loading
samples/model_demo/     glTF models: a house, trees, a metallic knot, an animated windmill and
                        skinned tentacles
samples/spu_demo/       SPU jobs: transforms vectors on the PPU and the SPUs (console benchmark),
                        then a texture SPU jobs write each frame, synced with the GPU
```

## Building

You need the [ps3toolchain](https://github.com/ps3dev/ps3toolchain) with PSL1GHT and its
`rsx-cgc` shader compiler, and the environment it sets up:

```sh
export PS3DEV=/path/to/ps3dev
export PSL1GHT=$PS3DEV
export PATH=$PATH:$PS3DEV/bin:$PS3DEV/ppu/bin
```

`model_demo` also needs `python3` (standard library only) to convert its models.

Then, from the repository root:

```sh
make            # lib/libnucleus.a and every sample
make lib        # the library only
make DEBUG=1    # development build: timing, stats and diagnostics (see below)
make clean
```

`make DEBUG=1` defines `NUCLEUS_DEBUG` for the library, its SPU jobs and the samples. Only that
build measures and reports: GPU timestamps (`Renderer::gpuMark` / `gpuMs`), the frame's PPU
times and FPS, the stats overlay, `RenderStats` and `SceneStats` counters, the SPU light job's
timing and counters and its log line, `Scene::dumpLighting` and `Texture::readTexels`. Without
it the same API compiles and links, and the values stay at their defaults (counters 0, GPU times
-1); `dumpLighting` returns `ErrNotInBuild` (`include/nucleus/debug.hpp`). Run `make clean`
when switching, since nothing tracks the flag.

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
| D-pad left | forward / deferred lighting |
| D-pad right | textures on / off |
| D-pad up / down | shininess |
| Circle | directional light on / off |
| Cross | point lights on / off |
| Triangle | cycle cull mode |
| Square | pause the animation |
| Select | stats overlay (`make DEBUG=1`) |
| Start | quit |

### texture_demo

Two rows of panels and a tiled floor, drawn with `Unlit`. Lower row, left to right:

1. checker, swizzled, with mip levels
2. checker, linear, one level
3. checker, linear, with mip levels
4. mip level test 256x256, swizzled: one colour per level (red, orange, yellow, green, cyan,
   blue, purple, magenta, white); fly away and it steps through them
5. mip level test 200x120, linear (not a power of two)
6. grid 200x120, linear, tiled 2x2

Upper row, images from `data/` linked in with `bin2o`:

7. `emblem.png`, RGBA, as stored: the transparent area shows its stored colour (magenta)
8. `emblem.png` blended over a checker by its alpha on the CPU
9. `badge.png`, palette with a transparent entry, blended over a checker
10. `tiles.jpg`, read from `data/` next to the program (the embedded copy when that fails)

The fly camera works as in camera_demo. Cross switches the floor to the mip level test,
Circle cycles the filter (nearest, bilinear, trilinear), Square cycles anisotropy (1, 4, 16),
D-pad up switches the present mode (fifo / latest, see below), Start quits.

### model_demo

The models in `samples/model_demo/models/` are converted at build time and linked in. Each one
stores its glTF data in a different way:

| Model | File | Shows |
|---|---|---|
| house | `house.gltf` with `house.bin` and `tiles.jpg` | textured walls, a flat-shaded roof (no normals in the file), a door placed by a node matrix, alpha-blended windows |
| tree | `tree.glb`, PNG inside | alpha-tested, double-sided leaves with a clamping sampler; seven instances of one model |
| knot | `knot.gltf`, buffer as a data URI | a metallic material; split into 3 meshes by `--max-vertices 1500` |
| windmill | `windmill.glb` | a node hierarchy with two animations: `Spin` turns the `Rotor` node (rotation keys), whose four blades share one mesh; `Lamp` bobs the unlit lamp along a cubic spline and blinks it (step keys) |
| tentacle | `tentacle.glb` | a skinned mesh: a tapering tube on a chain of 6 joints, bent by the `Sway` animation; two instances at different sizes and speeds |

The fly camera works as in camera_demo. Cross switches the point lights, Triangle cycles the
sail speed (0.5x, 1x, 2x), Square pauses (the tentacles too), Start quits.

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
libraries the engine needs (`-lspumarsjq -lspumars -lrsxcgc -lsimdmath -lrsx -lgcm_sys -lpngdec
-ljpgdec -lsysmodule -lio -lsysutil -lrt -llv2 -lm`) and finds the engine through `NUCLEUS`, by default two
directories up. `samples/texture_demo/Makefile` also links in files from `data/` with `bin2o`;
`samples/model_demo/Makefile` converts the glTF models in `models/` and links them in.

### The frame

`run()` initialises the engine, calls `onInit()`, then per frame:

1. polls the pad and the system (XMB "Quit Game" ends the loop);
2. calls `onFixedUpdate(dt)` zero or more times with a fixed `dt` (`AppConfig::fixedStep`,
   1/60 s by default, at most `maxStepsPerFrame` times);
3. calls `onUpdate(dt)` once with the real frame time;
4. starts the frame (clear), calls `onRender(alpha)`, draws the stats overlay and flips.
   `alpha` is how far the frame is between the last two fixed steps, for interpolation.

`quit()` leaves the loop after the current frame; `onShutdown()` runs before the engine shuts
down. At shutdown the screen goes black. The console log shows `nucleus: application started`
and, at the end, `nucleus: application ended (quit) after N frames, T s` (`exit from the XMB`
when the system ended it).

## Engine API

### Conventions

- **Errors:** fallible calls return `Result`; test with `ok(r)` and print with
  `resultString(r)`. Objects are constructed, then `init()` / `create()`; `release()` (or the
  destructor) frees them. Engine objects are not copyable.
- **Memory:** no allocation per frame. `Scene` has a fixed node pool and render queue, meshes
  live in RSX memory, and `Renderer::allocHostMemory()` gives RSX-visible main memory for data
  the PPU rewrites.
- **Math:** vectormath (`Matrix4`, `Vector3`, `Point3`, `Quat`, ...) via
  `nucleus/math.hpp`. Right-handed, column vectors, `P * V * M * v`; the camera looks down -Z.
  Colours (`Color`) are linear RGBA in [0, 1].

### Renderer and input

- `Renderer`: RSX context, tiled colour and depth buffers with Zcull, triple buffering with
  flips at vblank. The CPU builds up to `kFramesInFlight` (2) frames ahead of the GPU. It picks
  960x1080, 720p, 480 or 576 lines, whichever the display takes first. Set
  `setClearColor()` and `setCullMode()`; `lastFrameStats()` gives draws, vertex binds, texture
  binds and triangles (`make DEBUG=1`). `finish()` waits until the GPU is idle.
- GPU timing: `gpuMark(m)` has the GPU timestamp that point of the frame, and `gpuMs(from, to)`
  gives the time between two marks in the newest frame the GPU has finished (two frames old).
  Marks 0 and 7 bracket the whole frame (`gpuFrameMs()`, shown in the stats overlay as `gpu`);
  `Scene::render()` uses 1 to 5 for its passes (`SceneStats::gpu*Ms`). `make DEBUG=1` only.
- Render targets: `Texture::createRenderTarget(width, height, renderer.surfacePitch(), tiled,
  bank)` makes a texture to draw into with `setRenderTarget()`, `setBackBufferTarget()`
  returns to the frame; call `invalidateTextureCache()` before sampling it. Give it a tile
  region (`tiled = true`): the RSX draws into and reads linear memory several times slower.
  `bindDepthTexture(unit)` binds the depth buffer for reading as a texture.
  `setRenderTargets(targets, count)` draws into up to 4 at once, fragment output `COLORi` into
  `targets[i]`; see the notes for the two rules that keep the RSX from faulting.
- GPU faults: on a graphics exception, or when a wait for the GPU runs past 3 seconds, the
  renderer logs `nucleus: GPU stalled ...` and the application quits (`Renderer::stalled()`)
  instead of hanging. Build with `make DEBUG_RSX=1` (after `make clean`) and the GPU also writes
  a label after every draw: the log then names the last draw it finished, and dumps the
  command words where it stopped. Graphics exception `0x105` is the RSX refusing a state it does
  not support. Start ps3run as `stdbuf -oL ps3run ...` when its output goes to a file, or it
  stays buffered.
- Present mode (`RendererConfig::presentMode`, or `setPresentMode()` at run time):
  `PresentMode::Fifo`, the default, shows every frame in order, one per vblank at most, so the
  game runs at the display rate (60 fps at 60 Hz). `PresentMode::Latest` shows the newest
  finished frame at each vblank and drops the others: the CPU and GPU run uncapped, which is
  for measuring how long a frame takes, not for play.
- `Input`: up to 7 pads. `held()`, `pressed()` and `released()` take a mask of `Btn*` values;
  `leftStick()` / `rightStick()` return [-1, 1] with a radial dead zone.
- `DebugText`: on-screen text inside the TV safe area, `print()` / `printf()` return the y of
  the next line. Lines 0 and 1 belong to the stats overlay (`make DEBUG=1`; Select toggles it): FPS, frame
  time, `cpu` (update and command building), `wait` (`beginFrame()` waiting for the GPU, which
  in Fifo mode means for the display), fixed steps, draws, binds, triangles and the present
  mode.
- `Clock`, `System`: frame timing on the PPU timebase and the XMB exit request; the
  application runs both for you.

### Meshes and shapes

`Mesh` is a static indexed triangle list in RSX memory, built from `Vertex` (position, normal,
uv, RGBA colour) and 16-bit indices. It keeps a bounding sphere for culling. A skinned mesh
(`create()` with a `SkinVertex` stream and `MeshJoint`s) also stores per vertex up to 4 joints
with byte weights, and per joint its inverse bind matrix; it can have up to 128 joints.
`Primitives::createCube`, `createPlane`, `createSphere`, `createCylinder`, `createCone` and
`createTorus` fill a mesh with a shape centred on the origin.

### Shaders

`ShaderProgram` is a Cg vertex + fragment program pair:

- `BuiltinShaders::load(program, id)` uses the shaders in `shaders/`, compiled offline:
  `Unlit` (vertex colour x diffuse x diffuse map), `Normals` (debug view), `Lit` and
  `LitPoint` (lighting, see below; both textured with the diffuse map), and `LitSkinned`,
  `LitPointSkinned` and `UnlitSkinned`, the same with skinning. `GBuffer*` and
  `DeferredLight` are the deferred lighting passes the scene uses.
- `load(name, vpo, fpo)` uses your own programs compiled offline with `rsx-cgc -bin`.
- `compile()` / `compileFiles()` compile Cg source on the console, with `-D` defines.

The scene renderer fills these constants when a program declares them, matched by name (see
`ShaderProgram::StandardParams`):

| Constant | Program | Value |
|---|---|---|
| `modelViewProj`, `modelView`, `model`, `normalMatrix` | vertex | per object, `float4x4` |
| `materialDiffuse`, `materialSpecular` | vertex | per material; specular w = shininess |
| `uvTransform` | vertex | per material: uv * xy + zw |
| `diffuseMap` (`sampler2D`) | fragment | per material: `Material::diffuseMap`, else a white texture |
| `lightPosition`, `lightColor` | vertex | per point light pass, view space; position w = 1 / range² |
| `ambientColor`, `dirLightDirection`, `dirLightColor` | fragment | per frame, view space |
| `lightBuffer` (`sampler2D`), `deferredParams` | fragment | deferred lighting: the point light sum, and the projection terms to find it at the pixel (see below) |
| `joints[384]` (`float4`) | vertex | per skinned draw: 3 rows (a 3x4 matrix) per joint, up to 128 joints |

Meshes bind `POSITION`, `NORMAL`, `COLOR0` and `TEXCOORD0`; skinned meshes also `BLENDWEIGHT`
and `BLENDINDICES` (unsigned normalized bytes, weights summing to 1). Fragment program constants live
inside the fragment ucode on RSX and are patched once per frame; keep per-object and per-light
data in vertex constants.

### Scenes, materials and lights

- `Scene::init(maxNodes, maxDraws, maxSkinJoints)` reserves everything up front, including
  the joint matrices of all skinned draws of a frame (default 2048, 48 bytes each). `createNode(parent)` returns
  a `SceneNode` (position, rotation, scale, children; `nullptr` when the pool is full),
  `destroyNode()` removes it and its children.
- `SceneNode::setRenderable(mesh, material)` makes it draw; `setVisible(false)` hides it and
  its children. Mesh and material are not owned.
- `Material`: `shader`, `lightShader`, `diffuse`, `specular`, `shininess`, `diffuseMap`
  (texture, not owned), `uvTransform` (e.g. `(8, 8, 0, 0)` repeats the texture 8 times),
  `blend`, `alphaCutoff` and `doubleSided` (see Transparency below).
- `Scene::render(renderer, camera)` updates world matrices, frustum-culls bounding spheres,
  sorts by shader, material and depth, and draws. `stats()` reports what was culled and drawn
  (`make DEBUG=1`; only `nodes` is kept up otherwise).
- `Scene::lighting()`: `ambient`, one `directional` light, and up to `kMaxPointLights` (256)
  `points`. A point light has a world position, colour, intensity and range, and can follow a
  node (`PointLight::node`). In Forward mode each light reaching the view costs a pass over the
  objects in its range, so many lights suit the deferred modes.
- `SceneNode::setSkin(nodes)` gives a node with a skinned mesh the nodes its joints refer to
  (kept by pointer). Each frame the scene computes the joint matrices of every visible skinned
  draw and bounds it by its joints' current positions; drawn with a skinning shader, the mesh
  follows the joints' pose. Without `setSkin` it stays in its bind pose.

Lighting is multi-pass forward by default. The material's `shader` draws the base pass: ambient plus the
directional light (built-in `Lit`). Then every enabled point light that is in view draws the
objects inside its range once more with their `lightShader` (built-in `LitPoint`), blended
additively and limited to the light's screen rectangle. A light costs one pass over the
objects it reaches; a material without `lightShader` gets no point light. The falloff
`(1 - (d / range)²)²` reaches zero exactly at the range.

Deferred lighting (`Scene::initDeferred(renderer)` once, then
`setLightingMode(LightingMode::Deferred)`) is a light pre-pass:

1. The opaque and alpha-tested objects whose material shader reads `lightBuffer` (the built-in
   `Lit` and `LitSkinned` do) draw their normal and shininess into a G-buffer target, and their
   depth into the depth buffer.
2. Each point light in view draws a quad over its screen rectangle into a light buffer, reading
   normal and depth. The depth bounds test skips pixels outside the light sphere's depth range.
3. The base pass draws as usual, and `Lit` adds the light buffer at its pixel.

The other objects, blended ones included, keep their forward light passes. A light then costs
the pixels it covers, not a pass over the objects it reaches. The fixed cost is the G-buffer
pass and two full-screen targets. In camera_demo at 960x1080 with 7 lights in view:

| | Forward | Deferred |
|---|---|---|
| point lights off | 1.3 ms | 2.2 ms |
| 7 point lights | 6.0 ms | 5.5 ms (G-buffer 0.7, lights 3.5, base 1.3) |

Deferred lighting adds a light's specular in its mean colour, so coloured highlights come out
whiter than forward.

Transparency goes by `Material::blend`. Alpha is the shader's output alpha; for the built-in
shaders that is vertex colour alpha x `diffuse.a` x diffuse map alpha.

| `blend` | Result | Depth writes | Point lights |
|---|---|---|---|
| `Opaque` (default) | replaces | yes | yes |
| `AlphaTest` | opaque, pixels with alpha below `alphaCutoff` (0.5) dropped: foliage, fences | yes | yes |
| `AlphaBlend` | `src * alpha + dst * (1 - alpha)`: glass, fades | no | no |
| `Additive` | `dst + src * alpha`: glow, fire | no | no |

The scene draws opaque objects first, then alpha-tested ones, then the blended ones back to
front by the centre of their bounding sphere, so a blended object shows what lies behind it.
Objects that overlap or intersect each other can still sort wrong. `doubleSided` turns face
culling off for the material, e.g. for a fence or a glass pane seen from both sides. The alpha
test is the RSX fixed-function test, so any shader works with it.

### Textures and images

`Texture` is a 2D A8R8G8B8 texture in RSX memory, up to 4096x4096.

- `create(pixels, width, height, options)` takes 0xAARRGGBB pixels, rows top to bottom.
  `TextureLayout::Auto` (the default) stores power-of-two sizes swizzled and other sizes
  linear. Both get a full mip chain, box filtered on the CPU, unless `mipmaps` is false.
  `createWithLevels()` takes every level ready-made.
- `sampler()`: `filter` (`Nearest`, `Bilinear`, `Trilinear`), `wrapU` / `wrapV` (`Repeat`,
  `Mirror`, `Clamp`) and `maxAnisotropy` (1 to 16). It can change at any time and applies at
  the next bind.
- Release a texture only when the GPU no longer reads it: in `onShutdown()`, or after
  `Renderer::finish()`.
- `Textures::createChecker`, `createGrid` and `createMipLevelTest` make test textures.

`Image` decodes PNG and JPEG with the system decoders into the same 0xAARRGGBB layout. Every
PNG colour type works, including palettes and tRNS; `hasAlpha()` tells whether it has
transparency, JPEGs are opaque. `load(data, size)` takes the file in memory, `loadFile(path)`
reads it first. `Textures::load()` and `Textures::loadFile()` decode straight into a texture:

```cpp
#include "stone_jpg.h"	// data/stone.jpg linked in with bin2o

Texture stone;
Result r = Textures::load(stone, stone_jpg, stone_jpg_size);
if (ok(r)) {
	material.diffuseMap = &stone;
	material.uvTransform = Vector4(4.0f, 4.0f, 0.0f, 0.0f);
}
```

### Models

`tools/nmdlconv.py` converts a glTF 2.0 model, `.gltf` (buffers and images next to it or as
data URIs) or `.glb`, into a `.nmdl` file that the console loads without parsing: big-endian,
vertices in the engine's layout, 16-bit indices.

```sh
python3 tools/nmdlconv.py model.glb model.nmdl [--scale S] [--max-vertices N]
```

- The scene's nodes keep their hierarchy, names and translation / rotation / scale; a node
  matrix is split into these.
- Every triangle primitive (strips and fans too) becomes a mesh. One with more than 65536
  vertices is split into several, so big models fit 16-bit indices. A primitive without
  normals gets flat normals.
- Materials take the base colour and its texture with the glTF sampler, texture transform
  offset and scale, alpha mode (`OPAQUE`, `MASK`, `BLEND`) and cutoff, double-sided and
  `KHR_materials_unlit`. Metallic and roughness are approximated with Blinn-Phong, so shiny
  metal looks darker than in a PBR viewer.
- PNG and JPEG images are embedded and decoded on the console, up to 4096x4096.
- Animations that move nodes (translation, rotation, scale) are kept. Linear and step keys stay
  as they are; cubic-spline curves are sampled into linear keys at 30 per second.
- Skins (`JOINTS_0` / `WEIGHTS_0`, up to 4 joints per vertex) are kept. Each skinned mesh gets
  its own list of the joints it uses and is split if it would need more than 128; materials
  used by skinned meshes are duplicated and marked skinned.
- Morph targets, cameras, lights and the normal, occlusion, emissive and
  metallic-roughness textures are ignored with a warning.

glTF and the engine share their conventions (+Y up, counter-clockwise front faces, uv (0, 0) at
the top left), so nothing is flipped.

`Model` loads the file and owns its meshes, materials and textures. `load(data, size,
options)` takes it in memory (e.g. linked in with `bin2o`), `loadFile(path, options)` reads it
first; both check every size and offset and return `ErrInvalidData` for a broken file.
`ModelOptions` gives the shaders for every material (`shader`, `lightShader`, and
`unlitShader` for unlit ones; `skinnedShader`, `skinnedLightShader` and `skinnedUnlitShader`
for the materials of skinned meshes, without which those stay in their bind pose) and the
texture options; filter and wrap modes come from the
file. `instantiate(scene)` adds the model's node tree to a scene and returns its root node, as
often as needed: the instances share the model's data.

```cpp
#include "windmill_nmdl.h"	// windmill.nmdl linked in with bin2o

ModelOptions options;
options.shader = &lit;
options.lightShader = &litPoint;
options.unlitShader = &unlit;
Result r = windmill.load(windmill_nmdl, windmill_nmdl_size, options);

SceneNode *nodes[16];	// at least windmill.nodeCount()
SceneNode *root = windmill.instantiate(scene, nullptr, nodes);
root->setPosition(Vector3(2.5f, 0.0f, -9.0f));
SceneNode *rotor = nodes[windmill.findNode("Rotor")];	// turn it in onUpdate
```

`material(i)` can be changed after loading, and every instance uses the change. Release the
model only after its nodes are gone and the GPU is done with it, as for textures. A `.nmdl`
file from an older converter is refused with `ErrInvalidData`: convert the model again
(sample Makefiles do that when the converter changes).

`animationCount()`, `animationName()`, `animationDuration()` and `findAnimation(name)` list a
model's animations. An `AnimationPlayer` plays one of them on one instance; it needs the
`nodes` array `instantiate()` filled, and keeps a pointer to it:

```cpp
AnimationPlayer spin;
spin.bind(&windmill, nodes);	// nodes must stay valid while spin is used
spin.play(windmill.findAnimation("Spin"));	// loops; play(i, false) stops on the last pose
...
spin.update(dt);	// in onUpdate: advances and poses the nodes
```

`setSpeed()`, `setPaused()`, `setTime()` and `stop()` control it. Rotations are interpolated
along the shortest path; nodes the animation doesn't move keep their transforms. Several players
can run on one instance when their animations move different nodes.
`Model::applyAnimation(i, time, nodes)` poses an instance directly, without a player.

A skinned mesh follows its joints, which are nodes of the model: animating them bends the mesh.
`instantiate()` connects them (`SceneNode::setSkin`) only when it is given the `nodes` array,
which must then stay valid while the instance is drawn:

```cpp
options.skinnedShader = &litSkinned;
options.skinnedLightShader = &litPointSkinned;
options.skinnedUnlitShader = &unlitSkinned;
Result r = tentacle.load(tentacle_nmdl, tentacle_nmdl_size, options);

SceneNode *nodes[16];	// at least tentacle.nodeCount()
tentacle.instantiate(scene, nullptr, nodes);
sway.bind(&tentacle, nodes);
sway.play(tentacle.findAnimation("Sway"));
```

Each point light pass draws a skinned mesh again, so its skinning runs once per pass.

### SPU jobs

`SpuJobs` (`spu_jobs.hpp`) runs short SPU programs on a libspumars job queue: `init()` makes a
MARS context and one queue on `SpuJobsConfig::spuCount` SPUs (5 by default). A job's module DMAs
the job's inputs into local storage, runs it, and the job DMAs its output back; while it runs,
the module loads the next job. Link `-lspumarsjq -lspumars` (see `samples/spu_demo/Makefile`).

```cpp
SpuJobs jobs;       jobs.init();
SpuProgram program; BuiltinJobs::load(program, BuiltinJobs::Id::Transform);
SpuFence fence;     fence.init();

SpuJob job;                                    // stays unchanged until its job finished
job.reset(program);
job.addInput(in, bytes);                       // 16-byte aligned, up to 16 KB each
job.setOutputSize(bytes);
auto *p = job.params<NucleusTransformParams>();  // the job's own data, last
p->out_ea = reinterpret_cast<uintptr_t>(out);
...
jobs.submit(job, fence);                       // or submitList() for many at once
fence.wait();                                  // every job of the fence finished
```

- `addReadOnly()` adds data the modules cache by address for later jobs, for data that does not
  change while jobs use it. `barrier(groupMask)` orders the jobs of groups (0-15).
- A job that calls `marsJobFail()` makes `fence.wait()` return `Result::ErrSpu`.
- Descriptors (`SpuJob`) and the data jobs read or write must not lie on a PPU thread's stack
  (locals, or members of an object created in `main()`): SPU DMA does not reach PPU stacks
  (0xD0000000 and up), and the job's module hangs without an error. `submit()` and `addInput()`
  refuse such addresses. Keep them static or on the heap.
- Built-in jobs: `spu/<name>.c` with `marsJobMain` as entry, its parameters in
  `include/nucleus/spu/<name>_job.h` (C, shared with the PPU). The library Makefile builds them
  with `spu_rules`' job flags and links them in as `<name>_job`. `Transform`: `out[i] = matrix *
  in[i]` over float4 vectors.
- On hardware (`spu_demo`), 65536 vectors in 64 jobs of 16 KB: PPU 4.7 ms, 1 SPU 1.66 ms, 5 SPUs
  0.43 ms.
- A game's own jobs: `spu/Makefile` builds them too, `$(MAKE) -C $(NUCLEUS)/spu
  SRCDIR=$(CURDIR)/spu OUTDIR=$(CURDIR)/build/spu`, then `bin2o` links each `<name>.job` in
  (see `samples/spu_demo/Makefile` and its `spu/stripes.c`).

#### Synchronizing with the GPU

- GPU labels: `Renderer::labelAddress(index)`; indices from `Renderer::kUserLabelFirst` (32 of
  them) are free. Inside a frame, `gpuWriteLabel(index, value)` has the GPU write a label once
  everything before it is rendered, and `gpuWaitLabel(index, value)` makes the GPU wait until a
  label holds exactly value. `gpuWriteHostWord(word, value)` has the GPU write a word in host
  memory when its command processor gets there (not after the drawing before it). SPUs read and
  write labels and host memory by DMA.
- `Texture::createInHostMemory(renderer, width, height)` makes a linear A8R8G8B8 texture in
  RSX-visible main memory that the PPU or SPUs write through `data()`; call
  `invalidateTextureCache()` before the GPU samples it again.
- `spu/nucleus_sync.h` (SPU side; `spu/Makefile` puts `spu/` on the include path):
  `nucleus_wait_label()`, `nucleus_write_label()`,
  `nucleus_atomic_add()` and `nucleus_put_wait()`. The built-in `Label` job waits for a word or
  writes one, for ordering with job queue barriers.
- The pattern in `spu_demo`, without barriers: each frame the PPU submits jobs that write a
  texture; each puts its output with `nucleus_put_wait()`, then adds 1 to the frame's counter, and
  the job that completes the count writes a label the GPU waits for (`gpuWaitLabel`) before it
  draws. Two textures, counters, descriptor sets and labels, used in turn: the renderer has
  waited for frame N - 2 on the GPU before frame N starts, so the set is free again. One label per
  set matters: the PPU runs ahead, the next frame's jobs may finish before the GPU waits for
  this frame's, and the GPU waits for an exact value.

### Camera

`Camera` holds a position and a `Quat` orientation. `yaw()`, `pitch()` and `roll()` turn it
about its own axes, `moveLocal()` moves along them, `lookAt()` aims it.
`FlyCameraController::update(input, dt, camera)` flies it with the gamepad (mapping as in the
demo table above); its `Settings` set speeds, smoothing and invert Y.

## Notes

- The PS3 must run the program from start to exit: stop it with Start (or the XMB) before
  loading the next build.
- Under ps3run, `/app_home` is not the program's directory. `argv[0]` is
  `/app_home/<host path of the .self>`: build paths to files next to the program from its
  directory, as `texture_demo` does for `data/tiles.jpg`.
- Older `rsx-cgc` builds compile `lit()` to the `LIT` instruction, which renders wrong on RSX.
  If lighting looks flat or too bright, check the compiled `.fp` listing for `LIT` and update
  the compiler.
- Alpha-tested textures get mip levels with averaged alpha, so fine cut-out detail can thin
  out in the distance.
- Drawing into several render targets at once (MRT) has two RSX rules; breaking either faults
  the GPU (graphics exception `0x105`) on the first draw:
  - The fragment program must declare a register for every target: the RSX writes target 0
    from R0 and targets 1-3 from R2-R4, so 2 targets need at least 3 registers, 4 need 5. A
    program that writes `COLOR1`-`COLOR3` gets them from the compiler; for one that writes
    fewer, compile it with `rsx-cgc -regcount n` (n = targets + 1).
  - No alpha test: alpha-tested surfaces drop their pixels with `discard` instead.

  Deferred lighting needs only one target (normal and shininess) and reads depth from the
  depth buffer.
- Not done yet: compressed (DXT) textures, normal maps, morph targets, shadows, audio, SPU
  lighting.
