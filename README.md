# nucleus-ps3

A small C++ 3D engine library for the PlayStation 3, built on
[PSL1GHT](https://github.com/ps3dev/PSL1GHT) for real hardware. It gives a game:

- a fixed-step game loop, gamepad input and on-screen debug text;
- a scene graph with frustum culling and a sorted render queue, and a quaternion camera;
- basic shapes, textures (procedural, PNG, JPEG), normal maps and render targets;
- glTF 2.0 models with node animation and skinning, converted offline;
- Cg shaders, compiled offline or at run time;
- Blinn-Phong lighting with a directional light and up to 256 point lights: forward, deferred
  on the GPU, or deferred on the SPUs;
- SPU jobs on a libspumars job queue, synchronized with the GPU.

The library is plain C++17 without exceptions or RTTI.

```
include/nucleus/        public headers; nucleus.hpp includes them all
src/                    engine sources
shaders/                built-in Cg shaders, compiled offline and linked in
spu/                    built-in SPU jobs (one MARS job per .c), built with spu-gcc and linked in
tools/nmdlconv.py       converts glTF 2.0 models into the engine's .nmdl format
samples/camera_demo/    fly camera, shapes, an orrery, a fence, glass, 12 point lights plus a
                        swarm of 100; shadows, every lighting mode, and a benchmark (--bench)
samples/texture_demo/   texture layouts, mip levels, filtering, PNG and JPEG loading
samples/model_demo/     glTF models: textures, a normal map, alpha, an animated windmill,
                        skinned tentacles
samples/spu_demo/       SPU jobs: a PPU/SPU benchmark, then a texture SPUs write each frame
```

## Building

You need the [ps3toolchain](https://github.com/ps3dev/ps3toolchain) with PSL1GHT and its
`rsx-cgc` shader compiler:

```sh
export PS3DEV=/path/to/ps3dev
export PSL1GHT=$PS3DEV
export PATH=$PATH:$PS3DEV/bin:$PS3DEV/ppu/bin
```

`model_demo` also needs `python3` (standard library only). From the repository root:

```sh
make             # lib/libnucleus.a and every sample
make lib         # the library only
make DEBUG=1     # development build (see below)
make install     # into $(PSL1GHT): INSTALL_DIR=<dir> installs elsewhere
make clean
```

`make install` copies `libnucleus.a` to `ppu/lib`, the headers to `ppu/include/nucleus`, and
the SPU headers (`nucleus/spu/*_job.h`, `nucleus_sync.h`) to `spu/include`.

`make DEBUG=1` defines `NUCLEUS_DEBUG` (`include/nucleus/debug.hpp`) for the library, its SPU
jobs and the samples. Only that build measures. It gives:
- GPU timestamps;
- PPU frame times and the stats overlay;
- the `RenderStats` and `SceneStats` counters;
- the SPU light job's counters;
- `Scene::dumpLighting` and `Texture::readTexels`.

Without it the API stays the same: counters read 0, GPU times -1, and `dumpLighting` returns
`ErrNotInBuild`. Run `make clean` when switching. `make DEBUG_RSX=1` also has the GPU label every
draw, for finding the draw that faults.

Each sample builds a `.self`: `make run` loads it with `ps3load`, `make pkg` builds a package
for the XMB. Under ps3run, `/app_home` is not the program's directory: build paths from
`argv[0]`, as `texture_demo` does.

### camera_demo

| Input | Action |
|---|---|
| Left stick / right stick | move and strafe / yaw and pitch |
| L1 / R1, L2 / R2 | roll, down / up |
| L3 | boost (hold); screenshot and shadow map to files (click, `make DEBUG=1`) |
| Select + L3 | dump the light buffers to files (`make DEBUG=1`) |
| R3 | reset the camera |
| D-pad left | lighting: forward, deferred, deferred-spu lit by the GPU, deferred-spu |
| D-pad right, up / down | textures: with normal maps, without, off; shininess |
| Circle, Cross | directional light: with shadows, without, off; point lights: 12, 112, off |
| Triangle, Square | cull mode, pause |
| Select, Start | stats overlay (`make DEBUG=1`), quit |

`camera_demo.self --bench` (with `make DEBUG=1`) flies to a fixed view with the swarm on and
the animation frozen. It prints the GPU and SPU times of each lighting mode, dumps the SPU light
buffer and quits.

texture_demo shows swizzled and linear textures with mip levels, a non-power-of-two mip test,
and decoded PNG and JPEG images. Cross switches the floor to the mip test, Circle cycles the
filter, Square cycles anisotropy and D-pad up switches the present mode. model_demo shows one
model per way of storing glTF data, from a `.gltf` with separate files to a `.glb`. Cross
switches the point lights, Circle the house's normal map, Triangle cycles the windmill's speed
and Square pauses.

## Writing a game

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

Copy `samples/camera_demo/Makefile` for the build. It links `-lnucleus` and the libraries the
engine needs:

```
-lspumarsjq -lspumars -lrsxcgc -lsimdmath -lrsx -lgcm_sys -lpngdec -ljpgdec -lsysmodule -lio -lsysutil -lrt -llv2 -lm
```

It finds the engine through `NUCLEUS`, by default two directories up.

Each frame, `run()`:
1. polls the pad and the system (XMB "Quit Game" ends the loop);
2. calls `onFixedUpdate(dt)` zero or more times (`AppConfig::fixedStep`, 1/60 s by default);
3. calls `onUpdate(dt)` once with the real frame time;
4. calls `onRender(alpha)` and flips.

`alpha` is how far the frame lies between the last two fixed steps. `quit()` leaves the loop
after the frame, and `onShutdown()` runs before the engine shuts down.

## Engine API

**Conventions.**
- Fallible calls return `Result`: test it with `ok(r)`, print it with `resultString(r)`.
- Objects are constructed, then `init()` / `create()`; `release()` or the destructor frees
  them. Engine objects are not copyable.
- Nothing is allocated per frame.
- Math is vectormath via `nucleus/math.hpp`: right-handed, column vectors (`P * V * M * v`); the
  camera looks down -Z. Colours are linear RGBA in [0, 1].

### Renderer and input

- `Renderer` owns the RSX context:
  - tiled colour and depth buffers with Zcull, and triple buffering with flips at vblank;
  - the display mode, the first of 960x1080, 720p, 480 or 576 lines that the display takes.

  The CPU builds up to `kFramesInFlight` (2) frames ahead of the GPU; per-frame data indexed
  `frameIndex() % 2` is free again when a frame begins. `finish()` waits until the GPU is idle.
- `PresentMode::Fifo` (the default) shows every frame at the display rate. `PresentMode::Latest`
  shows the newest finished frame at each vblank and drops the rest. Use it to measure frame
  times, not for play.
- **Host memory.** `RendererConfig::hostBufferSize` sets the RSX-visible main memory: command
  buffer, then a heap (`allocHostMemory()`) for data the PPU or SPUs write.
- **Render targets.**
  - `Texture::createRenderTarget()` makes a target, tiled for speed. Draw into it with
    `setRenderTarget()`, or with `setRenderTargets()` for up to 4 at once (MRT); return with
    `setBackBufferTarget()`.
  - Call `invalidateTextureCache()` before sampling a target.
  - `bindDepthTexture(unit)` reads the depth buffer.
  - `setDepthTarget(texture)` draws depth only into a `TextureFormat::Depth24` target of any
    size (a shadow map), `clearDepth()` clears it. Sampled with `tex2Dproj`, a Depth24 texture
    compares in hardware: 1 where the reference depth is at most the stored one, 0 behind it;
    with a bilinear filter the 4 nearest results are blended.
  - `setViewport(x, y, w, h)` draws only into a rectangle of the current target (one tile of a
    shadow atlas) until the next target change.
- **Debug readback** (`make DEBUG=1`): `readFrame(rgb)` copies the last frame shown.
- **Split frames.** `splitFrame()` lets the GPU overlap work it would otherwise wait for (see
  DeferredSpu):
  - The commands recorded so far run at once.
  - The rest of the frame goes into a side command buffer that runs after the next frame's
    first part.
- **GPU timing.** `gpuMark(m)` / `gpuMs(from, to)` time parts of the frame the GPU finished two
  frames ago, and `gpuFrameMs()` the whole frame.
  - Marks 0, 7, 8 and 9 belong to the renderer.
  - `Scene` uses 1 to 6.
- **GPU faults.** On a graphics exception, or a GPU wait longer than 3 s, the renderer logs
  `nucleus: GPU stalled ...`, and the application quits instead of hanging.
  - Exception `0x105` is the RSX refusing a state.
  - Under ps3run with output to a file, use `stdbuf -oL ps3run ...`, or the log stays buffered.
- `Input`: up to 7 pads, with `held()`, `pressed()`, `released()`, and sticks in [-1, 1] with a
  dead zone.
- `DebugText`: text inside the TV safe area. Lines 0 and 1 belong to the stats overlay.

### Meshes, shaders and textures

- `Mesh` is a static indexed triangle list in RSX memory, with a bounding sphere for culling.
  - Vertices carry position, normal, uv and RGBA; indices are 16-bit.
  - An optional tangent stream (xyz, w = handedness) serves normal maps;
    `computeTangents()` makes one from the uvs. The primitives carry tangents.
  - Skinned meshes add up to 4 joints per vertex, and up to 128 joints.
  - `Primitives::createCube`, `Plane`, `Sphere`, `Cylinder`, `Cone` and `Torus` make shapes.
- `ShaderProgram` is a Cg vertex and fragment pair.
  - `BuiltinShaders::load()` loads the built-in programs: `Unlit`, `Normals`, `Lit` (ambient +
    directional), `LitPoint` (one point light), and their `*Skinned` variants.
  - `LitNormalMap` and `LitPointNormalMap` (and their `*Skinned` variants) also read a
    tangent-space normal map. Deferred modes pick the matching G-buffer program themselves.
  - `load(name, vpo, fpo)` loads programs compiled with `rsx-cgc -bin`.
  - `compile()` compiles Cg source on the console.
- `Texture` is a 2D A8R8G8B8 texture, up to 4096x4096.
  - Power-of-two sizes are swizzled, others linear, both with mip chains.
  - `sampler()` sets filter (up to trilinear and 16x anisotropic) and wrap modes.
  - `createInHostMemory()` makes a linear texture in main memory that the PPU or SPUs write.
  - `Image` and `Textures::load()` decode PNG (every colour type) and JPEG.
  - `Textures::createNormalMap()` makes a normal map from a height field (green up, as glTF).
- Release textures and meshes only when the GPU is done with them: in `onShutdown()`, or after
  `Renderer::finish()`.

The scene fills these constants when a program declares them, matched by name:

| Constant | Program | Value |
|---|---|---|
| `modelViewProj`, `modelView`, `model`, `normalMatrix` | vertex | per object |
| `materialDiffuse`, `materialSpecular` | vertex | per material; specular w = shininess |
| `uvTransform` | vertex | per material: uv * xy + zw |
| `diffuseMap` (`sampler2D`) | fragment | per material, else white |
| `normalMap` (`sampler2D`) | fragment | per material, else flat; bound biased, reads -1..1 |
| `lightPosition`, `lightColor` | vertex | per point light pass, view space; w = 1 / range² |
| `ambientColor`, `dirLightDirection`, `dirLightColor` | fragment | per frame, view space |
| `lightBuffer` (`sampler2D`), `deferredParams` | fragment | deferred: the point light sum |
| `joints[384]` (`float4`) | vertex | per skinned draw: a 3x4 matrix per joint |

Meshes bind `POSITION`, `NORMAL`, `COLOR0` and `TEXCOORD0`, `TANGENT` when they have tangents;
skinned ones also `BLENDWEIGHT` and `BLENDINDICES`. Fragment constants are patched into the
ucode once per frame: keep per-object data in vertex constants.

### Scenes and materials

- `Scene::init(maxNodes, maxDraws, maxSkinJoints)` reserves everything up front.
  - `createNode(parent)` returns a node (position, rotation, scale, children);
    `destroyNode()` removes it and its children.
  - `setRenderable(mesh, material)` makes a node draw; neither is owned.
- `Material` holds:
  - `shader` and `lightShader`;
  - `diffuse`, `specular` and `shininess`;
  - `diffuseMap`, `normalMap` (read by the normal-map shaders) and `uvTransform`;
  - `blend`, `alphaCutoff` and `doubleSided`;
  - `castShadows` (default on; Opaque and AlphaTest only).
- `Scene::render(renderer, camera)` updates world matrices, culls, sorts and draws.
  - Opaque, then alpha-tested by shader, material and depth.
  - Then blended, back to front.
- `blend` is one of:
  - `Opaque`;
  - `AlphaTest` (pixels below `alphaCutoff` dropped);
  - `AlphaBlend` and `Additive` (no depth writes, no point lights).
- `SceneNode::setSkin(nodes)` connects a skinned mesh to its joint nodes. The scene computes
  the joint matrices of every visible skinned draw each frame.

### Lighting

`Scene::lighting()` holds `ambient`, one `directional` light and up to `kMaxPointLights` (256)
point lights. A point light has a position, colour, intensity and range, and can follow a node.
Its falloff `(1 - (d / range)²)²` reaches zero at the range.

`Scene::setLightingMode()` picks how point lights are drawn:

- **Forward** (the default): each light in view draws the objects in its range once more with
  their `lightShader`, additively, scissored to the light. The cost grows with lights × objects.
- **Deferred** (`initDeferred(renderer)` first): a light pre-pass on the GPU.
  1. Objects whose shader reads `lightBuffer` (built-in `Lit`, `LitSkinned`) draw normal and
     shininess into a G-buffer.
  2. Each light adds its pixels into a light buffer, limited by its depth bounds.
  3. The base pass adds the light buffer.

  Blended objects and other shaders stay forward. Specular takes the light's mean colour.
- **DeferredSpu** (`initDeferred(renderer, &jobs)` with `SpuJobs`, then `deferredSpuReady()`):
  the same pre-pass, with the lighting done on the SPUs.
  1. The GPU packs view distance, normal and shininess into one half-float target and copies it
     to main memory.
  2. The light job lights it in 64x32 tiles: it culls the lights per tile and row by depth range
     and tile planes, then lights 4 pixels per SIMD instruction.
  3. The frame is split: the GPU draws the next frame's G-buffer while the SPUs light this one,
     and the GPU never waits for them. Frames reach the screen one frame later.

  The renderer's width must be a multiple of 64. DeferredSpu needs about 27 MB of host memory
  (two sets of the copy and the light buffer, and the side command buffers); camera_demo uses a
  48 MB host buffer. `setSpuLightsOnGpu(true)` lights the packed G-buffer on the GPU, for
  comparing.

**Shadows** of the directional light (`initShadows(renderer, size = 1024, cascades = 3)` first,
then `directional.castShadows`): each frame draws cascaded shadow maps from the light, in every
lighting mode.

- The maps cover the camera's view up to `directional.shadowDistance` (40 by default) and fade
  out over its last tenth; beyond it everything is lit.
- The distance is split into the cascades (up to 4), near ones cover less and are sharper.
  `directional.shadowSplit` sets the split: 0 even, 1 logarithmic, 0.75 by default.
- Each cascade moves in whole texels, so shadow edges keep still while the camera moves.
- Receivers look up the map at a point moved 1.5 texels along their normal (normal offset),
  so lit surfaces have no acne and shadows still touch their casters.
- Casters: opaque and alpha-tested objects whose material has `castShadows` (alpha-tested ones
  with their holes). Turn it off for objects that cannot shadow anything, such as a flat floor:
  they would only fill the map.
- Receivers: shaders that declare `shadowMap` (built-in `Lit`, `LitSkinned`). The shadow
  darkens the directional light's diffuse and specular, not ambient or point lights.
- One depth texture with the cascades side by side, (size x cascades) x size in RSX memory:
  12 MB for 3 at 1024.

camera_demo `--bench`: 960x1080, 39 of the 112 lights in view, shadows on (3 cascades of 1024,
99 caster draws), GPU time per frame.

| Mode | GPU | Of which |
|---|---|---|
| Forward | 10.1 ms | shadow maps 0.76 |
| Deferred | 6.8 ms | G-buffer 0.5, lights 3.9, base 2.3 (shadow maps 0.76) |
| DeferredSpu | 5.0 ms | G-buffer and copy 2.6, base 2.3 (shadow maps 0.76) |

Shadows add about 1.4 ms in each mode: 0.76 ms for the maps, the rest for the lookup in the
base pass. A single 1024 map (`cascades = 1`) costs about 0.25 ms.

The SPUs spend about 16 ms in all on the light jobs, spread over 5 SPUs. Their light buffer is
at most 1/255 from an exact reference.

### Models

`tools/nmdlconv.py model.glb model.nmdl [--scale S] [--max-vertices N]` converts a glTF 2.0
model (`.gltf` or `.glb`) into a file the console loads without parsing.

What it keeps:
- node hierarchy and names;
- meshes, split to fit 16-bit indices, with flat normals where the file has none;
- tangents for meshes with a normal map, from the file or computed;
- the base colour and its texture, the normal texture, sampler, alpha mode and cutoff,
  double-sided, `KHR_materials_unlit`; metallic and roughness are approximated;
- embedded PNG and JPEG images;
- node animations, with cubic splines sampled at 30 keys per second;
- skins with up to 4 joints per vertex and 128 per mesh.

Morph targets, cameras, lights, and the textures other than base colour and normal are dropped
with a warning.

`Model::load()` / `loadFile()` load a model and check every offset. `ModelOptions` sets the
shaders for plain, unlit, skinned and normal-mapped materials; without the normal-map shaders a
model's normal maps are ignored. `instantiate(scene, parent, nodes)` adds an instance and
returns its root; the instances share the model's data. An `AnimationPlayer` (`bind(&model,
nodes)`, `play()`, `update(dt)`) plays one animation on one instance.

```cpp
SceneNode *nodes[16];	// at least windmill.nodeCount(); keep it while the instance lives
SceneNode *root = windmill.instantiate(scene, nullptr, nodes);
spin.bind(&windmill, nodes);
spin.play(windmill.findAnimation("Spin"));
```

### SPU jobs

`SpuJobs` runs short SPU programs on a libspumars job queue, on 5 SPUs by default.

```cpp
SpuJobs jobs;       jobs.init();
SpuProgram program; BuiltinJobs::load(program, BuiltinJobs::Id::Transform);
SpuFence fence;     fence.init();

SpuJob job;                                      // unchanged until the job finished
job.reset(program);
job.addInput(in, bytes);                         // 16-byte aligned, up to 16 KB each
job.setOutputSize(bytes);
auto *p = job.params<NucleusTransformParams>();  // the job's own data
p->out_ea = reinterpret_cast<uintptr_t>(out);
jobs.submit(job, fence);                         // or submitList()
fence.wait();
```

- **Placement.** Job descriptors and the data jobs use must not be on a PPU stack: SPU DMA
  doesn't reach it, and the job hangs silently. `submit()` refuses such addresses. Keep them
  static or on the heap.
- **Built-in jobs.** Each is `spu/<name>.c`, with its parameters in
  `include/nucleus/spu/<name>_job.h`.
- **A game's own jobs.** `$(MAKE) -C $(NUCLEUS)/spu SRCDIR=$(CURDIR)/spu OUTDIR=...` builds
  them; see `samples/spu_demo`.
- **Synchronizing with the GPU.**
  - The GPU writes and waits for labels: `gpuWriteLabel()` and `gpuWaitLabel()`, which waits for
    an exact value. Indices from `Renderer::kUserLabelFirst` are free.
  - The SPUs use `nucleus_wait_label()`, `nucleus_write_label()`, `nucleus_atomic_add()` and
    `nucleus_put_wait()` from `spu/nucleus_sync.h`.
  - Use one label per frame in flight: the next frame's jobs can finish before the GPU waits for
    this frame's.

## Notes

- The PS3 must run a program to its end: quit with Start or the XMB before loading the next one.
- MRT: the fragment program must declare a register for every target (targets 1-3 come from
  R2-R4; for a program that writes fewer outputs, `rsx-cgc -regcount n` with n = targets + 1),
  and the alpha test must be off. Otherwise the RSX faults on the first draw.
- Not done yet: compressed textures, morph targets, point light shadows, audio.
