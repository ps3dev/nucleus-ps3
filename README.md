# nucleus-ps3

A small C++ 3D engine library for the PlayStation 3, built on
[PSL1GHT](https://github.com/ps3dev/PSL1GHT) for real hardware. It gives a game:

- a fixed-step game loop, gamepad input and on-screen debug text;
- a scene graph with frustum culling, a sorted render queue and a quaternion camera;
- basic shapes, textures (procedural, PNG, JPEG, DXT-compressed), cube maps, normal maps, render targets;
- glTF 2.0 models with node animation and skinning, converted offline;
- Cg shaders, compiled offline or at run time;
- Blinn-Phong lighting with a directional light (cascaded shadows) and up to 256 point and spot
  lights (spot shadows): forward, deferred on the GPU, or deferred on the SPUs;
- ambient occlusion on the SPUs, in the deferred-on-the-SPUs mode;
- particle systems simulated on the SPUs, drawn as camera-facing quads, colliding with planes
  and, in the deferred-on-the-SPUs mode, with what the camera sees;
- post-processing: the frame drawn in half floats, with bloom, tone mapped, optionally smoothed by FXAA;
- SPU jobs on a libspumars job queue, synchronized with the GPU;
- audio: sounds (WAV, VAG) on 16 voices with 3D placement and reverb, and music streamed from
  a file, mixed on an SPU by PSL1GHT's libaudiomix.

The library is plain C++17 without exceptions or RTTI.

```
include/nucleus/        public headers; nucleus.hpp includes them all
src/                    engine sources
src/physics/            rigid body physics (include/nucleus/physics): PhysicsWorld over a core in
                        plain C, its SPU jobs (spu/), and tests of all of it for the PC (make -j -C
                        src/physics/tests)
shaders/                built-in Cg shaders, compiled offline and linked in
spu/                    built-in SPU jobs (one MARS job per .c), built with spu-gcc and linked in
tools/nmdlconv.py       converts glTF 2.0 models into the engine's .nmdl format
tools/ddsconv.py        compresses images into DXT1 / DXT3 / DXT5 DDS files
tools/vagconv.py        encodes WAV files into VAG files (PS-ADPCM)
samples/camera_demo/    fly camera, shapes, an orrery, a fence, glass, 12 point lights, 4 spot
                        lights and a swarm of 100; shadows, normal maps, every lighting mode,
                        a sky it reflects, bloom and tone mapping, sparks, smoke and mist, a
                        benchmark tour; 3D hums at the lights
samples/texture_demo/   texture layouts, mip levels, filtering, PNG / JPEG / DDS loading, DXT
samples/model_demo/     glTF models: textures, a normal map, alpha, an animated windmill,
                        skinned tentacles
samples/spu_demo/       SPU jobs: a PPU/SPU benchmark, then a texture SPUs write each frame
samples/audio_demo/     audio: 3D sounds circling the camera, effects, reverb, streamed music
                        (WAV and VAG)
samples/physics_demo/   physics: a wall to throw balls at, a pyramid, 512 and 1000 falling boxes,
                        balls and capsules, on the SPUs or the PPU
examples/               short programs to learn from, one per topic (see Examples)
```

## Building

You need the [ps3toolchain](https://github.com/ps3dev/ps3toolchain) with PSL1GHT and its
`rsx-cgc` shader compiler (from PSL1GHT 939fba2 on: older ones miscompile the normal-map
vertex programs):

```sh
export PS3DEV=/path/to/ps3dev
export PSL1GHT=$PS3DEV
export PATH=$PATH:$PS3DEV/bin:$PS3DEV/ppu/bin
```

`model_demo`, `audio_demo` and the examples also need `python3`. From the repository root:

```sh
make             # lib/libnucleus.a, the samples and the examples
make lib         # the library only
make examples    # the library and the examples only
make DEBUG=1     # development build (see below)
make install     # into $(PSL1GHT): INSTALL_DIR=<dir> installs elsewhere
make doc         # the API reference (HTML) into docs/ (see Documentation)
make clean
```

`make install` copies `libnucleus.a` to `ppu/lib`, the headers to `ppu/include/nucleus` and the
converters (`tools/*.py`) to `bin`.
SPU jobs, the built-in ones and a game's own, build through `spu/Makefile`, which finds their
headers in the repository.

`make DEBUG=1` defines `NUCLEUS_DEBUG` (`include/nucleus/debug.hpp`) for the library, its SPU
jobs and the samples. Only that build measures: GPU timestamps, PPU frame times and the stats
overlay, the `RenderStats` / `SceneStats` / SPU light job counters. It also has the debug
readbacks `Scene::dumpLighting`, `Texture::readTexels` and `Renderer::readFrame`. Without it the
API stays the same: counters read 0, GPU times -1, `dumpLighting` returns `ErrNotInBuild` and
the readbacks return false; the samples then show no stats, and `Scene::setSpuLightsOnGpu`
(DeferredSpu lit by the GPU, for comparing) does nothing. Run `make clean` when switching. `make DEBUG_RSX=1` also has the
GPU label every draw, for finding the draw that faults.

Each sample builds a `.self`: `make run` loads it with `ps3load`, `make pkg` builds a package
for the XMB. Each shows its controls on screen and lists them at the top of its `main.cpp`.
Under ps3run `/app_home` is not the program's directory: build paths from `argv[0]`, as
`texture_demo` does.

## Documentation

The public headers in `include/nucleus` carry Doxygen comments. The reference made from them is
published at [ps3dev.github.io/nucleus-ps3](https://ps3dev.github.io/nucleus-ps3/) by CI on every
push to `master`. CI also fails pull requests that cause Doxygen warnings, such as a public
declaration without a comment; to check a header change locally, build the HTML into `docs/` with:

```sh
make doc
```

Doxygen must be installed (the published reference uses Doxygen 1.18).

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

Copy `samples/camera_demo/Makefile` for the build. It finds the engine through `NUCLEUS` (by
default two directories up) and links `-lnucleus` with the libraries the engine needs:

```
-laudiomix -lspumarsjq -lspumars -laudio -lrsxcgc -lsimdmath -lrsx -lgcm_sys -lpngdec -ljpgdec -lsysmodule -lio -lsysutil -lrt -llv2 -lm
```

A game without audio may leave out `-laudiomix` and `-laudio`.

Each frame, `run()`:
1. polls the pad and the system (XMB "Quit Game" ends the loop);
2. calls `onFixedUpdate(dt)` zero or more times (`AppConfig::fixedStep`, 1/60 s by default);
3. calls `onUpdate(dt)` once with the real frame time;
4. calls `onRender(alpha)` and flips; `alpha` is how far the frame lies between the last two
   fixed steps.

`quit()` leaves the loop after the frame; `onShutdown()` runs before the engine shuts down.

## Examples

Each file in `examples/` is a program of its own that shows one part of the engine in as little
code as possible, with comments on the why. The samples are larger and combine many features.

| Example | Shows |
|---|---|
| [`hello_cube`](examples/hello_cube.cpp) | The smallest scene, a lit cube that turns |
| [`input_camera`](examples/input_camera.cpp) | The gamepad, a fly camera and text on the screen |
| [`scene_nodes`](examples/scene_nodes.cpp) | A hierarchy of nodes, a sun with a planet and its moon |
| [`textures`](examples/textures.cpp) | Textures from code and from a PNG, tiling, and a normal map |
| [`materials`](examples/materials.cpp) | Opaque, cut-out, glass and glowing surfaces |
| [`lights_shadows`](examples/lights_shadows.cpp) | A sun, a point light and a spot light, with shadows |
| [`deferred_lights`](examples/deferred_lights.cpp) | 100 moving point lights, lit by the SPUs |
| [`sky_post`](examples/sky_post.cpp) | A sky that the scene reflects, tone mapping, bloom and fog |
| [`decals`](examples/decals.cpp) | Scorch marks and dents projected onto surfaces |
| [`particles`](examples/particles.cpp) | A fountain of sparks and a column of smoke, simulated on the SPUs |
| [`model_animation`](examples/model_animation.cpp) | A glTF model with its animations, and a skinned one |
| [`physics`](examples/physics.cpp) | Crates to knock over, and a ray that finds what the camera looks at |
| [`audio`](examples/audio.cpp) | A sound that moves around the listener, effects, and music from a file |
| [`custom_shader`](examples/custom_shader.cpp) | A Cg shader of your own, compiled when the program starts |
| [`spu_job`](examples/spu_job.cpp) | An SPU program of your own, run on the job queue |

`make examples` builds them all; in `examples/`, `make <name>.self` builds one and
`make run EXAMPLE=<name>` loads it with `ps3load`. A new `.cpp` there is built without further
changes, and gets its page in the API reference from a block in `examples/examples.dox`.

## Engine API

**Conventions.**
- Fallible calls return `Result`: test it with `ok(r)`, print it with `resultString(r)`.
- Objects are constructed, then `init()` / `create()`; `release()` or the destructor frees
  them. Engine objects are not copyable. Nothing is allocated per frame.
- Math is vectormath via `nucleus/math.hpp`: right-handed, column vectors (`P * V * M * v`); the
  camera looks down -Z. Colours are linear RGBA in [0, 1].

### Renderer and input

- `Renderer` owns the RSX context: tiled colour and depth buffers with Zcull, triple buffering
  with flips at vblank, and the first display mode of 960x1080, 720p, 480 or 576 lines that the
  display takes.
  - The CPU builds up to `kFramesInFlight` (3) frames ahead of the GPU; per-frame data indexed
    `frameIndex() % kFramesInFlight` is free again when a frame begins. `finish()` waits for
    the GPU. Three, not two, because a split frame's second part ends the GPU's queue: with
    two, the GPU waited while the CPU built the next frame (2 ms a frame). When the GPU is the
    bottleneck, input reaches the screen up to a frame later than with two.
  - `PresentMode::Fifo` (the default) shows every frame at the display rate; `Latest` shows the
    newest finished frame at each vblank, for measuring frame times.
  - `RendererConfig::hostBufferSize` sets the RSX-visible main memory: the command buffer, then
    a heap (`allocHostMemory()`) for data the PPU or SPUs write.
- **Render targets.** `Texture::createRenderTarget()` makes a target, tiled for speed.
  - Draw into it with `setRenderTarget()`, or `setRenderTargets()` for up to 4 (MRT); return
    with `setMainTarget()`: the back buffer, or the scene target when one is set
    (`setSceneTarget()`, see Post-processing). Call `invalidateTextureCache()` before sampling
    a target.
  - A target smaller than the frame is drawn at its own size (viewport and scissor cover it);
    the depth buffer goes along from its top left corner, so draw such targets with depth
    testing off.
  - `TextureFormat::Half4` targets hold 4 half floats. The RSX cannot clear them with the
    clear command (draw a quad) and does not dither them; the renderer turns dithering off for
    them, and `floatTarget()` tells the alpha test to compare against a half float.
  - `bindDepthTexture(unit)` reads the depth buffer.
  - `setDepthTarget(texture)` draws depth only into a `TextureFormat::Depth24` target (a shadow
    map); `clearDepth()` clears it. Sampled with `tex2Dproj` it compares in hardware: 1 where
    the reference depth is at most the stored one; bilinear filtering blends 4 results.
  - `setViewport(x, y, w, h)` draws into a rectangle of the target until the next target change.
- **Split frames.** `splitFrame()` runs the commands recorded so far at once, and records the
  rest of the frame into a side buffer that runs after the next frame's first part: the GPU
  overlaps work it would otherwise wait for (see DeferredSpu).
- **Back buffer.** The GPU waits for a frame's back buffer to leave the screen before it draws
  into it. With a scene target that is at `setBackBufferTarget()` (post-processing's last
  pass), not at the frame's start: the scene's drawing overlaps the frame on screen, and the
  next frame's first part need not wait for a vblank (it did, and cost DeferredSpu 60 Hz).
- **GPU timing.** `gpuMark(m)` / `gpuMs(from, to)` time parts of the frame the GPU finished
  three frames ago, `gpuFrameMs()` the whole frame, `gpuIdleMs()` how long the GPU waited
  before it (for commands, or without a scene target for the back buffer). With a scene target
  the wait for the back buffer falls into the frame: into `PostProcess`'s time, which then
  shows a frame's slack. Marks 0 and 7-9 belong to the renderer, 1-6 and 10 to `Scene`, 12
  and 13 to `PostProcess`; 11 is free.
- **GPU faults.** On a graphics exception or a GPU wait over 3 s the renderer logs
  `nucleus: GPU stalled ...` and the application quits instead of hanging. Exception `0x105` is
  the RSX refusing a state. Under ps3run with output to a file, use `stdbuf -oL ps3run ...`.
- `Input`: up to 7 pads, with `held()`, `pressed()`, `released()`, and sticks in [-1, 1] with a
  dead zone. `DebugText`: text in the TV safe area; lines 0 and 1 belong to the stats overlay.

### Meshes, shaders and textures

- `Mesh` is a static indexed triangle list in RSX memory, with a bounding sphere for culling.
  - Vertices carry position, normal, uv and RGBA; indices are 16-bit.
  - An optional tangent stream (xyz, w = handedness) serves normal maps; `computeTangents()`
    makes one from the uvs.
  - Skinned meshes add up to 4 joints per vertex, and up to 128 joints.
  - `Primitives::createCube`, `Plane`, `Sphere`, `Capsule`, `Cylinder`, `Cone` and
    `Torus` make shapes, with tangents.
- `ShaderProgram` is a Cg vertex and fragment pair.
  - `BuiltinShaders::load()` loads the built-ins: `Unlit`, `Normals`, `Lit` (ambient +
    directional), `LitEnv` (+ sky ambient and the environment's reflection), `LitPoint` (one
    point light), `LitSpot` (one spot light), `LitNormalMap`, `LitPointNormalMap`,
    `LitSpotNormalMap` and `LitEnvNormalMap` (with a tangent-space normal map), and their
    `*Skinned` variants.
  - `load(name, vpo, fpo)` loads programs compiled with `rsx-cgc -bin`; `compile()` compiles Cg
    source on the console.
- `Texture` is a 2D texture up to 4096x4096, with mip chains: swizzled for power-of-two sizes,
  else linear.
  - `sampler()` sets filter (up to trilinear and 16x anisotropic) and wrap modes.
  - `Image` and `Textures::load()` decode PNG (every colour type) and JPEG.
  - DXT1, DXT3 and DXT5 take 1/8 or 1/4 of the memory of A8R8G8B8.
    `TextureOptions::compression` compresses as a texture is created (DXT1, DXT5, or by
    alpha); `Textures::load()` (from memory) and `loadFile()` (from the file system) also read
    DDS files, made offline by `tools/ddsconv.py`. In camera_demo (`--dxt`) compression
    changes no GPU time: its textures fit the texture cache.
  - `Textures::createNormalMap()` makes a normal map from a height field (green up, as glTF).
  - `createInHostMemory()` makes a linear texture in main memory that the PPU or SPUs write.
  - `createCube()` makes a cube map from six square faces (A8R8G8B8 or DXT), `createCubeHalf()`
    from float texels (half floats: values beyond 1). The faces are laid out as OpenGL's;
    shaders sample them with `texCUBE`.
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
| `lightSpot` | vertex | per spot light pass: the cone, xyz = direction · a, w = b |
| `ambientColor`, `ambientUp`, `dirLightDirection`, `dirLightColor` | fragment | per frame, view space |
| `envX`-`envZ`, `envMap` (`samplerCUBE`) | fragment | per frame: view → world rows, x.w = strength |
| `envLod` | vertex | per material: the environment's mip level |
| `lightBuffer` (`sampler2D`), `deferredParams` | fragment | deferred: the point light sum |
| `joints[384]` (`float4`) | vertex | per skinned draw: a 3x4 matrix per joint |

With `ambientUp`, `ambientColor` is the mean of `Lighting::ambient` and `ambientGround` and
`ambientUp` half their difference.

Meshes bind `POSITION`, `NORMAL`, `COLOR0`, `TEXCOORD0`, and `TANGENT` when they have tangents;
skinned ones also `BLENDWEIGHT` and `BLENDINDICES`. Fragment constants are patched into the
ucode once per frame: keep per-object data in vertex constants.

### Scenes and materials

- `Scene::init(maxNodes, maxDraws, maxSkinJoints)` reserves everything up front.
  `createNode(parent)` returns a node (position, rotation, scale, children), `destroyNode()`
  removes it and its children, and `setRenderable(mesh, material)` makes it draw (neither is
  owned).
- `Material` holds `shader`, `lightShader` and `spotShader`; `diffuse`, `specular` and `shininess`;
  `diffuseMap`, `normalMap` and `uvTransform`; `blend`, `alphaCutoff` and `doubleSided`; and
  `castShadows` (default on).
- `blend` is `Opaque`, `AlphaTest` (pixels below `alphaCutoff` dropped), or `AlphaBlend` /
  `Additive` (no depth writes, no point lights, no shadows cast).
- `Scene::render(renderer, camera)` updates world matrices, culls, sorts and draws: opaque and
  alpha-tested by shader, material and depth, then blended back to front.
- `SceneNode::setSkin(nodes)` connects a skinned mesh to its joint nodes; the scene computes the
  joint matrices of every visible skinned draw each frame.
- `Scene::setSky(cubeMap, intensity)` draws a cube map behind everything: a quad at the far plane
  after the opaque objects fills only the pixels nothing covers, 2 cycles each (in camera_demo's
  field view, mostly sky above, 0.03 ms more than the clear colour). `Textures::createSky()`
  generates one: a gradient from the ground through the horizon to the zenith, and a sun whose
  disc is bright enough (16 by default) to bloom; mipmapped, in half floats or (`halfFloat`
  false) 8 bits.
- `Scene::setEnvironment(cubeMap, strength)` gives the scene an environment: materials with an
  `envShader` (`LitEnv` and its twins) draw with it instead of `shader`, reflecting the cube map
  times their specular colour and `strength`, blurred by shininess (the mip level as wide as
  the highlight), and taking ambient light from above and below. Use an 8-bit copy: half-float
  taps cost four times as much. The environment shaders cost 4 more cycles (5 with a normal
  map): 0.56 ms in camera_demo's close view, with a 128 x 128 8-bit sky on the shapes and the
  fence (the floor keeps `Lit`). Without an environment, or without an `envShader`, nothing
  changes and nothing is paid.

### Lighting

`Scene::lighting()` holds `ambient` and `ambientGround` (the light from above and from below,
blended by how far a surface faces up in the environment shaders; the others take `ambient`),
one `directional` light and up to `kMaxPointLights` (256) point lights. A point light has a
position, colour, intensity and range, and can follow a node. Its falloff `(1 - (d / range)²)²`
reaches zero at the range.

A point light with `spotAngle` > 0 is a spot light: it shines along `direction` (turned with its
node), fully inside `spotAngle · (1 - spotSoftness)` of the axis and fading to nothing at
`spotAngle`. Spot lights draw with their own shaders (`Material::spotShader`, the built-in
`LitSpot` family; without one, `lightShader` lights them as point lights), so point lights pay
nothing for the cone. Culling, scissor and depth bounds use a sphere around the cone, smaller
than the light's own for narrow cones. A spot's forward passes shade only inside the cone: it is
drawn into the stencil buffer first, and the stencil cull drops the tiles outside before they
are shaded (`Scene::setSpotMasks`, on by default; for half angles up to 75°). In camera_demo that takes
60–80% off the spots' passes, for the same pixels.

`Scene::setLightingMode()` picks how point lights are drawn:

- **Forward** (the default): each light in view draws the objects in its range once more with
  their `lightShader` (spot lights: `spotShader`), additively, scissored to the light. The cost
  grows with lights × objects. Good for a few lights, and for scenes without a G-buffer.
- **Deferred** (`initDeferred(renderer)` first): a light pre-pass on the GPU. Objects whose
  shader reads `lightBuffer` (built-in `Lit`, `LitNormalMap` and their skinned variants) draw
  normal and shininess into a G-buffer; each light adds its pixels into a light buffer, limited
  by its depth bounds; the base pass adds the light buffer. Blended objects and other shaders
  stay forward. Specular takes the light's mean colour. For many lights when the SPUs are busy
  or main memory is short.
- **DeferredSpu** (`initDeferred(renderer, &jobs)` with `SpuJobs`, then `deferredSpuReady()`):
  the same pre-pass, lit on the SPUs. The fastest for many lights.
  1. The GPU packs view distance, normal and shininess into one half-float target and copies it
     to main memory.
  2. The light job lights it in 64x32 tiles: it culls the lights per tile and row by depth range
     and tile planes, then lights 4 pixels per SIMD instruction.
  3. The frame is split: the GPU draws the next frame's G-buffer while the SPUs light this one,
     and never waits for them. Frames reach the screen one frame later.

  The renderer's width must be a multiple of 64. DeferredSpu needs about 27 MB of host memory;
  camera_demo uses a 48 MB host buffer. `setSpuLightsOnGpu(true)` lights the packed G-buffer on
  the GPU, for comparing (debug builds only). The SPUs' light buffer is at most 1/255 from an exact reference.

  **Half-resolution lights** (`setHalfResolutionLights(true)`, off by default; camera_demo
  `--half-lights`): the light job lights the top left pixel of each 2x2 block and fills in the
  other three from the lit pixels around them, as bilinear filtering would, each weighted by how
  close its depth is to the pixel's, so light does not bleed from one surface onto another. All
  of it happens in the job; the GPU side does not change. Light jobs' SPU time per frame:

  | View | Full | Half |
  |---|---|---|
  | field | 16.1 ms | 9.3 ms |
  | row | 25.5 ms | 14.3 ms |
  | fence | 30.0 ms | 14.3 ms |
  | overview | 25.5 ms | 16.0 ms |
  | close | 38.8 ms | 18.8 ms |

  The lighting itself drops to a quarter; filling in the pixels costs about 3–4 ms of the rest.
  The pictures differ along edges and box corners only. Fine detail in the point and spot
  lights' highlights (normal maps) softens, and a surface narrower than 2 pixels can take its
  light from the surface behind.

**Ambient occlusion** (`setAmbientOcclusion(&ao)`, DeferredSpu only, off by default): the SPUs
darken creases and contact areas, from the same packed G-buffer the light job reads.

- An AO job per 27 rows (20 jobs at 960x1080) runs beside the light jobs. It works at half the
  resolution, 12 samples a pixel within `radius` world units (at most 12 half-resolution
  pixels), the kernel turned by 90° from row to row. A sample occludes by its cosine to the
  normal less `bias`, fading out by distance; `strength` scales the sum.
- The job then blurs it, 5x5 taps with the outer ones at half weight: every pixel averages the
  4 turns, so no pattern is left. A neighbour counts less as its depth differs from the pixel's,
  not at all from 1/8 of it, so AO doesn't bleed across edges. Each job shades 2 rows beyond its
  band on each side for the blur; taller bands share that cost (scratch up to 200 KB a job).
- The result goes into an 8-bit texture in main memory (1 MB per frame, two frames), which the
  lit shaders read filtered: one more texture read, 0.1–0.3 ms of GPU time in camera_demo's
  views, also in Forward and Deferred, which bind a white texture.
- It darkens the ambient light and the sky's reflection, and the point and spot lights by
  `direct` of it (0.5 by default; not physical, but where ambient light is weak, as in
  camera_demo, AO shows mostly there). The directional light keeps its shadow map.
- SPU time per frame: 13–19 ms in camera_demo's views, of which the blur and its extra rows
  about 5 ms (the light jobs: 16–39 ms), on 5 SPUs together; DeferredSpu still holds 60 Hz in
  every view.

camera_demo turns it on with radius 1.2, strength 3 and `direct` 0.5; Select + Triangle
toggles it, `--no-ao` starts without it.

**Shadows** of the directional light (`initShadows(renderer, size = 1024, cascades = 3)` first,
then `directional.castShadows`): cascaded shadow maps, in every lighting mode.

- The maps cover the view up to `directional.shadowDistance` (40 by default) and fade out over
  its last tenth. It is split into up to 4 cascades, near ones sharper; `shadowSplit` sets the
  split (0 even, 1 logarithmic, 0.75 by default).
- Cascades move in whole texels, so shadow edges keep still while the camera moves. Receivers
  look up the map 1.5 texels along their normal: no acne, and shadows still touch their casters.
- Casters: opaque and alpha-tested objects with `castShadows` (with their holes). Turn it off
  for objects that cannot shadow anything, such as a flat floor.
- Receivers: shaders that declare `shadowMap` (built-in `Lit`, `LitNormalMap` and their skinned
  variants). The shadow darkens the directional light, not ambient or point lights.
- One depth texture with the cascades side by side: 12 MB for 3 at 1024.

**Spot light shadows** (`initSpotShadows(renderer, size = 512, maps = 4)` first, then the
light's `castShadows`; cones up to 80°): one perspective map per spot, up to 8 side by side in
one depth texture (1 MB each at 512). Each frame the shadow-casting spots in view that cover the
most of the screen get the maps; the others light unshadowed. Casters are as above. Receivers:
the built-in `LitSpot` family, and Deferred's light pass (its own shader for shadowed spots).
DeferredSpu draws a shadowed spot as forward passes, as Forward does every spot: 0.15–0.9 ms
each in camera_demo. Point lights cast no shadows.

camera_demo `--bench` (debug builds) tours five views with every light on (112 point lights,
4 spot lights), the animation frozen, and runs each lighting mode in each; it prints the GPU
times, writes a screenshot of each and quits. 960x1080, normal maps, shadows (3 cascades of
1024) and spot shadows (4 maps of 512), the sky with its reflections, and fog. GPU time of the
scene per frame, shaders compiled with the rsx-cgc of PSL1GHT ff5c4d3; post-processing (bloom,
tone mapping and fog) adds 2.55 ms in every view (the time shown for it is longer when the frame has
time to spare: it then includes the wait for a free back buffer). With ambient occlusion in DeferredSpu (Forward
and Deferred read its white texture) and camera_demo's particles (sparks, colliding with the
scene in DeferredSpu, smoke and mist; their share in the last column, about the same in every
mode):

| View | Forward | Deferred | DeferredSpu | of it particles |
|---|---|---|---|---|
| field (43 lights in view) | 13.8 ms | 9.4 ms | 8.2 ms | 0.9 ms |
| row (the start view) | 17.4 ms | 13.7 ms | 9.8 ms | 1.1 ms |
| fence (low, under the spots) | 18.5 ms | 17.6 ms | 11.0 ms | 1.2 ms |
| overview (from high above) | 11.6 ms | 10.1 ms | 8.3 ms | 0.2 ms |
| close (low over the floor, in the cones) | 24.6 ms | 22.5 ms | 13.1 ms | 0.3 ms |

Without the particles (`--no-particles`) the scene took field 13.4 / 8.7 / 7.4, row 16.3 /
12.6 / 8.7, fence 17.3 / 16.4 / 9.9, overview 11.4 / 9.9 / 8.1 and close 24.3 / 22.2 / 12.9 ms.
The decals, with relief in the deferred modes, are in all of these: drawing them takes 0.02 ms
(overview) to 0.7 ms (close).

DeferredSpu holds 60 Hz in every view, post-processing included, and takes 1.7–2.1 ms of CPU time
per frame. In the field view, Deferred is G-buffer 1.1 + lights 4.7 + shading 3.6 ms, and DeferredSpu G-buffer and copy 2.8 (the copy
1.4) + shading 5.4 ms, with the lights on 5 SPUs; shading includes the particles and the
shadow maps (directional 0.8 ms, spots 0.4 ms) and, in DeferredSpu, the shadowed
spots' passes.

The four spot lights with their shadows cost this much GPU time, and the shadows (maps, passes and
filtering) this much of it (`--no-spots` and `--no-spot-shadows` leave them out):

| View | Forward | Deferred | DeferredSpu | Shadows alone: Forward | Deferred |
|---|---|---|---|---|---|
| field | 1.5 ms | 2.1 ms | 1.5 ms | 0.6 ms | 1.1 ms |
| row | 1.7 ms | 3.0 ms | 1.7 ms | 0.6 ms | 1.4 ms |
| fence | 2.7 ms | 5.5 ms | 2.7 ms | 0.5 ms | 2.0 ms |
| overview | 1.1 ms | 1.2 ms | 1.0 ms | 0.6 ms | 0.9 ms |
| close | 4.0 ms | 7.8 ms | 4.1 ms | 0.5 ms | 2.7 ms |

In DeferredSpu all of it is the shadows: the SPUs light the spots without one, for no GPU time. Only
in the close view does that keep the SPUs so busy that the GPU waits 4.6 ms for them, more than the
shadowed passes take. Forward's passes are masked to the lights' cones by stencil; without the masks
(`--no-spot-masks`, measured with an earlier version) the spots took it 6.5 ms in the fence view, and
the close view's shadowed ones took DeferredSpu to 19 ms, past a 60 Hz frame.

### Post-processing

`PostProcess::init(renderer)` creates a scene target of half floats (9 MB at 960x1080) and makes
it the renderer's scene target: the frame draws into it instead of the back buffer, so light adds
up beyond 1 without clipping. After the scene, `apply(renderer, &camera)` resolves it into the
back buffer and leaves that bound for overlays such as `DebugText` (the camera is for the fog):

```cpp
scene_.render(renderer(), camera_);
post_.apply(renderer(), &camera_);	// then the overlay, untouched by it
```

- **Bloom** (`setBloom()`, on by default): the light above `setBloomThreshold()` (1: full
  light) glows. A bright pass takes it from the scene target at half the width and a quarter of
  the height, two rounds of a 9-tap Gaussian blur it there, and the tone mapping adds it back
  times `setBloomIntensity()` (0.5) before the curve. Two 8-bit targets of 0.5 MB hold a quarter
  of the light, up to 4 times full light: half floats filtered four times slower. About 1 ms.
- **Tone mapping**: the scene times `setExposure()` (1 by default), then a curve that keeps
  values up to `setKnee()` (0.8) and bends brighter ones smoothly to white, which they reach at
  2.4 times full light; each channel on its own, so bright colours run to white. Dithered to 8
  bits. In camera_demo's close view the channels burned out at 255 drop from 17% to 2%; the
  rest of the image is unchanged.
- **Fog** (`setFog(&fog)`, off by default): distance fog in the tone-mapping pass. Each pixel
  fades towards the fog's colour by `1 - e^(-density · (distance - start))` of its distance,
  read from the depth buffer; the pixels nothing was drawn into (the sky) stay as they are. The
  colour is `Fog::color` times `Fog::cubeMap` along the pixel's view ray: with the sky's 8-bit
  copy the far floor fades into exactly the sky behind it. The fogged tone mapping takes 17
  cycles a pixel with bloom, against 9: 0.72 ms more in every view of camera_demo. Without fog
  the pass is as before.
- **FXAA** (`setFxaa(true)`, off by default): smooths edges in the tone-mapped image, one more
  full-screen pass through an 8-bit target of its own (4 MB). About 2.4 ms, 24
  cycles a pixel.
- A float target has no clear command: `Scene` fills the background, the pixels it drew nothing
  into, with the sky or the renderer's clear colour (a quad at the far plane after the opaque
  objects).
  Without a `Scene` the scene target is cleared with a full-screen quad after the resolve
  (0.5 ms).
- `setEnabled(false)` returns to drawing into the back buffer. `gpuMs(renderer)` times
  `apply()`: 1.8 ms with bloom, 0.8 ms with tone mapping alone, in every view.

camera_demo: Select + D-pad right cycles bloom and tone mapping, + FXAA, tone mapping alone, off;
Select + D-pad up/down changes the exposure; Select + D-pad left toggles the sky, its
reflection, its ambient light and the fog. `--no-post`, `--no-bloom`, `--fxaa`, `--no-sky` and
`--no-fog` set how it starts.

### Decals

A `Decal` projects a texture onto whatever opaque surfaces lie inside its box: scorch marks, dirt,
cracks, stains.

```cpp
Decal scorch;                              // yours: keep it while it is in the scene
scorch.position = Point3(0, -1, 0);        // the box's centre, on the floor
scorch.size = Vector3(2, 0.4f, 2);         // full edge lengths; projects along the box's y, down
scorch.texture = &scorchTexture;           // alpha 0 along its borders
scene.addDecal(&scorch);                   // up to 64; change it freely between frames
```

- It multiplies the lit surface, after the light passes and before the blended objects and
  particles: it takes the surface's light and shadows in every lighting mode, with one shader
  and no light work of its own. So it can only darken and tint, not brighten.
- `color` tints it (alpha: the opacity), `uvTransform` picks a part of an atlas, `orientation` turns
  the box. It fades towards the box's top and bottom (`edgeFade`) and on surfaces steep to its y
  axis (`fadeStart`, `fadeEnd`), so nothing smears down a wall. The surface's normal comes from
  the depth buffer; single pixels along the edges of objects in front can miss the decal.
- Moving objects passing through the box get it too.
- `normalMap` gives it relief: cracks and dents that catch the light of every lamp and the sun, in
  `Deferred` and `DeferredSpu` (`Forward` stores no normals and draws only the texture). `relief` sets
  the strength; without a `texture` the decal is relief only.

```cpp
Decal crack;
crack.position = Point3(2, -1, 3);
crack.size = Vector3(3, 0.4f, 3);
crack.texture = &crackTexture;             // the dark core; may be nullptr
crack.normalMap = &crackNormals;           // flat along its borders (Textures::createNormalMap)
scene.addDecal(&crack);
```

The relief goes into the G-buffer's normals, on top of the surface's own normal map. Objects
touched by such a decal then take their normal from there in the later passes too; that works
for the built-in `Lit` shaders, while materials with shaders of their own get it only from the
light buffer's lights. In `DeferredSpu`, objects much larger than the decals (a floor) pay for that
only in the screen rectangle around the decals' boxes.

The shader takes 23 fragment cycles on each pixel the box covers. camera_demo's first five decals (scorch
marks around the sparks, a ring painted over a cube's edge) cost 0.03 ms (field) to 0.11 ms (fence)
of GPU time (`SceneStats::gpuDecalsMs`). Relief takes another 27 cycles on those pixels;
two cracks and a patch of dents cost about 0.3 ms in all (row view, `DeferredSpu`). Select + Circle toggles them, `--no-decals`
starts without them, `--no-relief` leaves them flat.

### Particles

`ParticleSystem` simulates particles on the SPUs: they move, die and are born there, and the
jobs write each living one as a camera-facing quad straight into a vertex buffer in main memory
that the GPU draws. Up to 16384 particles per system, 8 systems.

```cpp
Texture sprite;  Textures::createParticle(sprite, 64, 0.3f);   // a soft white disc
Material sparkMat;
sparkMat.shader = &unlit;                  // the quads carry position, uv and colour
sparkMat.diffuseMap = &sprite;
sparkMat.diffuse = Color(4, 4, 4, 1);      // brighter than white: it blooms
sparkMat.blend = BlendMode::Additive;      // or AlphaBlend
sparkMat.doubleSided = true;

ParticleSystem sparks;
sparks.init(renderer, jobs, 4096, &sparkMat);
ParticleSystem::Emitter &e = sparks.emitter();   // read by every frame's jobs
e.position = Point3(0, 0, 0);  e.radius = 0.05f;
e.direction = Vector3(0, 1, 0); e.spread = 0.35f;
e.speedMin = 4;  e.speedMax = 6;  e.rate = 1500;  // per second
e.lifeMin = 1;   e.lifeMax = 1.6f;  e.drag = 0.3f; // gravity defaults to -9.81 in y
e.sizeStart = 0.035f;  e.sizeEnd = 0.015f;
e.colorStart = Color(1, 0.85f, 0.45f, 1);  e.colorEnd = Color(1, 0.3f, 0.05f, 0);
e.planes[0] = ParticleSystem::plane(Vector3(0, 1, 0), Point3(0, 0, 0));  // the floor
e.planeCount = 1;  e.bounce = 0.35f;  e.friction = 0.3f;
e.collideScene = true;                            // and what the camera sees (DeferredSpu)
scene.addParticles(&sparks);

sparks.update(dt);   // each update; the scene steps them by the time gathered when it renders
```

- `Scene::render` submits the systems' jobs (in DeferredSpu after the light and AO jobs, which
  the GPU waits for first), and draws the quads after the blended objects, with the material's blend mode and texture; the GPU waits on a label per frame in
  flight for the jobs to finish. `clear()` kills every particle, `alive()` and `spuMs()` report
  the last finished frame. Remove a system from the scene before releasing it, and release it
  before the `SpuJobs`.
- Jobs of 512 particles; new ones (`rate * dt`, the remainder carried over) are shared among
  them and take free slots. The random numbers are seeded per frame, so a fixed step gives the
  same particles every run (camera_demo's bench steps by 1/60 s).
- Soft particles: with `BuiltinShaders::UnlitSoft` as the material's shader, a particle fades
  out where the scene behind it comes closer than `setSoftness(distance)` (0.3 units unless set;
  0: hard), so large ones lying in the floor or against a wall show no straight cut. Scene binds
  the depth buffer for it (`Renderer::bindDepthTexture`, as the fog reads it), for any shader with
  a `softParams` constant and a `depthBuffer` sampler. 5 fragment cycles against Unlit's 1, but
  particles are bound by blending, not the shader: 2–7% more particle GPU time in camera_demo.
- Collision planes (up to 4, every lighting mode): a particle that crosses one is put back onto
  it, its speed into the plane reflected times `bounce`, its speed along it times
  `1 - friction` at each hit. The particle's centre collides, not its quad.
- Scene collision (`collideScene`, DeferredSpu only: elsewhere just the planes): the jobs wait
  for the frame's G-buffer copy, as the light jobs do, and fetch the texel under each living
  particle (depth and view-space normal; DMA lists of 32 sent while the step runs). A particle
  that went behind that surface from in front of it, by less than `sceneThickness` (0.3 units)
  or its step, goes back where it was, its velocity reflected about the surface's normal as at a
  plane. Only what the camera sees collides: off screen, or behind other objects, particles fall
  through. `sceneHits()` counts the frame's hits.
- Not sorted: additive particles look right in any order, alpha-blended ones overlap in slot
  order. Every slot is drawn, dead ones as empty quads.
- Memory: 32 bytes of state per particle and 3 vertex buffers of 144 bytes per particle in
  RSX-visible main memory: 7.4 MB for 16384.

camera_demo's sparks (4096 slots, additive, bouncing off the floor and, in DeferredSpu, the
scene), smoke (512, soft) and ground mist (256, soft) keep about 2,400 alive: 0.5 ms SPU time
(0.7–0.8 ms with the sparks' scene collision, 17–71 hits a frame; no GPU time: `--no-collision`
compares) and 0.2 ms (overview) to 1.1 ms (fence) GPU time (`SceneStats::gpuParticlesMs`), as
in the bench table above. `--hard-particles` draws smoke and mist without the fade,
`--unlit-particles` with Unlit. Fill rate is the cost: large alpha-blended quads overlapping each
other into the half-float frame. A first smoke, twice as large, cost the fence view 3.9 ms; a
first mist, with two thirds more particles a third larger, cost the row view 1 ms; lying close
to the fence view, the mist took 1.7 ms more there than now.

### Models

`tools/nmdlconv.py model.glb model.nmdl [--scale S] [--max-vertices N] [--compress]` converts a
glTF 2.0 model (`.gltf` or `.glb`) into a file the console loads without parsing. It keeps:

- the node hierarchy and names;
- meshes, split to fit 16-bit indices, with flat normals where the file has none, and tangents
  where a normal map needs them;
- the base colour and normal textures, samplers, alpha mode and cutoff, double-sided,
  `KHR_materials_unlit`; metallic and roughness are approximated;
- embedded PNG and JPEG images; `--compress` (needs Pillow) stores base colour images as DXT
  DDS files;
- node animations, with cubic splines sampled at 30 keys per second;
- skins with up to 4 joints per vertex and 128 per mesh.

Morph targets, cameras, lights and other textures are dropped with a warning.

`Model::load()` / `loadFile()` load a model and check every offset. `ModelOptions` sets the
shaders for plain, unlit, skinned and normal-mapped materials (without normal-map shaders a
model's normal maps are ignored). `instantiate(scene, parent, nodes)` adds an instance and
returns its root; instances share the model's data. An `AnimationPlayer` (`bind(&model,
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

- Job descriptors and the data jobs use must not be on a PPU stack: SPU DMA doesn't reach it
  and the job hangs silently. `submit()` refuses such addresses; keep them static or on the heap.
- Built-in jobs are `spu/<name>.c`, with their parameters in `include/nucleus/spu/<name>_job.h`.
  `$(MAKE) -C $(NUCLEUS)/spu SRCDIR=$(CURDIR)/spu OUTDIR=...` builds a game's own; see
  `samples/spu_demo`.
- Synchronizing with the GPU: the GPU writes and waits for labels (`gpuWriteLabel()`,
  `gpuWaitLabel()` for an exact value; indices from `Renderer::kUserLabelFirst` are free). The
  SPUs use `nucleus_wait_label()`, `nucleus_write_label()`, `nucleus_atomic_add()` and
  `nucleus_put_wait()` from `spu/nucleus_sync.h`. Use one label per frame in flight: the next
  frame's jobs can finish before the GPU waits for this frame's.
- A second queue, for a game's own work beside `DeferredSpu`: `queue.init(jobs, config)` shares
  the SPUs of `jobs`. Jobs start in order within a queue, so there they would wait behind the
  light jobs; in a second one they run while those wait for the G-buffer. A queue keeps an SPU
  until it has no job left to start, `config.priority` only decides who gets it then: too much
  work delays the lights. camera_demo's close view, the heaviest, has room for 22.5 ms of SPU
  time per frame in jobs of 0.5 ms that don't use main memory; from 25 ms on some frames' work
  is late, and from about 32 ms the frame rate drops. 3 SPUs for the second queue instead of 5
  made no difference. `--bench --spu-load <SPUs>` (debug builds) measures it.

### Physics

`PhysicsWorld` moves rigid bodies: spheres, capsules, boxes and planes that fall, collide, slide, stack and
come to rest, up to 1024 of them.

```cpp
SpuJobs jobs, physicsJobs;    jobs.init();  physicsJobs.init(jobs, SpuJobsConfig());
PhysicsConfig config;         config.jobs = &physicsJobs;   // without: the PPU steps it
PhysicsWorld world;           world.init(config);

world.add(PhysicsBody::plane(Vector3(0, 1, 0), Point3(0.0f)));
PhysicsBody crate = PhysicsBody::box(Vector3(0.5f), 200.0f);   // half extents, kg
crate.position = Point3(0, 5, 0);
crate.node = node;                               // a SceneNode without a parent: follows the body
const BodyId id = world.add(crate);

world.step(dt);                                  // in Application::onFixedUpdate
world.updateNodes(alpha);                        // in Application::onRender, before scene.render()
for (u32 i = 0; i < world.hitCount(); ++i)       // bodies that met: sounds, damage
    play(world.hits()[i].position, world.hits()[i].speed);

PhysicsBody man = PhysicsBody::capsule(0.3f, 0.6f, 80.0f);     // radius, half its straight part, kg
man.upright = true;                              // nothing turns him but the game
const BodyId player = world.add(man);
PhysicsRayHit hit;                               // the first body on a line: here the ground below
if (world.rayCast(world.position(player), below, hit, player)) // ... but for the one asking
    land(hit.body, hit.position, hit.normal);
```

- On the SPUs a step runs beside the frame, and the next `step()` takes its result: everything is
  seen one step later. When the SPUs were too busy to finish it by then, the next one is queued
  behind it, and its result is seen a step later still (`stats().behind` is 2); `step()` waits
  only when two are unfinished. Up to 8 jobs, one an SPU, find the pairs of bodies near each other, as many their
  contact points, and one solves the contacts and moves the bodies. Give the world a queue of
  its own, as above: on the Scene's it would wait behind the light jobs.
- Changes (`add()`, `applyImpulse()`, `setTransform()`, ...) take effect at the next `step()`.
- The same input gives the same result, whatever the number of SPUs. The PPU's differs from the
  SPUs', which round differently: a stack stands the same, but bodies tumbling over each other
  end up elsewhere.
- `rayCast()` is answered at once, by the PPU, for where `position()` says the bodies are. A body
  that the line starts in is not hit, and none is woken. A line across the scene takes the PPU
  0.015 ms with 512 bodies and 0.026 ms with 1000.
- A body of mass 0 is fixed; with a velocity it moves and carries what stands on it.
- A body slower than `PhysicsConfig::sleepSpeed` for half a second sleeps: it stays where it is
  and costs little. Whatever comes near wakes it before it is hit, and so do changes to it or to
  what it touches, a fixed body moving near it, and `setGravity()`. 0: nothing sleeps.
- SPU time per step in `physics_demo --bench` (debug builds; mean over 8 s, longest), and the
  PPU's without jobs:

  | Scene | Contacts | SPUs | of it the solver | on the PPU instead |
  |---|---|---|---|---|
  | wall, 120 bricks | 322 | 0.4 ms (1.0) | 0.2 ms (0.7) | 1.1 ms (4.0) |
  | pyramid, 120 boxes | 225 | 0.2 ms (0.7) | 0.1 ms (0.5) | 0.6 ms (2.8) |
  | rain, 512 boxes and balls | 1271 | 2.7 ms (3.9) | 1.3 ms (2.1) | 8.8 ms (12.6) |
  | capsules, 512 with boxes and balls | 1388 | 2.6 ms (4.1) | 1.2 ms (2.3) | 6.9 ms (12.3) |
  | storm, 1000 boxes and balls | 2541 | 6.0 ms (8.3) | 2.6 ms (4.2) | not measured |

  Rain and storm fall asleep only towards the end or after it, and differ a little from build to
  build in when: compare the longest. With the jobs a step takes the PPU 0.1 to 0.3 ms on average.
- Beside `DeferredSpu` one SPU for the world's queue is enough (`SpuJobsConfig::spuCount`): five
  brought nothing in camera_demo's close view, its heaviest. With one, that keeps 60 Hz with 512
  boxes tumbling (at most 3.9 ms of SPU time a step, 1.7 at rest) and with 24 crates drawn;
  few steps are late, and the PPU spends 0.2 ms a step. More than one needs PSL1GHT a9b007e or
  later: before it, a step queued behind an unfinished one could get stuck until the lights were
  done. `--bench --boxes` (debug builds) measures it, `--box-spus <n>` with more SPUs.
- Not there: triangle meshes, joints, a character controller (steps, slopes). A body moving more
  than its own size in a step can pass through another.
- `make -j -C src/physics/tests` tests it on the PC, the SPU jobs included.

### Audio

`Audio` drives PSL1GHT's libaudiomix: 16 voices, mixed by a short SPU job per 5.3 ms block of
the audio port. It takes an SPU of its own, the sixth beside `SpuJobs`' five. (In the job
queue's MARS context it underran: jobs hold their SPUs, DeferredSpu's light jobs also while
they wait for the GPU, and the mix job missed its turn.)

```cpp
Audio audio;  audio.init();
Sound chime;  chime.loadFile(path);              // WAV (PCM 8/16 bit) or VAG (PS-ADPCM), mono or stereo

audio.play(chime);                               // fire and forget
PlayParams p;
p.loop = true;  p.positional = true;  p.node = lampNode;  p.farDistance = 40.0f;  p.farCutoff = 1500;
Voice hum = audio.play(humSound, p);             // follows the node; setVolume / setPitch / stop(hum)

Music music;  music.open(audio, musicPath);  music.play(1.5f);   // streamed, 1.5 s fade-in

// once a frame
audio.update(camera);                            // the camera is the listener
music.update(dt);
```

- With every voice busy, `play()` takes the voice of the oldest sound of lower or equal
  `PlayParams::priority`, or returns an invalid `Voice`. A `Voice` goes stale when its sound
  ends; calls with a stale one do nothing.
- Positional voices: full volume within `nearDistance`, falling as nearDistance / distance up to
  `farDistance`, with an optional low-pass towards far (`farCutoff`). They are placed in the
  camera's view space, so a sound keeps its side of the screen however the camera turns.
- Groups (Effects, Music, Speech, Interface) each have a volume; `setReverb()` sets the shared
  reverb, `PlayParams::reverb` each voice's send.
- The mixer reads a sound while it plays: `stopSound()` before releasing it.
- `Music` reads a WAV (16-bit) or VAG file on a thread of its own into a ring of buffers
  (`MusicOptions`), and loops at the file's loop point.
- `tools/vagconv.py in.wav out.vag [--loop | --loop-start FRAME]` encodes PS-ADPCM, a quarter
  of the size of 16-bit PCM; it keeps a WAV's `smpl` loop.
- `stats()`: voices playing, underruns since init, the mix job's SPU time per block (on
  hardware about 15 to 50 µs for 4 or 5 voices, up to 120 µs for all 16).

## Notes

- The PS3 must run a program to its end: quit with Start or the XMB before loading the next one.
- MRT: the fragment program must declare a register for every target (targets 1-3 come from
  R2-R4; for a program that writes fewer outputs, `rsx-cgc -regcount n` with n = targets + 1),
  and the alpha test must be off. Otherwise the RSX faults on the first draw.
- Not done yet: morph targets, point light shadows.
