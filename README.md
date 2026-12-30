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
- decals, with relief in the deferred modes;
- landscapes from a grid of heights, their ground mixed from four textures;
- rigid body physics on the SPUs: spheres, capsules, boxes, planes and landscapes, up to 1024 bodies,
  ray casts, and characters that walk, climb steps and jump;
- post-processing: the frame drawn in half floats, with bloom, tone mapped, optionally smoothed by FXAA;
- SPU jobs on a libspumars job queue, synchronized with the GPU;
- on-screen displays: smooth text in any size, images and bars, the same in every video mode;
- audio: sounds (WAV, VAG) on 16 voices with 3D placement and reverb, and music streamed from
  a file, mixed on an SPU by PSL1GHT's libaudiomix.

The library is plain C++17 without exceptions or RTTI.

```
include/nucleus/        public headers; nucleus.hpp includes them all
src/                    engine sources
src/animation/          playing and mixing a model's animations, with tests for the PC (make -C
                        src/animation/tests)
src/physics/            rigid body physics (include/nucleus/physics): PhysicsWorld over a core in
                        plain C, its SPU jobs (spu/), and tests of all of it for the PC (make -j -C
                        src/physics/tests)
src/terrain/            landscapes: HeightField and Terrain, with tests for the PC (make -C
                        src/terrain/tests)
shaders/                built-in Cg shaders, compiled offline and linked in
spu/                    built-in SPU jobs (one MARS job per .c), built with spu-gcc and linked in
tools/nmdlconv.py       converts glTF 2.0 models into the engine's .nmdl format
tools/ddsconv.py        compresses images into DXT1 / DXT3 / DXT5 DDS files
tools/vagconv.py        encodes WAV files into VAG files (PS-ADPCM)
tools/fontconv.py       converts TrueType fonts into the engine's .nfont format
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
samples/crate_game/     a small game: walk over hills and knock stacks of crates off their
                        platforms with balls; shadows, dust, impact marks, sounds
samples/lamplighter/    a third-person game: light the 24 lamps of a village at dusk while three
                        guards patrol and chase; animated robots, a follow camera, path finding,
                        with tests for the PC (make -j -C samples/lamplighter/tests)
examples/               short programs to learn from, one per topic (see Examples)
guide/                  the guide pages of the documentation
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
make PROFILE=1   # profile build (see below)
make install     # into $(PSL1GHT): INSTALL_DIR=<dir> installs elsewhere
make doc         # the documentation (HTML) into docs/ (see Documentation)
make clean
```

`make install` copies `libnucleus.a` to `ppu/lib`, the headers to `ppu/include/nucleus` and the
converters (`tools/*.py`) to `bin`.
SPU jobs, the built-in ones and a game's own, build through `spu/Makefile`, which finds their
headers in the repository.

`make PROFILE=1` is the release build with measuring in it: it defines `NUCLEUS_PROFILE`
(`include/nucleus/profile.hpp`) for the library, its SPU jobs and the samples. Only that build measures: GPU timestamps, PPU frame times and the stats
overlay, the `RenderStats` / `SceneStats` / SPU light job counters. It also has the debug
readbacks `Scene::dumpLighting`, `Texture::readTexels` and `Renderer::readFrame`. Without it the
API stays the same: counters read 0, GPU times -1, `dumpLighting` returns `ErrNotInBuild` and
the readbacks return false; the samples then show no stats, and `Scene::setSpuLightsOnGpu`
(DeferredSpu lit by the GPU, for comparing) does nothing. Run `make clean` when switching.

`make DEBUG=1` is PSL1GHT's build for a debugger: easy to step through, slower, and without the
measuring unless `PROFILE=1` is given too. (Until December 2026 `DEBUG=1` was the name of the
profile build, and `NUCLEUS_PROFILE` was `NUCLEUS_DEBUG`.) `make DEBUG_RSX=1` has the GPU label every
draw, for finding the draw that faults.

Each sample builds a `.self`: `make run` loads it with `ps3load`, `make pkg` builds a package
for the XMB. Each shows its controls on screen and lists them at the top of its `main.cpp`.
Under ps3run `/app_home` is the program's directory, or the one given with `--serve`: build paths
to the program's files from `argv[0]`, as `texture_demo` does. Screenshots go to `/app_home/`.

## Documentation

**[ps3dev.github.io/nucleus-ps3](https://ps3dev.github.io/nucleus-ps3/)** has the
API reference and a guide to each part of the engine, with how it works and what it costs:

- [Writing a game](https://ps3dev.github.io/nucleus-ps3/guide_start.html): a complete small game, its build, the frame and the conventions
- [Renderer and input](https://ps3dev.github.io/nucleus-ps3/guide_renderer.html): frames in flight, render targets, GPU timing and faults
- [Meshes, shaders and textures](https://ps3dev.github.io/nucleus-ps3/guide_resources.html): formats, the built-in shaders, the constants the scene fills
- [Scenes and materials](https://ps3dev.github.io/nucleus-ps3/guide_scene.html): nodes, blending, the sky and what reflects it
- [Lighting](https://ps3dev.github.io/nucleus-ps3/guide_lighting.html): the lighting modes, ambient occlusion, shadows, and what each costs
- [Post-processing](https://ps3dev.github.io/nucleus-ps3/guide_post.html): bloom, tone mapping, fog and FXAA
- [Decals](https://ps3dev.github.io/nucleus-ps3/guide_decals.html): marks and relief on surfaces
- [Particles](https://ps3dev.github.io/nucleus-ps3/guide_particles.html): emitters, soft particles and collision
- [Models](https://ps3dev.github.io/nucleus-ps3/guide_models.html): converting glTF files, animation
- [SPU jobs](https://ps3dev.github.io/nucleus-ps3/guide_spu.html): jobs of your own, synchronizing with the GPU, a second queue
- [Physics](https://ps3dev.github.io/nucleus-ps3/guide_physics.html): bodies, ray casts, sleeping, and times on the SPUs and the PPU
- [Landscapes](https://ps3dev.github.io/nucleus-ps3/guide_terrain.html): hills from a grid of heights, a ground of four textures, and what they cost
- [On-screen display](https://ps3dev.github.io/nucleus-ps3/guide_canvas.html): text, images and bars over the scene, and fonts
- [Audio](https://ps3dev.github.io/nucleus-ps3/guide_audio.html): voices, 3D sound, reverb and music

CI builds it from the Doxygen comments in `include/nucleus`, the pages in `guide/` and the examples,
and publishes it on every push to `master`. It fails pull requests that cause Doxygen warnings, such
as a public declaration without a comment. `make doc` builds the same into `docs/`; it needs Doxygen
(the published one is made with 1.18).

## Writing a game

Derive from `nucleus::Application`, override the hooks you need and call `run()`:

```cpp
class Game : public nucleus::Application {
	nucleus::Result onInit() override;		// load shaders, meshes and textures, build the scene
	void onFixedUpdate(f32 dt) override;	// steps of 1/60 s, for physics
	void onUpdate(f32 dt) override;			// input, movement; quit() ends the loop
	void onRender(f32 alpha) override;		// scene_.render(renderer(), camera_)
	void onShutdown() override;				// release what onInit made
};
```

[`hello_cube`](examples/hello_cube.cpp) is the smallest complete program. For a project of your own,
copy `samples/camera_demo/Makefile`: it finds the engine through `NUCLEUS` and has the libraries to
link. More in [Writing a game](https://ps3dev.github.io/nucleus-ps3/guide_start.html).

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
| [`terrain`](examples/terrain.cpp) | Hills from a grid of heights, with columns standing on them |
| [`canvas`](examples/canvas.cpp) | A score, a health bar and a menu drawn over a scene |
| [`audio`](examples/audio.cpp) | A sound that moves around the listener, effects, and music from a file |
| [`custom_shader`](examples/custom_shader.cpp) | A Cg shader of your own, compiled when the program starts |
| [`spu_job`](examples/spu_job.cpp) | An SPU program of your own, run on the job queue |

`make examples` builds them all; in `examples/`, `make <name>.self` builds one and
`make run EXAMPLE=<name>` loads it with `ps3load`. A new `.cpp` there is built without further
changes, and gets its page in the API reference from a block in `examples/examples.dox`.

## Performance

GPU time of camera_demo's scene per frame on a PS3 at 960x1080, with 112 point lights, 4 spot lights,
shadows, normal maps, sky reflections, decals and particles; post-processing adds 2.6 ms:

| View | Forward | Deferred | Deferred on the SPUs |
|---|---|---|---|
| field (43 lights in view) | 13.9 ms | 9.6 ms | 8.2 ms |
| row (the start view) | 17.5 ms | 13.9 ms | 9.8 ms |
| fence (low, under the spots) | 18.3 ms | 17.0 ms | 10.7 ms |
| overview (from high above) | 11.8 ms | 10.6 ms | 8.4 ms |
| close (low over the floor, in the cones) | 24.5 ms | 21.9 ms | 12.9 ms |

Deferred on the SPUs holds 60 Hz in every view, with ambient occlusion on top. How it is measured, and
more figures, are in the [lighting guide](https://ps3dev.github.io/nucleus-ps3/guide_lighting.html); 1000 falling
boxes and balls take the SPUs 6 ms a step ([physics guide](https://ps3dev.github.io/nucleus-ps3/guide_physics.html)).

## Notes

- The PS3 must run a program to its end: quit with Start or the XMB before loading the next one.
- Not done yet: morph targets, point light shadows, levels of detail (meshes and landscapes),
  triangle meshes and joints in the physics.
