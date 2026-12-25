# Particles {#guide_particles}

Reference: [ParticleSystem](@ref nucleus::ParticleSystem).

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
- `burst(count, source)` emits many at once, up to 16 times a frame and anywhere: dust where things
  land, splinters where they break. They move and look as the emitter says; with its `rate` at 0
  there is nothing else.

  ```cpp
  ParticleSystem::Source s;          // where, which way, how fast, how long
  s.position = hit.position;  s.direction = hit.normal;  s.spread = 1.2f;
  dust.burst(60, s);
  ```

  What finds no free slot is left out; in systems larger than 512, best with a multiple of that,
  each job of 512 slots takes an even share. A system for each look is enough
  (`samples/crate_game/source/main.cpp`: earth, sand and splinters).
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
- Sorting: the particles of a system with an `AlphaBlend` material are drawn from the farthest to
  the nearest, by their centres' depth in the view (`setSorted(false)`: as they lie in memory).
  Each job writes a key per particle, and the frame's last job sorts them (a radix sort) into an
  index buffer; the quads stay in place. Additive particles look right in any order and are not
  sorted. The material's blend counts at `init()`. Systems are not sorted among each other: they
  are drawn in the order of `addParticles()`.
- Every slot is drawn, dead ones as empty quads.
- Memory: 32 bytes of state per particle and 3 vertex buffers of 144 bytes per particle in
  RSX-visible main memory: 7.4 MB for 16384. Sorted systems add 4 bytes and 3 index buffers of
  8 bytes per particle: 0.45 MB for 16384.

camera_demo's sparks (4096 slots, additive, bouncing off the floor and, in DeferredSpu, the
scene), smoke (512, soft) and ground mist (256, soft) keep about 2,400 alive. They
take 0.3 ms of SPU time, 0.4 ms with the sparks' scene collision (17–71 hits a frame), 0.05 ms of
it for sorting smoke and mist; and 0.2 ms (overview) to 1.1 ms (fence) of GPU time
(`SceneStats::gpuParticlesMs`), as in the table of the [lighting guide](@ref guide_lighting_times).
Neither the collision (`--no-collision` compares) nor the sorting (`--unsorted-particles`) changes
the GPU time. `--hard-particles` draws smoke and mist without the fade,
`--unlit-particles` with Unlit. Fill rate is the cost: large alpha-blended quads overlapping each
other into the half-float frame. A first smoke, twice as large, cost the fence view 3.9 ms; a
first mist, with two thirds more particles a third larger, cost the row view 1 ms; lying close
to the fence view, the mist took 1.7 ms more there than now.
