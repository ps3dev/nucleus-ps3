# Physics {#guide_physics}

Reference: [PhysicsWorld](@ref nucleus::PhysicsWorld), [PhysicsBody](@ref nucleus::PhysicsBody), [PhysicsConfig](@ref nucleus::PhysicsConfig).

`PhysicsWorld` moves rigid bodies: spheres, capsules and boxes that fall, collide, slide, stack and
come to rest, on planes, each other and landscapes, up to 1024 of them.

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
- `PhysicsBody::ground(field)` is a landscape, solid from its surface down: the `HeightField` that
  `Terrain` draws ([landscapes](@ref guide_terrain)). It is not copied. Keep it until the body is
  removed and, on the SPUs, `finish()` was called. A body touches it in one direction at a time, so a
  large box across a sharp ridge may wobble; bodies wider than 15 of its squares touch only every second
  point, or every fourth.
- `PhysicsBody::groups` says what a body is, in 8 bits that the game gives a meaning, and `ignores`
  which groups it passes through: a ball and who throws it, or ghosts and walls. One of two bodies
  ignoring the other is enough. Such pairs are left out where pairs are found, which
  costs 0.02 ms a step with 1000 bodies. `setGroups()` changes both later, and `rayCast()` can leave out groups too.

  ```cpp
  constexpr u8 kPlayer = 1, kBalls = 2;           // bits
  man.groups = kPlayer;
  ball.groups = kBalls;  ball.ignores = kPlayer;
  ```
- A body of mass 0 is fixed; with a velocity it moves and carries what stands on it.
- A body slower than `PhysicsConfig::sleepSpeed` for half a second sleeps: it stays where it is
  and costs little. Whatever comes near wakes it before it is hit, and so do changes to it or to
  what it touches, a fixed body moving near it, and `setGravity()`. 0: nothing sleeps.
- SPU time per step in `physics_demo --bench` (profile builds; mean over 8 s, longest), and the
  PPU's without jobs:

  | Scene | Contacts | SPUs | of it the solver | on the PPU instead |
  |---|---|---|---|---|
  | wall, 120 bricks | 322 | 0.4 ms (1.0) | 0.2 ms (0.7) | 1.1 ms (4.0) |
  | pyramid, 120 boxes | 225 | 0.2 ms (0.8) | 0.1 ms (0.5) | 0.6 ms (2.8) |
  | rain, 512 boxes and balls | 1271 | 2.8 ms (4.0) | 1.3 ms (2.1) | 8.9 ms (12.7) |
  | capsules, 512 with boxes and balls | 1431 | 2.5 ms (4.2) | 1.1 ms (2.3) | 6.9 ms (12.0) |
  | storm, 1000 boxes and balls | 2541 | 6.3 ms (8.6) | 2.6 ms (4.2) | not measured |

  Rain, capsules and storm fall asleep only towards the end or after it, and differ a little from build to
  build in when: compare the longest. With the jobs a step takes the PPU 0.1 to 0.3 ms on average.
- On hills more bodies stay awake than on a plane, as they roll into the hollows. A step with boxes,
  balls and capsules falling onto them (mean over 12 s, longest):

  | Bodies | Contacts | SPUs | PPU beside them | on the PPU instead |
  |---|---|---|---|---|
  | 100 | 213 | 0.8 ms (1.0) | 0.1 ms | 2.3 to 2.7 ms (3.1) |
  | 300 | 727 | 2.6 ms (3.3) | 0.1 ms | 8.3 to 8.6 ms (9.5) |
  | 1000 | 2711 | 10.4 ms (12.2) | 0.3 to 0.5 ms | not measured |

  A ray to the ground takes the PPU 0.024 to 0.042 ms among them.
- Beside `DeferredSpu` one SPU for the world's queue is enough (`SpuJobsConfig::spuCount`): five
  brought nothing in camera_demo's close view, its heaviest. With one, that keeps 60 Hz with 512
  boxes tumbling (at most 3.9 ms of SPU time a step, 1.7 at rest) and with 24 crates drawn;
  few steps are late, and the PPU spends 0.2 ms a step. More than one needs PSL1GHT a9b007e or
  later: before it, a step queued behind an unfinished one could get stuck until the lights were
  done. `--bench --boxes` (profile builds) measures it, `--box-spus <n>` with more SPUs.
- `PhysicsCharacter` walks, climbs steps and jumps:

  ```cpp
  PhysicsCharacter man;
  man.init(world, CharacterConfig(), Point3(0, 0, 0));   // where the feet are
  ...                                                    // each step, before world.step(dt):
  man.move(Vector3(x, 0, z) * 5.0f, jump, dt);
  ```

  It walks up and down steps of up to 0.35 m and slopes of up to 0.8 radians (both can be set) and
  slides down steeper ones. It is stopped by higher ledges, rides on what moves, weighs on what it
  stands on, and pushes loose things. Its body is a capsule that floats a step's height above the
  ground: what is lower, a ball, say, passes between its legs, and landing is no hit but `landed()`.
  `samples/crate_game/source/round.cpp` uses it.
- `ballCast()` is `rayCast()` for a ball: whether something thicker than a line fits through.
  `FollowCamera` uses it to follow a character without going into walls:

  ```cpp
  follow.update(input, &world, feet, dt, camera);   // each frame, after updateNodes()
  man.move(follow.onGround(input.leftStick()) * 4.5f, jump, dt);   // up: away from the camera
  ```

  `samples/lamplighter` is played this way.
- To steer a body in the air, or any other that gravity acts on, push it (`applyImpulse()`). On the
  SPUs `velocity()` is a step old, so setting it from that takes away what gravity did since: a jump
  goes half as high.
- Fast bodies do not pass through others: one that moves more than half its shortest side in a step
  is followed to the first thing it touches. Balls, crates and capsules at up to 120 m/s are tested
  on walls 0.1 m thick. Its turning is not followed: the end of a long body that spins fast can
  still get through something thin. On a landscape a fast body may be in the ground for a step.
- `PhysicsBody::rollingFriction` slows balls and capsules that roll or spin on something, and keeps
  them on gentle slopes; without it they roll on and on. 0.02 suits a hard floor, 0.1 grass.
- Not there: triangle meshes, joints.
- `make -j -C src/physics/tests` tests it on the PC, the SPU jobs included.
