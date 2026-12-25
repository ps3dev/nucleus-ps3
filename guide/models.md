# Models {#guide_models}

Reference: [Model](@ref nucleus::Model), [ModelOptions](@ref nucleus::ModelOptions), [AnimationPlayer](@ref nucleus::AnimationPlayer).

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
nodes)`, `play()`, `update(dt)`) plays the animations on one instance.

```cpp
SceneNode *nodes[16];	// at least windmill.nodeCount(); keep it while the instance lives
SceneNode *root = windmill.instantiate(scene, nullptr, nodes);
spin.bind(&windmill, nodes);
spin.play(windmill.findAnimation("Spin"));
```

## From one animation to the next

`play(animation, loop, fade)` takes `fade` seconds to take over from what is played now, which goes on
meanwhile. A new fade may begin before the last one has ended. For characters 0.1 to 0.25 seconds
look right: shorter for a jump, longer for coming to rest.

`playMix(walk, run, fade)` plays two loops as one and `setMix()` sets their shares, so a character can
go at any speed between them. Both stay at the same `phase()`, so make them with the same foot touching
the ground at the same share of their length. To keep the feet from sliding, set the playing speed to
the character's speed over the one the mix was made for:

```cpp
const f32 share = clamp((speed - kWalkSpeed) / (kRunSpeed - kWalkSpeed));
player.setMix(share);
// what the feet cover in one round, over how long that takes
const f32 made = (kWalkSpeed * kWalkTime * (1 - share) + kRunSpeed * kRunTime * share) / player.duration();
player.setSpeed(speed / made);
player.update(dt);
if (player.passed(0.0f) || player.passed(0.5f))	// a foot touches down
	audio.play(step);
```

`passed(phase)` tells whether the last update went past a moment of the animation, however long the
frame was. Animations that are mixed or faded should move the same nodes: a node only one of them moves
stays where that one left it.

`samples/lamplighter/source/robot.cpp` does this for a character that stands, walks, runs, jumps, falls
and lands. `make -C src/animation/tests` tests all this on the PC.
