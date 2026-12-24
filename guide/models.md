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
nodes)`, `play()`, `update(dt)`) plays one animation on one instance.

```cpp
SceneNode *nodes[16];	// at least windmill.nodeCount(); keep it while the instance lives
SceneNode *root = windmill.instantiate(scene, nullptr, nodes);
spin.bind(&windmill, nodes);
spin.play(windmill.findAnimation("Spin"));
```
