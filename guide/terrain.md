# Landscapes {#guide_terrain}

Reference: [HeightField](@ref nucleus::HeightField), [Terrain](@ref nucleus::Terrain), [BuiltinShaders](@ref nucleus::BuiltinShaders).

A landscape is a grid of heights. `HeightField` keeps them and answers how high the ground is at a
place, `Terrain` draws them, and `PhysicsBody::ground()` lets bodies roll and rest on them.

```cpp
HeightField field;                               // keep it: the game asks it, the physics reads it
field.create(heights, 257, 257, 1.0f);           // floats, 1 m apart: 256 x 256 m around the origin
Terrain terrain;
terrain.create(field);                           // 64 meshes
terrain.addTo(scene, ground);                    // 64 nodes with that Material

const f32 y = field.height(x, z);                // the ground as it is drawn
const Vector3 up = field.normal(x, z);

world.add(PhysicsBody::ground(field));           // see the physics guide
```

- `loadRaw16()` reads the heights from a file of 16-bit values, as landscape editors export them.
  Pictures with 8 bits would give visible steps.
- Each patch of up to 32 x 32 squares is an ordinary mesh and node, so the scene leaves out what is
  out of view, and lights, shadows, decals and fog treat the ground as any other object. Neighbours
  share the points of their border: there are no gaps, in any lighting mode.
- A mesh takes about 50 bytes of RSX memory a point, 3.3 MB for 257 x 257; the field itself 4 bytes a
  point of main memory. A field has up to 1025 x 1025 points.
- Set `castShadows` to false in the ground's material unless the hills are to shade each other: they
  still receive shadows, and the shadow maps cost less.
- Beside the landscape is nothing. Keep the player on it, for instance with fixed planes that face
  inwards, as crate_game does.

## Ground of four textures {#guide_terrain_ground}

One texture is a plain material with `uvTransform`, which repeats it. `BuiltinShaders` `LitGround` mixes
four, by a weight map that lies once over the whole landscape:

```cpp
BuiltinShaders::load(litGround, BuiltinShaders::Id::LitGround);
Material ground(&litGround);
ground.diffuseMap = &grass;                      // the weight map's red
ground.layerMaps[0] = &rock;                     // green
ground.layerMaps[1] = &sand;                     // blue
ground.layerMaps[2] = &earth;                    // alpha
ground.weightMap = &weights;                     // the four add up to 1 everywhere; clamped wrap modes
ground.uvTransform = Vector4(64, 64, 0, 0);      // the four repeat every 4 m, the weight map does not
ground.specular = Color(0, 0, 0);
```

`LitPointGround` and `LitSpotGround` are its light passes for `Forward` (`Material::lightShader`,
`Material::spotShader`), `LitEnvGround` the one with a sky's reflection (`Material::envShader`).
`examples/terrain.cpp` makes the weights from heights and slopes: rock where it is steep, sand in the hollows.

## What it costs {#guide_terrain_cost}

GPU time a frame of 256 x 256 m of hills with 24 columns, a sun with shadows, a point light and a spot
light, at 960x1080 (profile build):

| View | Triangles | Forward, one texture | Forward, four | Deferred, four | Deferred on the SPUs, four |
|---|---|---|---|---|---|
| on foot, in a valley | 94,000 | 4.9 ms | 7.2 ms | 7.2 ms | 8.3 ms |
| from a hill | 100,000 | 4.6 ms | 6.5 ms | 7.6 ms | 9.2 ms |
| from a corner, nearly all of it | 148,000 | 4.3 ms | 5.6 ms | 7.3 ms | 9.2 ms |
| straight down, all ground | 118,000 | 4.8 ms | 6.5 ms | 7.9 ms | 9.7 ms |

The pixels cost more than the geometry: the view with the most triangles is the cheapest in `Forward`.
Four textures instead of one add 1.3 to 2.3 ms, for five texture reads a pixel. The triangles are
`Forward`'s; the deferred modes draw the ground twice. With few lights `Forward` is the cheapest mode,
and the deferred ones pay off with many.

`samples/crate_game` is a game on such a landscape. It takes 5 ms of the GPU a frame at most.

Not there: levels of detail far away, landscapes larger than one field, caves and overhangs, and
normal maps on the ground.

`make -C src/terrain/tests` tests heights, normals and the patches' borders on the PC.
