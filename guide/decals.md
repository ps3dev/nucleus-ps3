# Decals {#guide_decals}

Reference: [Decal](@ref nucleus::Decal).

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
  the depth buffer; single pixels along the edges of objects in front can miss the decal
  (`cleanEdges`, below).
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

On surfaces with holes (fences, grates, leaves) a dark mark can show bright rims, one pixel wide, around
them. `cleanEdges` closes these in the deferred modes, with the normals stored there; `Forward` keeps them:

```cpp
scorch.cleanEdges = true;                  // off by default: takes about 65 % more GPU time
```

It has no effect while an object whose material has a shader of its own reaches into the decal's box.

The shader takes 21 fragment cycles on each pixel the box covers. camera_demo's first five decals (scorch
marks around the sparks, a ring painted over a cube's edge) cost 0.03 ms (field) to 0.11 ms (fence)
of GPU time (`SceneStats::gpuDecalsMs`). Relief takes another 24–25 cycles on those pixels;
two cracks and a patch of dents cost about 0.3 ms in all (row view, `DeferredSpu`). Select + Circle toggles them, `--no-decals`
starts without them, `--no-relief` leaves them flat.
