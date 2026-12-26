# Lighting {#guide_lighting}

Reference: [Lighting](@ref nucleus::Lighting), [PointLight](@ref nucleus::PointLight), [DirectionalLight](@ref nucleus::DirectionalLight), [LightingMode](@ref nucleus::LightingMode), [Scene](@ref nucleus::Scene).

`Scene::lighting()` holds `ambient` and `ambientGround` (the light from above and from below,
blended by how far a surface faces up in the environment shaders; the others take `ambient`),
one `directional` light and up to `kMaxPointLights` (256) point lights. A point light has a
position, colour, intensity and range, and can follow a node. Its falloff `(1 - (d / range)²)²`
reaches zero at the range.

## Spot lights

A point light with `spotAngle` > 0 is a spot light: it shines along `direction` (turned with its
node), fully inside `spotAngle · (1 - spotSoftness)` of the axis and fading to nothing at
`spotAngle`. Spot lights draw with their own shaders (`Material::spotShader`, the built-in
`LitSpot` family; without one, `lightShader` lights them as point lights), so point lights pay
nothing for the cone. Culling, scissor and depth bounds use a sphere around the cone, smaller
than the light's own for narrow cones. A spot's forward passes shade only inside the cone: it is
drawn into the stencil buffer first, and the stencil cull drops the tiles outside before they
are shaded (`Scene::setSpotMasks`, on by default; for half angles up to 75°). In camera_demo that takes
60–80% off the spots' passes, for the same pixels.

## Lighting modes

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
  2. The light jobs share out its 64x32 tiles, each taking the next two until none is left. They
     cull the lights per tile and row by depth range and tile planes, then light 4 pixels per SIMD
     instruction.
  3. The frame is split: the GPU draws the next frame's G-buffer while the SPUs light this one,
     and never waits for them. Frames reach the screen one frame later.

  The renderer's width must be a multiple of 64. DeferredSpu needs about 27 MB of host memory;
  camera_demo uses a 48 MB host buffer. `setSpuLightsOnGpu(true)` lights the packed G-buffer on
  the GPU, for comparing (debug builds only). The SPUs' light buffer is at most 1/255 from an exact reference.

## Half-resolution lights

`Scene::setHalfResolutionLights(true)`, off by default; camera_demo
`--half-lights`: the light job lights the top left pixel of each 2x2 block and fills in the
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

## Ambient occlusion

Ambient occlusion (`Scene::setAmbientOcclusion(&ao)`, DeferredSpu only, off by default): the SPUs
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

## Shadows

Shadows of the directional light (`Scene::initShadows(renderer, size = 1024, cascades = 3)` first,
then `directional.castShadows`): cascaded shadow maps, in every lighting mode.

- The maps cover the view up to `directional.shadowDistance` (40 by default) and fade out over
  its last tenth. It is split into up to 4 cascades, near ones sharper; `shadowSplit` sets the
  split (0 even, 1 logarithmic, 0.75 by default).
- Over the last fifth of the distance before a split the two cascades' shadows are mixed, so that
  no line runs along with the camera where one takes over from the other. It reads both maps for
  every pixel: 0.6 to 1.2 ms in camera_demo's views. `directional.mixCascades = false` saves that,
  where the line does not show or matters less; the Scene then draws the built-in shaders in versions
  that read one map. It does so by itself with a single cascade and without sun shadows.
- The farther cascades are coarser, up to some 8 pixels a texel where one starts. 4 cascades and a
  `shadowSplit` of 0.5 bring that down to 4 or 5: 4 MB and 0.5 ms more in lamplighter.
- Cascades move in whole texels, so shadow edges keep still while the camera moves. Receivers
  look up the map 1.5 texels along their normal: no acne, and shadows still touch their casters.
- Casters: opaque and alpha-tested objects with `castShadows` (with their holes). Turn it off
  for objects that cannot shadow anything, such as a flat floor.
- Receivers: shaders that declare `shadowMap` (built-in `Lit`, `LitNormalMap` and their skinned
  variants). The shadow darkens the directional light, not ambient or point lights.
- One depth texture with the cascades side by side: 12 MB for 3 at 1024. The RSX keeps it compressed, as it does the
  frame's depth: without that, clearing and filling it took twice as long.

## Spot light shadows

Spot light shadows (`Scene::initSpotShadows(renderer, size = 512, maps = 4)` first, then the
light's `castShadows`; cones up to 80°): one perspective map per spot, up to 8 side by side in
one depth texture (1 MB each at 512). Each frame the shadow-casting spots in view that cover the
most of the screen get the maps; the others light unshadowed. Casters are as above. Receivers:
the built-in `LitSpot` family, and Deferred's light pass (its own shader for shadowed spots).
DeferredSpu draws a shadowed spot as forward passes, as Forward does every spot: 0.15–0.9 ms
each in camera_demo, 1 to 2 ms for a lamp that lights most of the picture, unless the SPUs take
them over (below). Point lights cast no shadows.

### On the SPUs {#guide_lighting_spu_shadows}

`Scene::setSpotShadowsOnSpus(renderer, true)`, after `initSpotShadows()` and `initDeferred()`: in
DeferredSpu the SPUs light with the shadowed spots too. The GPU then draws only their maps, before
the G-buffer, and copies them into main memory (0.18 ms per map of 512); the light job loads the
part of a map that half a tile needs and filters it as the GPU does. Pixels no farther from the lamp
than anything in that part are lit without a lookup: most of them, where little stands in the light.
Objects outside deferred lighting keep their forward passes. It takes 1 MB more RSX memory and 2 MB
of main memory per map of 512.

`samples/lamplighter` turns it on, for four lamps that each light much of the picture. Its bench,
six views:

| Four shadowed lamps | Scene, GPU time | Lights, SPU time |
|---|---|---|
| as forward passes | 12.0–12.7 ms | 10–16 ms |
| on the SPUs | 9.2–10.3 ms | 38–45 ms |
| on the SPUs, half-resolution lights | 9.2–10.3 ms | 19–22 ms |

The GPU times are from before the village got its fourth sun shadow map and mixed cascades; the
scene now takes 10.4–11.7 ms in the two rows on the SPUs.

SPU time is summed over the 5 SPUs, and it is what limits this: once they need longer than the GPU
has other work, the GPU waits for them. In camera_demo (`--spu-spot-shadows`), with 112 point
lights and ambient occlusion beside the four spots, it is worth it only from afar:

| View | GPU time: forward passes | on the SPUs | SPU time: forward passes | on the SPUs |
|---|---|---|---|---|
| field | 8.2 ms | 7.7 ms | 16 ms | 38 ms |
| row | 9.8 ms | 9.5–12.1 ms | 25 ms | 63 ms |
| fence | 10.7 ms | 15.4 ms | 30 ms | 77 ms |
| overview | 8.4 ms | 8.4 ms | 25 ms | 34 ms |
| close | 13.0 ms | 20.3 ms | 39 ms | 98 ms |

(With mixed cascades, which the table under "Measured times" is from before. In the row view the GPU
waits for the SPUs in some frames.)

So turn it on when a few shadowed lamps fill the picture and the SPUs have time, and watch
`SceneStats::spuMs` and `gpuLightsMs` (the GPU's wait): up to about 55 ms of light jobs the GPU did
not wait. Half-resolution lights bring the SPU time down again.

The spots then go through the light buffer, as in Deferred: up to twice full light, and darkened by
ambient occlusion like the other lights. Bright spots come out a little darker than with forward
passes. Where half a tile's part of a map does not fit into local storage (20 KB), rows of the map
are left out: lamplighter's village showed no difference from it.

## Measured times {#guide_lighting_times}

camera_demo `--bench` (debug builds) tours five views with every light on (112 point lights,
4 spot lights), the animation frozen, and runs each lighting mode in each; it prints the GPU
times, writes a screenshot of each and quits. 960x1080, normal maps, shadows (3 cascades of
1024) and spot shadows (4 maps of 512), the sky with its reflections, and fog. GPU time of the
scene per frame, shaders compiled with the rsx-cgc of PSL1GHT 3770b4d; post-processing (bloom,
tone mapping and fog) adds 2.55 ms in every view (the time shown for it is longer when the frame has
time to spare: it then includes the wait for a free back buffer). With ambient occlusion in DeferredSpu (Forward
and Deferred read its white texture) and camera_demo's particles (sparks, colliding with the
scene in DeferredSpu, smoke and mist; their share in the last column, about the same in every
mode):

| View | Forward | Deferred | DeferredSpu | of it particles |
|---|---|---|---|---|
| field (43 lights in view) | 13.3 ms | 8.9 ms | 7.6 ms | 0.9 ms |
| row (the start view) | 16.8 ms | 13.0 ms | 9.1 ms | 1.1 ms |
| fence (low, under the spots) | 17.8 ms | 16.5 ms | 10.2 ms | 1.1 ms |
| overview (from high above) | 11.0 ms | 9.5 ms | 7.5 ms | 0.2 ms |
| close (low over the floor, in the cones) | 23.7 ms | 21.0 ms | 12.1 ms | 0.3 ms |

The figures from here on were measured before the shadow maps were compressed, which takes another
0.2–0.6 ms off all of them. Without the particles (`--no-particles`) the scene took field 13.3 / 8.5 / 7.1, row 16.2 /
12.2 / 8.4, fence 17.2 / 15.8 / 9.6, overview 11.2 / 9.6 / 7.7 and close 24.1 / 21.4 / 12.5 ms.
The decals, with relief in the deferred modes, are in all of these: drawing them takes 0.02 ms
(overview) to 0.6 ms (close).

DeferredSpu holds 60 Hz in every view, post-processing included, and takes 1.7–2.0 ms of CPU time
per frame. In the field view, Deferred is G-buffer 1.1 + lights 4.5 + shading 3.6 ms, and DeferredSpu G-buffer and copy 2.7 (the copy
1.4) + shading 5.3 ms, with the lights on 5 SPUs; shading includes the particles and the
shadow maps (directional 0.8 ms, spots 0.4 ms; compressed 0.4 and 0.2 ms) and, in DeferredSpu, the shadowed
spots' passes.

The four spot lights with their shadows cost this much GPU time, and the shadows (maps, passes and
filtering) this much of it (`--no-spots` and `--no-spot-shadows` leave them out):

| View | Forward | Deferred | DeferredSpu | Shadows alone: Forward | Deferred |
|---|---|---|---|---|---|
| field | 1.5 ms | 2.0 ms | 1.5 ms | 0.6 ms | 1.1 ms |
| row | 1.7 ms | 2.9 ms | 1.7 ms | 0.6 ms | 1.4 ms |
| fence | 2.7 ms | 5.3 ms | 2.7 ms | 0.5 ms | 2.1 ms |
| overview | 1.0 ms | 1.1 ms | 1.0 ms | 0.6 ms | 0.9 ms |
| close | 4.0 ms | 7.6 ms | 4.1 ms | 0.5 ms | 2.8 ms |

In DeferredSpu all of it is the shadows: the SPUs light the spots without one, for no GPU time. Only
in the close view does that keep the SPUs so busy that the GPU waits 5.0 ms for them, more than the
shadowed passes take. Forward's passes are masked to the lights' cones by stencil; without the masks
(`--no-spot-masks`) the spots took it 6.2 ms in the fence view, and the close view's shadowed ones took
DeferredSpu to 17.5 ms, past a 60 Hz frame.
