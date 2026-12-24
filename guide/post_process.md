# Post-processing {#guide_post}

Reference: [PostProcess](@ref nucleus::PostProcess), [Fog](@ref nucleus::Fog).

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
  full-screen pass through an 8-bit target of its own (4 MB). About 1.8 ms, 19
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
