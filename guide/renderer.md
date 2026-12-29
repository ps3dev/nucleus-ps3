# Renderer and input {#guide_renderer}

Reference: [Renderer](@ref nucleus::Renderer), [RendererConfig](@ref nucleus::RendererConfig), [Input](@ref nucleus::Input), [DebugText](@ref nucleus::DebugText).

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
    (`setSceneTarget()`, see [Post-processing](@ref guide_post)). Call `invalidateTextureCache()` before sampling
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
  overlaps work it would otherwise wait for (see [DeferredSpu](@ref guide_lighting)).
- **Back buffer.** The GPU waits for a frame's back buffer to leave the screen before it draws
  into it. With a scene target that is at `setBackBufferTarget()` (post-processing's last
  pass), not at the frame's start: the scene's drawing overlaps the frame on screen, and the
  next frame's first part need not wait for a vblank (it did, and cost DeferredSpu 60 Hz).
- **GPU timing.** `gpuMark(m)` / `gpuMs(from, to)` time parts of the frame the GPU finished
  three frames ago, `gpuFrameMs()` the whole frame, `gpuIdleMs()` how long the GPU waited
  before it (for commands, or without a scene target for the back buffer). With a scene target
  the wait for the back buffer falls into the frame: `gpuFrameMs()` and `PostProcess::gpuMs()`
  leave it out, `gpuBackBufferWaitMs()` returns it (at a steady 60 fps, the time the GPU has
  left over), and `gpuWorkMs(from, to)` is `gpuMs()` without it. Marks 0, 7-9, 16 and 17 belong
  to the renderer, 1-6, 10, 11, 14 and 15 to `Scene`, 12 and 13 to `PostProcess`.
- **GPU faults.** On a graphics exception or a GPU wait over 3 s the renderer logs
  `nucleus: GPU stalled ...` and the application quits instead of hanging. Exception `0x105` is
  the RSX refusing a state. Under ps3run with output to a file, use `stdbuf -oL ps3run ...`.
- `Input`: up to 7 pads, with `held()`, `pressed()`, `released()`, and sticks in [-1, 1] with a
  dead zone. `DebugText`: text in the TV safe area; lines 0 and 1 belong to the stats overlay.

## Several render targets at once

The fragment program must declare a register for every target (targets 1-3 come from
R2-R4; for a program that writes fewer outputs, `rsx-cgc -regcount n` with n = targets + 1),
and the alpha test must be off. Otherwise the RSX faults on the first draw.
