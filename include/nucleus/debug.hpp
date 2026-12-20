#ifndef NUCLEUS_DEBUG_HPP
#define NUCLEUS_DEBUG_HPP

// Development builds: NUCLEUS_DEBUG (make DEBUG=1) compiles in what measures and diagnoses the
// engine: GPU timestamps (Renderer::gpuMark / gpuMs), the frame's PPU times and the stats
// overlay (Application), the render and scene counters (RenderStats, SceneStats), the SPU light
// job's timing and diagnostics, and Scene::dumpLighting. Without it the declarations stay (the
// same headers and layouts for both builds), the measuring code is left out, and the values
// keep their defaults: counters 0, times -1 (Application's 0).

#ifdef NUCLEUS_DEBUG
#define NUCLEUS_STAT(statement) do { statement; } while (0)
#else
#define NUCLEUS_STAT(statement) do { } while (0)
#endif

#endif
