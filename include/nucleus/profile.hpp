/*! \file nucleus/profile.hpp
\brief What profile builds add.

NUCLEUS_PROFILE (<tt>make PROFILE=1</tt>) compiles in what measures and diagnoses the engine: GPU
timestamps (Renderer::gpuMark, Renderer::gpuMs), the frame's PPU times and the stats overlay
(Application), the render and scene counters (RenderStats, SceneStats), the SPU light job's timing
and diagnostics, and Scene::dumpLighting.

Without it the declarations stay (the same headers and layouts for both builds), the measuring code
is left out, and the values keep their defaults: counters 0, times -1 (Application's 0).
*/

#ifndef NUCLEUS_PROFILE_HPP
#define NUCLEUS_PROFILE_HPP

#ifdef NUCLEUS_PROFILE
/*! \brief Runs a statement in NUCLEUS_PROFILE builds only.

\param statement What to run; nothing in other builds.
*/
#define NUCLEUS_STAT(statement) do { statement; } while (0)
#else
#define NUCLEUS_STAT(statement) do { } while (0)
#endif

#endif
