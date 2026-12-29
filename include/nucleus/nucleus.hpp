/*! \file nucleus/nucleus.hpp
\brief The umbrella header: includes every public header, and holds the reference's main page.

\mainpage nucleus documentation

nucleus is a render engine in C++17 for PlayStation 3 homebrew, built on
<a href="https://ps3dev.github.io/PSL1GHT/">PSL1GHT</a>: a scene renderer on the RSX with forward
and deferred lighting (on the SPUs too), shadows, post-processing, particles, models with
animations, rigid body physics and audio. The guide below explains each part,
and the reference is generated from the public headers in <tt>include/nucleus</tt>; the <a href="https://github.com/ps3dev/nucleus-ps3">README</a> covers
building and the samples.

Include <tt>&lt;nucleus/nucleus.hpp&gt;</tt> for everything, or the headers one by one, and link
<tt>-lnucleus</tt> (\ref guide_start lists the libraries it needs). Everything is in the namespace
\ref nucleus.

\section main_start Where to start

 - \ref nucleus::Application "Application": the main loop. Derive from it, override onInit(),
   onUpdate() and onRender(), and call run().
 - \ref nucleus::Scene "Scene": nodes, lights, shadows and rendering;
   \ref nucleus::Camera "Camera" looks at it.
 - \ref nucleus::Mesh "Mesh", \ref nucleus::Primitives "Primitives", \ref nucleus::Model "Model":
   what a node draws.
 - \ref nucleus::Material "Material", \ref nucleus::Texture "Texture",
   \ref nucleus::BuiltinShaders "BuiltinShaders": how it looks.

\section main_guide Guide

How each part works, how to use it and what it costs:

 - \subpage guide_start "Writing a game": a complete small game, its build, the frame and the conventions
 - \subpage guide_renderer "Renderer and input": frames in flight, render targets, GPU timing and faults
 - \subpage guide_resources "Meshes, shaders and textures": formats, the built-in shaders, the constants the scene fills
 - \subpage guide_scene "Scenes and materials": nodes, blending, the sky and what reflects it
 - \subpage guide_lighting "Lighting": the lighting modes, ambient occlusion, shadows, and what each costs
 - \subpage guide_post "Post-processing": bloom, tone mapping, fog and FXAA
 - \subpage guide_decals "Decals": marks and relief on surfaces
 - \subpage guide_particles "Particles": emitters, soft particles and collision
 - \subpage guide_models "Models": converting glTF files, animation
 - \subpage guide_spu "SPU jobs": jobs of your own, synchronizing with the GPU, a second queue
 - \subpage guide_physics "Physics": bodies, ray casts, sleeping, and times on the SPUs and the PPU
 - \subpage guide_terrain "Landscapes": hills from a grid of heights, a ground of four textures, and what they cost
 - \subpage guide_canvas "On-screen display": text, images and bars over the scene, and fonts
 - \subpage guide_audio "Audio": voices, 3D sound, reverb and music

\section main_examples Examples

Short programs, one per topic, in <tt>examples/</tt>:

 - \ref hello_cube.cpp "hello_cube": the smallest scene, a lit cube that turns.
 - \ref input_camera.cpp "input_camera": the gamepad, a fly camera and text on the screen.
 - \ref scene_nodes.cpp "scene_nodes": a hierarchy of nodes, a sun with a planet and its moon.
 - \ref textures.cpp "textures": textures from code and from a PNG, tiling, and a normal map.
 - \ref materials.cpp "materials": opaque, cut-out, glass and glowing surfaces.
 - \ref lights_shadows.cpp "lights_shadows": a sun, a point light and a spot light, with shadows.
 - \ref deferred_lights.cpp "deferred_lights": 100 moving point lights, lit by the SPUs.
 - \ref sky_post.cpp "sky_post": a sky that the scene reflects, tone mapping, bloom and fog.
 - \ref decals.cpp "decals": scorch marks and dents projected onto surfaces.
 - \ref particles.cpp "particles": a fountain of sparks and a column of smoke, simulated on the SPUs.
 - \ref model_animation.cpp "model_animation": a glTF model with its animations, and a skinned one.
 - \ref physics.cpp "physics": crates to knock over, and a ray that finds what the camera looks at.
 - \ref canvas.cpp "canvas": a score, a health bar and a menu over a scene.
 - \ref audio.cpp "audio": a sound that moves around the listener, effects, and music from a file.
 - \ref custom_shader.cpp "custom_shader": a Cg shader of your own, compiled when the program starts.
 - \ref spu_job.cpp "spu_job": an SPU program of your own, run on the job queue.

\section main_topics Topics

 - Input: \ref nucleus::Input "Input", \ref nucleus::FlyCameraController "FlyCameraController",
   \ref nucleus::FollowCamera "FollowCamera".
 - Animation: \ref nucleus::AnimationPlayer "AnimationPlayer".
 - Lights and effects: \ref nucleus::Lighting "Lighting",
   \ref nucleus::LightingMode "LightingMode", \ref nucleus::Decal "Decal",
   \ref nucleus::ParticleSystem "ParticleSystem", \ref nucleus::PostProcess "PostProcess".
 - Physics: \ref nucleus::PhysicsWorld "PhysicsWorld".
 - On the screen: \ref nucleus::Canvas "Canvas", \ref nucleus::Font "Font".
 - Sound: \ref nucleus::Audio "Audio", \ref nucleus::Sound "Sound", \ref nucleus::Music "Music".
 - The GPU below the scene: \ref nucleus::Renderer "Renderer",
   \ref nucleus::ShaderProgram "ShaderProgram".
 - Your own SPU programs: \ref nucleus::SpuJobs "SpuJobs",
   \ref nucleus::BuiltinJobs "BuiltinJobs".
 - Measuring: profile.hpp, \ref nucleus::SceneStats "SceneStats",
   \ref nucleus::RenderStats "RenderStats", \ref nucleus::DebugText "DebugText".

\section main_conventions Conventions

 - No exceptions and no RTTI: calls that can fail return a \ref nucleus::Result "Result".
 - Two-phase lifetime: construct an object, then call its init(), create() or load(); release() or
   the destructor gives its memory back.
 - Objects hold pointers they were given without owning them, unless the documentation says
   otherwise: keep what they point to alive.
 - Memory the GPU reads may be freed only once it is done with it: after
   \ref nucleus::Renderer::finish "Renderer::finish()", or in
   \ref nucleus::Application::onShutdown "Application::onShutdown()".
 - What an SPU job reads or writes must not lie on a PPU thread's stack.
 - Column vectors, right-handed space, +Y up; angles are in radians.
*/

/*! \namespace nucleus
\brief Everything of the engine.
*/

#ifndef NUCLEUS_NUCLEUS_HPP
#define NUCLEUS_NUCLEUS_HPP

#include <nucleus/result.hpp>
#include <nucleus/math.hpp>
#include <nucleus/color.hpp>
#include <nucleus/system.hpp>
#include <nucleus/clock.hpp>
#include <nucleus/input.hpp>
#include <nucleus/renderer.hpp>
#include <nucleus/shader.hpp>
#include <nucleus/builtin_shaders.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/image.hpp>
#include <nucleus/texture.hpp>
#include <nucleus/primitives.hpp>
#include <nucleus/model.hpp>
#include <nucleus/animation.hpp>
#include <nucleus/camera.hpp>
#include <nucleus/fly_camera.hpp>
#include <nucleus/follow_camera.hpp>
#include <nucleus/frustum.hpp>
#include <nucleus/light.hpp>
#include <nucleus/material.hpp>
#include <nucleus/decal.hpp>
#include <nucleus/scene.hpp>
#include <nucleus/height_field.hpp>
#include <nucleus/terrain.hpp>
#include <nucleus/particles.hpp>
#include <nucleus/post_process.hpp>
#include <nucleus/debug_text.hpp>
#include <nucleus/canvas.hpp>
#include <nucleus/spu_jobs.hpp>
#include <nucleus/builtin_jobs.hpp>
#include <nucleus/audio.hpp>
#include <nucleus/physics/character.hpp>
#include <nucleus/physics/physics_world.hpp>
#include <nucleus/application.hpp>

#endif
