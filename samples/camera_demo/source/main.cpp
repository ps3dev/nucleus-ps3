// camera_demo — gamepad fly camera in a lit scene.
//   A row of the six primitives, a parent/child "orrery" (sun -> planet -> moon) and a wide
//   field of cubes, lit by a directional light, twelve point lights and four spot lights (one
//   additive pass each, multi-pass forward): three coloured lights circle the row (small unlit
//   spheres show where they are), one sits in the sun, eight hover over the field of cubes, and
//   the spot lights hang over the row, sweeping the floor and the fence, casting shadows
//   (Circle: the directional light with shadows, without, off; the spots' shadows follow).
//   The floor has a checker and the six primitives a grid texture (D-pad right: off/on), lit
//   in the base pass and every point light pass.
//   Transparency: an alpha-tested, double-sided fence behind the row (lit, point lights
//   included), three overlapping tinted glass panes in front of it (alpha blended, sorted back
//   to front) and an additive halo around each orbiting light.
//   Cross cycles the point lights: the twelve and the spots, those and a swarm of 100 small
//   moving lights over the field of cubes (a load for the deferred modes), none.
//   The camera flies freely (FlyCameraController): yaw, pitch and roll about its own axes.
//   D-pad left switches the point lights between forward (a pass per light) and deferred
//   lighting (G-buffer, light buffer); the overlay shows the frame time of both.
//   L3 (click) writes the frame on screen to <dir>nucleus-shot-<n>.png (profile builds), with
//   shadows the shadow map too (nucleus-shot-<n>-shadow.*, Scene::dumpShadows).
//   Select + L3 (click) dumps the light buffers for comparing: the animation freezes, the same frame is
//   rendered deferred, deferred-spu lit by the GPU and deferred-spu lit by the SPUs, and each
//   light buffer goes to <dir>nucleus-<n>-<mode>-light.argb (Scene::dumpLighting; the SPU
//   frame adds its G-buffer and lights). <dir>: the program's first argument, by default
//   /app_home/ (under ps3run the program's own directory).
//   --bench: a fixed benchmark tour for comparing builds (profile builds only, make PROFILE=1;
//   ignored otherwise): every light on, the animation frozen, the camera visits kBenchStops views; at
//   each it runs every lighting mode for kBenchLines perf lines, prints "bench: <view> <mode>
//   gpu <ms>" and writes the frame to <dir>nucleus-bench-<view>-<mode>.png. After the first
//   view (over the field, where the swarm lights most tiles) comes, with --bench-dump, the SPU
//   part of the L3 dump (11 s of writing to the host, where the host connection has hung).
//   Then it quits.
//   --bench-stop <name>: the tour at that view only (field, row, fence, overview, close).
//   --spu-load <n>: with --bench, a stand-in for a game's own SPU work: jobs of half a millisecond
//   on a second queue of n SPUs (1-5) beside the lights'. The tour runs deferred-spu only, and
//   raises the load from 0 in steps of 2.5 ms of SPU time per frame, printing for each how many
//   frames found the last frame's load unfinished ("late": those add none).
//   --boxes: physics beside the lights (PhysicsWorld, on a second queue): 24 crates in front of the
//   row, and 512 boxes and balls in a pit far out of view. With --bench the tour runs
//   deferred-spu only, each view first without physics, then with it (kBoxLines perf lines, while
//   the pit fills), then with the crates drawn too.
//   --box-spus <n>: the SPUs of the physics' queue (1-5, default 1).
//   --dxt: the colour textures (floor, grid, fence) DXT-compressed as they are created.
//   --no-spots: without the spot lights (for comparing with builds before them).
//   --no-spot-shadows: the spot lights without their shadows.
//   --no-cascade-mix: the sun's shadow cascades meet at a line instead of being mixed
//   (DirectionalLight::mixCascades, for comparing).
//   --no-spot-masks: the spots' forward passes over whole objects, not only inside the cone
//   (Scene::setSpotMasks, for comparing).
//   --spot-maps <n>: spot shadow maps (1-8, default 4): with fewer, the spots largest on screen
//   keep their shadows.
//   Audio: a hum at each orbit light, in the sun and under each spot lamp (eight looped 3D
//   voices, synthesized at start; they stop with their lights), mixed on the sixth SPU beside
//   the light jobs' five. --music <path>: streams a WAV or VAG file as music, looped.
//   --no-audio: without sound.
//   Post-processing (PostProcess): the frame is drawn in half floats, tone mapped, with bloom.
//   Select + D-pad right cycles tone mapping + bloom, + FXAA, tone mapping alone, off (straight
//   into the back buffer); Select + D-pad up/down changes the exposure. --no-post: starts off;
//   --no-bloom: with tone mapping alone; --fxaa: with FXAA; --mlaa: with MLAA (on the SPUs).
//   Sky (Scene::setSky): a generated sky cube map with the sun where the directional light comes
//   from, bright enough to bloom; the scene reflects it (Scene::setEnvironment) and takes its
//   ambient light from it (bluish from above, the ground's colour from below). Select + D-pad
//   left toggles all of it (off: the clear colour, flat ambient light); --no-sky starts without it.
//   Fog (PostProcess::setFog) with the sky: from 15 units out the scene fades into the sky along
//   each pixel's view ray; --no-fog leaves it out.
//   Ambient occlusion (Scene::setAmbientOcclusion), in deferred-spu: the SPUs darken the ambient
//   light and reflections where geometry closes in. Select + Triangle toggles it; --no-ao starts
//   without it.
//   Particles (ParticleSystem), simulated on the SPUs: a fountain of sparks between the row and
//   the fence (additive, bright enough to bloom) and a column of smoke beside the row (alpha
//   blended, soft: it fades where it meets the floor), and mist lying on the floor in front of
//   the row (alpha blended, soft). Select + Square toggles them;
//   --no-particles starts without them, --hard-particles draws smoke and mist without the
//   fade, --unlit-particles with Unlit (for measuring the soft shader's cost), --unsorted-particles
//   in the order they lie in memory instead of from far to near. The sparks bounce
//   off the floor (a collision plane) and, in deferred-spu, off whatever the camera sees (the
//   G-buffer copy); --no-collision leaves the latter out.
//   Decals (Scene::addDecal): scorch marks where the sparks land, and a painted ring over the edge
//   of a cube in the field; cracks and dents in the floor, with relief in the deferred modes.
//   Select + Circle toggles them; --no-decals starts without them, --no-relief leaves them flat.
//   --spu-spot-shadows: deferred-spu lights with the shadowed spots on the SPUs too
//   (Scene::setSpotShadowsOnSpus).
//   --half-lights: deferred-spu lights at half resolution (Scene::setHalfResolutionLights).
//
//   Left stick: move / strafe   Right stick: yaw / pitch   L1 / R1: roll   L2 / R2: down / up
//   L3: boost (held), screenshot (click), Select + L3: dump light buffers   R3: reset camera   D-pad left: forward / deferred   D-pad right: textures (with normal maps / without / off)
//   Circle: directional light (shadows / no shadows / off)   Cross: point lights (12 / 112 / off)   D-pad up/down: shininess
//   Select + D-pad right: post-processing (tone mapping + bloom / + FXAA / tone mapping / off)   Select + D-pad up/down: exposure
//   Select + D-pad left: sky (on / off)   Select + Triangle: ambient occlusion (on / off)   Select + Square: particles   Select + Circle: decals
//   Triangle: cycle cull mode   Square: pause animation   Select: stats   Start: quit

#include <malloc.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <initializer_list>
#include <new>

#include <sys/process.h>
#include <sys/systime.h>

#include <nucleus/nucleus.hpp>

#include "load_job.h"	// spu/load.c, linked in with bin2o
#include "load_params.h"
#include "png.hpp"

SYS_PROCESS_PARAM(1001, 0x100000);

namespace {

using namespace nucleus;

const char *cullModeName(CullMode m)
{
	switch (m) {
	case CullMode::None:	return "none";
	case CullMode::Back:	return "back";
	case CullMode::Front:	return "front";
	}
	return "?";
}

enum MeshId {
	MeshCube, MeshPlane, MeshSphere, MeshCylinder, MeshCone, MeshTorus, MeshFloor, MeshMarker, MeshFence, MeshPane,
	MeshCount
};
constexpr u32 kGlassPanes = 3;
const Color kGlassColors[kGlassPanes] = {
	Color(1.0f, 0.3f, 0.25f, 0.4f), Color(0.3f, 1.0f, 0.4f, 0.4f), Color(0.3f, 0.5f, 1.0f, 0.4f),
};

// The three point lights circling the row of shapes.
constexpr u32 kOrbitLights = 3;
const Color kOrbitLightColors[kOrbitLights] = {
	Color(1.0f, 0.25f, 0.2f), Color(0.25f, 1.0f, 0.3f), Color(0.3f, 0.45f, 1.0f),
};
constexpr u32 kSunLight = 3;	// point light index inside the sun
// Lights over the field of cubes, in two rows of four.
constexpr u32 kFieldLights = 8;
constexpr u32 kFirstFieldLight = 4;
const Color kFieldLightColors[kFieldLights] = {
	Color(1.0f, 0.5f, 0.2f), Color(0.2f, 0.8f, 1.0f), Color(1.0f, 0.3f, 0.7f), Color(0.6f, 1.0f, 0.3f),
	Color(0.4f, 0.4f, 1.0f), Color(1.0f, 0.9f, 0.3f), Color(0.3f, 1.0f, 0.8f), Color(1.0f, 0.4f, 0.4f),
};

// The swarm: small lights circling over the field of cubes, on a 10 x 10 grid.
constexpr u32 kSwarmLights = 100;
constexpr u32 kFirstSwarmLight = kFirstFieldLight + kFieldLights;
// Spot lights: four lamps over the row of shapes, sweeping the floor and the fence.
constexpr u32 kSpotLights = 4;
constexpr u32 kFirstSpotLight = kFirstSwarmLight + kSwarmLights;
static_assert(kFirstSpotLight + kSpotLights <= kMaxPointLights, "the scene holds every light");

// A saturated colour around the hue circle, h in [0, 1).
Color hueColor(f32 h)
{
	const f32 r = fabsf(h * 6.0f - 3.0f) - 1.0f, g = 2.0f - fabsf(h * 6.0f - 2.0f), b = 2.0f - fabsf(h * 6.0f - 4.0f);
	const auto clamp01 = [](f32 v) { return v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v; };
	return Color(clamp01(r), clamp01(g), clamp01(b));
}

class CameraDemo : public Application {
public:
	void setDumpDir(const char *dir) { snprintf(dumpDir_, sizeof(dumpDir_), "%s", dir); }
	// --bench measures: a profile build only (the stats it reads stay unset otherwise).
	void setBench()
	{
#ifdef NUCLEUS_PROFILE
		bench_ = true;
#else
		printf("bench: needs a profile build (make PROFILE=1); ignored\n");
#endif
	}
	// The colour textures (floor, grid, fence) DXT-compressed; the normal maps stay A8R8G8B8.
	void setBenchOnly(const char *name) { benchOnly_ = name; }
	void setSpuLoad(u32 spus) { loadSpus_ = std::min(spus, 5u); }
	void setBoxes() { boxes_ = true; }
	void setBoxSpus(u32 spus) { boxSpus_ = spus; }
	void setBenchDump() { benchDump_ = true; }
	void setNoSpots() { noSpots_ = true; }
	void setNoSpotShadows() { noSpotShadows_ = true; }
	void setNoCascadeMix() { noCascadeMix_ = true; }
	void setNoSpotMasks() { scene_.setSpotMasks(false); }
	void setSpuSpotShadows() { spuSpotShadows_ = true; }
	void setHalfResLights() { scene_.setHalfResolutionLights(true); }
	void setSpotMaps(u32 maps) { spotMaps_ = maps; }
	void setSpotShadows(bool on)
	{
		for (u32 i = 0; i < kSpotLights; ++i)
			scene_.lighting().points[kFirstSpotLight + i].castShadows = on;
	}
	void setCompressed() { colorOptions_.compression = TextureCompression::Auto; }
	void setNoAudio() { audioOn_ = false; }
	void setPostMode(u32 mode) { postMode_ = mode; }	// 0: tone mapping + bloom, 1: + FXAA, 2: + MLAA, 3: tone mapping, 4: off
	void setMusic(const char *path) { musicPath_ = path; }
	void setNoSky() { skyOn_ = false; }
	void setNoFog() { fogOn_ = false; }
	void setNoAo() { aoOn_ = false; }
	void setNoParticles() { particlesOn_ = false; }
	void setNoDecals() { decalsOn_ = false; }
	void setNoRelief() { relief_ = false; }
	void setHardParticles() { softParticles_ = false; }
	void setUnlitParticles() { unlitParticles_ = true; }
	void setUnsortedParticles() { sortParticles_ = false; }
	void setNoSceneCollision() { sceneCollision_ = false; }

	// The sparks and the smoke: in the scene while on.
	void applyParticles()
	{
		for (ParticleSystem *ps : { &sparks_, &smoke_, &mist_ }) {
			scene_.removeParticles(ps);
			if (particlesOn_ && ps->valid())
				scene_.addParticles(ps);
			else
				ps->clear();
		}
	}

	void applyDecals()
	{
		for (Decal &d : decals_)
			d.visible = decalsOn_;
		for (Decal &d : reliefDecals_) {
			d.visible = decalsOn_;
			d.relief = relief_ ? 1.0f : 0.0f;
		}
	}

	// Scorch marks under the fountain of sparks and where some land, and a red ring painted across
	// the floor and the top of a cube (its sides stay clean: the angle fade).
	Result initDecals()
	{
		constexpr u32 kSize = 256;
		u32 *pixels = static_cast<u32 *>(malloc(kSize * kSize * sizeof(u32)));
		if (!pixels)
			return Result::ErrOutOfMemory;
		// Dark in the middle, streaks outwards, gone before the border.
		for (u32 y = 0; y < kSize; ++y) {
			for (u32 x = 0; x < kSize; ++x) {
				const f32 u = (static_cast<f32>(x) + 0.5f) / kSize * 2.0f - 1.0f;
				const f32 v = (static_cast<f32>(y) + 0.5f) / kSize * 2.0f - 1.0f;
				const f32 r = sqrtf(u * u + v * v), a = atan2f(v, u);
				const f32 edge = 0.72f + 0.1f * sinf(a * 5.0f + 1.0f) + 0.08f * sinf(a * 13.0f) + 0.05f * sinf(a * 31.0f + 2.0f);
				const f32 t = std::min(std::max((edge - r) / 0.55f, 0.0f), 1.0f);
				const f32 alpha = t * t * (3.0f - 2.0f * t);
				const u32 burnt = static_cast<u32>(4.0f + 45.0f * std::min(r, 1.0f));	// nearly black (the lamps light the floor far past white), brownish outwards
				pixels[y * kSize + x] = static_cast<u32>(alpha * 255.0f + 0.5f) << 24 | burnt << 16 | (burnt * 3 / 4) << 8 |
										burnt / 2;
			}
		}
		Result r = scorchTex_.create(pixels, kSize, kSize);
		for (u32 y = 0; y < kSize && ok(r); ++y) {
			for (u32 x = 0; x < kSize; ++x) {
				const f32 u = static_cast<f32>(x) + 0.5f - kSize * 0.5f, v = static_cast<f32>(y) + 0.5f - kSize * 0.5f;
				const f32 d = fabsf(sqrtf(u * u + v * v) - 100.0f);
				pixels[y * kSize + x] = static_cast<u32>(std::min(std::max(16.0f - d, 0.0f), 1.0f) * 255.0f) << 24 | 0xffffffu;
			}
		}
		if (ok(r))
			r = ringTex_.create(pixels, kSize, kSize);
		free(pixels);
		if (!ok(r))
			return r;
		static const f32 kScorch[kDecals - 1][4] = {	// x, z, size, turn
			{ 0.0f, -1.8f, 2.8f, 0.0f }, { 1.5f, -1.2f, 0.9f, 1.0f }, { -1.3f, -2.4f, 1.1f, 2.5f }, { 0.7f, -0.4f, 0.7f, 4.0f },
		};
		for (u32 i = 0; i < kDecals - 1; ++i) {
			decals_[i].position = Point3(kScorch[i][0], -1.0f, kScorch[i][1]);
			decals_[i].size = Vector3(kScorch[i][2], 0.4f, kScorch[i][2]);
			decals_[i].orientation = Quat::rotationY(kScorch[i][3]);
			decals_[i].texture = &scorchTex_;
		}
		Decal &ring = decals_[kDecals - 1];
		ring.position = Point3(5.6f, -0.5f, 5.6f);	// the cube at (5, 5), its top at y = 0
		ring.size = Vector3(2.4f, 1.6f, 2.4f);
		ring.texture = &ringTex_;
		ring.color = Color(0.9f, 0.08f, 0.05f, 0.9f);
		for (const Decal &d : decals_)
			scene_.addDecal(&d);
		return initReliefDecals();
	}

	// Two cracks in the floor, dark and with relief, and a patch of dents with relief only.
	Result initReliefDecals()
	{
		constexpr s32 kSize = 512;
		constexpr u32 kPixels = kSize * kSize;
		f32 *heights = static_cast<f32 *>(malloc(kPixels * sizeof(f32)));
		u32 *pixels = static_cast<u32 *>(malloc(kPixels * sizeof(u32)));
		Result r = heights && pixels ? Result::Ok : Result::ErrOutOfMemory;
		if (ok(r)) {
			// Grooves wandering outwards from the middle, narrowing, with side branches; all of it
			// inside the border, where the map must be flat. Sloping sides, dark only along the
			// bottom, so that the slopes show the light.
			std::fill(heights, heights + kPixels, 0.0f);
			std::fill(pixels, pixels + kPixels, 0x0c0a08u);
			u32 seed = 7;
			const auto random = [&seed]() {	// -1..1
				seed = seed * 1664525u + 1013904223u;
				return static_cast<f32>(seed >> 16) / 32767.5f - 1.0f;
			};
			const auto crack = [&](f32 x, f32 y, f32 angle, f32 length, f32 width) {
				f32 turn = 0.0f;
				for (f32 t = 0.0f; t < length; t += 1.0f) {
					if (static_cast<s32>(t) % 14 == 0)
						turn = random() * 0.9f;
					x += cosf(angle + turn);
					y += sinf(angle + turn);
					const f32 w = 3.0f + width * (1.0f - t / length);
					const s32 reach = static_cast<s32>(w) + 1;
					const s32 cx = static_cast<s32>(x), cy = static_cast<s32>(y);
					for (s32 py = std::max(cy - reach, 8); py <= std::min(cy + reach, kSize - 9); ++py) {
						for (s32 px = std::max(cx - reach, 8); px <= std::min(cx + reach, kSize - 9); ++px) {
							const f32 dx = static_cast<f32>(px) - x, dy = static_cast<f32>(py) - y;
							const f32 depth = 1.0f - sqrtf(dx * dx + dy * dy) / w;	// 1 at the bottom
							if (depth <= 0.0f)
								continue;
							f32 &h = heights[py * kSize + px];
							h = std::min(h, -depth * w);
							const u32 alpha = static_cast<u32>(std::min(std::max(depth * 2.5f - 1.25f, 0.0f), 1.0f) * 230.0f);
							u32 &pixel = pixels[py * kSize + px];
							pixel = std::max(pixel >> 24, alpha) << 24 | 0x0c0a08u;
						}
					}
				}
			};
			for (u32 i = 0; i < 7; ++i) {
				const f32 a = static_cast<f32>(i) * 0.9f + random() * 0.3f, half = kSize * 0.5f;
				crack(half, half, a, 190.0f + 40.0f * random(), 13.0f);
				const f32 from = 70.0f + 25.0f * random();
				crack(half + cosf(a) * from, half + sinf(a) * from, a + (i % 2 ? 0.8f : -0.8f), 90.0f, 7.0f);
			}
			r = Textures::createNormalMap(crackNormalTex_, heights, kSize, kSize, 1.0f);
			if (ok(r))
				r = crackTex_.create(pixels, kSize, kSize);
		}
		if (ok(r)) {
			// Round dents: bowls with a raised rim.
			static const f32 kDents[6][3] = {	// x, y, radius
				{ 0.35f, 0.38f, 0.17f }, { 0.68f, 0.3f, 0.12f }, { 0.62f, 0.66f, 0.2f },
				{ 0.27f, 0.72f, 0.11f }, { 0.47f, 0.13f, 0.07f }, { 0.85f, 0.52f, 0.07f },
			};
			for (s32 y = 0; y < kSize; ++y) {
				for (s32 x = 0; x < kSize; ++x) {
					f32 h = 0.0f;
					for (const f32 *d : kDents) {
						const f32 dx = static_cast<f32>(x) / kSize - d[0], dy = static_cast<f32>(y) / kSize - d[1];
						const f32 t = (dx * dx + dy * dy) / (d[2] * d[2]);
						if (t < 1.0f)
							h += d[2] * kSize * (1.0f - t) * (1.0f - t) * (1.6f * t - 0.4f);
					}
					heights[y * kSize + x] = h;
				}
			}
			r = Textures::createNormalMap(dentNormalTex_, heights, kSize, kSize, 1.0f);
		}
		free(heights);
		free(pixels);
		if (!ok(r))
			return r;
		static const f32 kPlaces[kReliefDecals][4] = {	// x, z, size, turn
			{ 2.6f, 3.6f, 3.4f, 0.0f }, { 3.6f, -2.0f, 2.4f, 2.0f }, { 1.2f, 7.6f, 2.6f, 0.5f },
		};
		for (u32 i = 0; i < kReliefDecals; ++i) {
			Decal &d = reliefDecals_[i];
			d.position = Point3(kPlaces[i][0], -1.0f, kPlaces[i][1]);
			d.size = Vector3(kPlaces[i][2], 0.4f, kPlaces[i][2]);
			d.orientation = Quat::rotationY(kPlaces[i][3]);
			d.texture = i < 2 ? &crackTex_ : nullptr;
			d.normalMap = i < 2 ? &crackNormalTex_ : &dentNormalTex_;
			scene_.addDecal(&d);
		}
		return Result::Ok;
	}

	Result initParticles()
	{
		Result r = Textures::createParticle(particleTex_, 64, 0.3f);
		// Sparks: tiny, fast, falling back; additive and 4 times as bright as white, so they bloom.
		sparkMat_.shader = &unlit_;
		sparkMat_.diffuse = Color(4.0f, 4.0f, 4.0f, 1.0f);
		sparkMat_.diffuseMap = &particleTex_;
		sparkMat_.blend = BlendMode::Additive;
		sparkMat_.doubleSided = true;
		sparkMat_.castShadows = false;
		if (ok(r))
			r = sparks_.init(renderer(), jobs_, 4096, &sparkMat_);
		ParticleSystem::Emitter &e = sparks_.emitter();
		e.position = Point3(0.0f, -0.95f, -1.8f);
		e.radius = 0.05f;
		e.direction = Vector3(0.0f, 1.0f, 0.0f);
		e.spread = 0.35f;
		e.speedMin = 4.0f;
		e.speedMax = 6.0f;
		e.rate = 1500.0f;
		e.lifeMin = 1.0f;
		e.lifeMax = 1.6f;
		e.drag = 0.3f;
		e.sizeStart = 0.035f;
		e.sizeEnd = 0.015f;
		e.colorStart = Color(1.0f, 0.85f, 0.45f, 1.0f);
		e.colorEnd = Color(1.0f, 0.3f, 0.05f, 0.0f);
		// They bounce: off the floor everywhere, off the shapes and the fence in DeferredSpu.
		e.planes[0] = ParticleSystem::plane(Vector3(0.0f, 1.0f, 0.0f), Point3(0.0f, -1.0f, 0.0f));
		e.planeCount = 1;
		e.bounce = 0.35f;
		e.friction = 0.3f;
		e.collideScene = sceneCollision_;
		// Smoke: slow, rising, growing and fading; alpha blended, grey; soft where it meets the floor.
		smokeMat_ = sparkMat_;
		smokeMat_.shader = unlitParticles_ ? &unlit_ : &unlitSoft_;
		smokeMat_.diffuse = Colors::White;
		smokeMat_.blend = BlendMode::AlphaBlend;
		if (ok(r))
			r = smoke_.init(renderer(), jobs_, 512, &smokeMat_);
		smoke_.setSoftness(softParticles_ ? 0.3f : 0.0f);
		smoke_.setSorted(sortParticles_);
		ParticleSystem::Emitter &m = smoke_.emitter();
		m.position = Point3(6.8f, -1.0f, -0.5f);	// on the floor: soft where it meets it
		m.radius = 0.2f;
		m.direction = Vector3(0.0f, 1.0f, 0.0f);
		m.spread = 0.25f;
		m.speedMin = 0.4f;
		m.speedMax = 0.8f;
		m.rate = 60.0f;
		m.lifeMin = 4.0f;
		m.lifeMax = 6.0f;
		m.gravity = Vector3(0.15f, 0.25f, 0.0f);	// rising, drifting
		m.drag = 0.3f;
		m.sizeStart = 0.25f;
		m.sizeEnd = 0.45f;
		m.colorStart = Color(0.55f, 0.55f, 0.58f, 0.6f);
		m.colorEnd = Color(0.7f, 0.7f, 0.72f, 0.0f);
		// Ground mist: large, faint, nearly still quads lying in the floor in front of the row (in
		// the start view, out of the other bench views or far in them); its
		// lines through the floor show what the soft fade takes away (--hard-particles).
		if (ok(r))
			r = mist_.init(renderer(), jobs_, 256, &smokeMat_);
		mist_.setSoftness(softParticles_ ? 0.3f : 0.0f);
		mist_.setSorted(sortParticles_);
		ParticleSystem::Emitter &g = mist_.emitter();
		g.position = Point3(4.5f, -0.85f, 4.0f);	// out of the fence view, which it filled from close by
		g.radius = 1.2f;
		g.direction = Vector3(1.0f, 0.0f, 0.0f);
		g.spread = 1.0f;
		g.speedMin = 0.05f;
		g.speedMax = 0.15f;
		g.rate = 15.0f;
		g.lifeMin = 6.0f;
		g.lifeMax = 10.0f;
		g.gravity = Vector3(0.0f, 0.0f, 0.0f);
		g.drag = 0.2f;
		g.sizeStart = 0.6f;
		g.sizeEnd = 0.6f;
		g.colorStart = Color(0.8f, 0.82f, 0.86f, 0.22f);
		g.colorEnd = Color(0.8f, 0.82f, 0.86f, 0.0f);
		return r;
	}

	// Ambient occlusion in deferred-spu: within 1.2 units (the shapes are about 1 across); the
	// lamps get half of it (the sky's ambient light alone is too weak to show it).
	void applyAo()
	{
		Scene::AmbientOcclusion ao;
		ao.radius = 1.2f;
		ao.strength = 3.0f;
		ao.direct = 0.5f;
		scene_.setAmbientOcclusion(aoOn_ ? &ao : nullptr);
	}

	// The sky behind the scene, reflected by it, and its ambient light: bluish from above, the
	// ground's colour from below. Off: the clear colour, no reflection, flat ambient light.
	void applySky()
	{
		const bool on = skyOn_ && skyTex_.valid();
		scene_.setSky(on ? &skyTex_ : nullptr);
		scene_.setEnvironment(on && envTex_.valid() ? &envTex_ : nullptr, kReflection);
		Lighting &lighting = scene_.lighting();
		lighting.ambient = on ? Color(0.05f, 0.06f, 0.09f) : Color(0.06f, 0.06f, 0.08f);
		lighting.ambientGround = on ? Color(0.05f, 0.045f, 0.04f) : lighting.ambient;
		// Fog into the sky along each pixel's view ray: the floor's far edge meets the sky
		// behind it in the same colour.
		Fog fog;
		fog.start = 15.0f;
		fog.density = 0.035f;
		fog.cubeMap = &envTex_;
		fog.cubeLod = 1.0f;
		post_.setFog(on && fogOn_ && envTex_.valid() ? &fog : nullptr);
	}

protected:
	Result onInit() override
	{
		renderer().setClearColor(0.08f, 0.08f, 0.12f);

		// Built-in shaders are compiled offline and linked into the library: no compile here.
		Result r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r))
			r = BuiltinShaders::load(unlitSoft_, BuiltinShaders::Id::UnlitSoft);
		if (ok(r))
			r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r))
			r = BuiltinShaders::load(litPoint_, BuiltinShaders::Id::LitPoint);
		if (ok(r))
			r = BuiltinShaders::load(litNormalMap_, BuiltinShaders::Id::LitNormalMap);
		if (ok(r))
			r = BuiltinShaders::load(litPointNormalMap_, BuiltinShaders::Id::LitPointNormalMap);
		if (ok(r))
			r = BuiltinShaders::load(litSpot_, BuiltinShaders::Id::LitSpot);
		if (ok(r))
			r = BuiltinShaders::load(litSpotNormalMap_, BuiltinShaders::Id::LitSpotNormalMap);
		if (ok(r))
			r = BuiltinShaders::load(litEnv_, BuiltinShaders::Id::LitEnv);
		if (ok(r))
			r = BuiltinShaders::load(litEnvNormalMap_, BuiltinShaders::Id::LitEnvNormalMap);
		if (ok(r))
			r = createMeshes();
		if (ok(r))
			r = Textures::createChecker(floorTex_, 256, 8, Color(1.0f, 1.0f, 1.0f), Color(0.6f, 0.6f, 0.62f),
										colorOptions_);
		if (ok(r))
			r = Textures::createGrid(gridTex_, 256, 256, 32, 4, Color(1.0f, 1.0f, 1.0f), Color(0.2f, 0.3f, 0.55f),
									 colorOptions_);
		// Normal maps: grooves along the grid's lines and between the floor's squares.
		if (ok(r))
			r = createGrooves(gridNormalTex_, 256, 32, 4);
		if (ok(r))
			r = createGrooves(floorNormalTex_, 256, 32, 1);
		// Fence: opaque bars around fully transparent cells, cut out by the alpha test.
		if (ok(r))
			r = Textures::createGrid(fenceTex_, 128, 128, 32, 7, Color(0.0f, 0.0f, 0.0f, 0.0f),
									 Color(0.75f, 0.6f, 0.45f, 1.0f), colorOptions_);
		if (ok(r))
			r = scene_.init(512, 512);	// with room for the crates of --boxes
		// The SPU job queue for deferred lighting on the SPUs; without it the scene leaves that
		// mode out.
		if (ok(r) && !ok(jobs_.init()))
			printf("camera_demo: no SPU job queue\n");
		if (ok(r))
			r = scene_.initDeferred(renderer(), jobs_.ready() ? &jobs_ : nullptr);
		if (ok(r))
			r = scene_.initShadows(renderer());
		if (ok(r))
			r = scene_.initSpotShadows(renderer(), 512, spotMaps_);
		if (ok(r) && spuSpotShadows_ && scene_.deferredSpuReady())
			r = scene_.setSpotShadowsOnSpus(renderer(), true);
		if (!ok(r))
			return r;
		// Post-processing: without it the frame goes straight into the back buffer.
		if (ok(post_.init(renderer())))
			applyPostMode();
		else
			printf("camera_demo: no post-processing\n");
		if (audioOn_)
			initAudio();	// without it the demo runs silent
		scene_.lighting().directional.castShadows = true;
		scene_.lighting().directional.shadowDistance = 40.0f;
		scene_.lighting().directional.mixCascades = !noCascadeMix_;

		floorMat_.shader = &lit_;
		floorMat_.diffuse = Color(0.5f, 0.52f, 0.55f);
		floorMat_.specular = Color(0.15f, 0.15f, 0.15f);
		floorMat_.shininess = 16.0f;
		floorMat_.uvTransform = Vector4(20.0f, 20.0f, 0.0f, 0.0f);	// 160 one-unit squares across
		floorMat_.castShadows = false;	// flat and lowest: it would only fill the shadow map
		shapeMat_.shader = &lit_;
		shapeMat_.diffuse = Color(0.85f, 0.85f, 0.85f);
		shapeMat_.specular = Color(0.9f, 0.9f, 0.9f);
		shapeMat_.shininess = shininess_;
		warmMat_.shader = &lit_;
		warmMat_.envShader = &litEnv_;
		warmMat_.diffuse = Color(1.0f, 0.75f, 0.45f);
		coolMat_.shader = &lit_;
		coolMat_.envShader = &litEnv_;
		coolMat_.diffuse = Color(0.55f, 0.75f, 1.0f);
		// Point and spot lights: each lit material draws one additive pass per light that reaches it.
		for (Material *m : { &floorMat_, &shapeMat_, &warmMat_, &coolMat_, &fenceMat_ }) {
			m->lightShader = &litPoint_;
			m->spotShader = &litSpot_;
		}
		fenceMat_.shader = &lit_;
		fenceMat_.envShader = &litEnv_;
		fenceMat_.diffuseMap = &fenceTex_;
		fenceMat_.uvTransform = Vector4(8.0f, 1.25f, 0.0f, 0.0f);	// 32 x 5 cells
		fenceMat_.blend = BlendMode::AlphaTest;
		fenceMat_.doubleSided = true;
		for (u32 i = 0; i < kGlassPanes; ++i) {
			// Unlit: upright panes catch little of the overhead light, and a dark tint would
			// only darken what is behind them.
			glassMat_[i].shader = &unlit_;
			glassMat_[i].diffuse = kGlassColors[i];
			glassMat_[i].blend = BlendMode::AlphaBlend;
			glassMat_[i].doubleSided = true;
		}
		sunMat_.shader = &unlit_;
		sunMat_.diffuse = Color(1.0f, 0.8f, 0.4f);
		sunMat_.castShadows = false;	// it glows
		for (u32 i = 0; i < kOrbitLights; ++i) {
			markerMat_[i].shader = &unlit_;
			markerMat_[i].diffuse = kOrbitLightColors[i];
			markerMat_[i].castShadows = false;
			haloMat_[i].shader = &unlit_;
			haloMat_[i].diffuse = Color(kOrbitLightColors[i].r, kOrbitLightColors[i].g, kOrbitLightColors[i].b, 0.35f);
			haloMat_[i].blend = BlendMode::Additive;
		}

		applyTextures();
		r = buildScene();
		if (!ok(r))
			return r;
		// The sky, its sun where the directional light (set by buildScene) comes from.
		{
			Textures::SkyDesc sky;
			const Vector3 toSun = -normalize(scene_.lighting().directional.direction);
			sky.sunDirection[0] = toSun.getX();
			sky.sunDirection[1] = toSun.getY();
			sky.sunDirection[2] = toSun.getZ();
			if (!ok(Textures::createSky(skyTex_, 256, sky)))
				printf("camera_demo: no sky\n");
			sky.halfFloat = false;	// the reflected copy: 8 bits fetch faster
			if (!ok(Textures::createSky(envTex_, 128, sky)))
				printf("camera_demo: no environment\n");
			applySky();
		}
		if (bench_ && loadSpus_ && !ok(initLoad()))
			printf("camera_demo: no SPU load\n");
		if (boxes_ && !ok(initBoxes()))
			printf("camera_demo: no boxes\n");
		applyAo();
		if (!ok(initDecals()))
			printf("camera_demo: no decals\n");
		applyDecals();
		if (jobs_.ready() && !ok(initParticles()))
			printf("camera_demo: no particles\n");
		applyParticles();
		startHums();

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		// Start above and in front of the row of shapes, looking at it.
		camera_.lookAt(Point3(6.0f, 6.5f, 13.0f), Point3(0.0f, 0.0f, 0.0f));
		fly_.setHome(camera_.position(), camera_.orientation());
		if (bench_) {
			setPointLights(true, true);
			paused_ = true;
			setBenchStop(firstBenchStop());
		}
		return Result::Ok;
	}

	void applyPostMode()
	{
		post_.setEnabled(postMode_ < 4);
		post_.setBloom(postMode_ < 3);
		post_.setFxaa(postMode_ == 1);
		if (postMode_ == 2 && !post_.mlaaReady() && !ok(post_.initMlaa(jobs_)))
			printf("camera_demo: no MLAA\n");
		post_.setMlaa(postMode_ == 2);
	}

	// The point lights: the twelve set up in init, the swarm.
	void setPointLights(bool on, bool swarm)
	{
		pointLightsOn_ = on;
		swarmOn_ = swarm;
		for (u32 i = 0; i < kFirstSwarmLight; ++i)
			scene_.lighting().points[i].enabled = on;
		for (u32 i = 0; i < kSpotLights; ++i)
			scene_.lighting().points[kFirstSpotLight + i].enabled = on && !noSpots_;
		for (u32 i = 0; i < kSwarmLights; ++i)
			scene_.lighting().points[kFirstSwarmLight + i].enabled = swarm;
		for (SceneNode *m : markers_)
			m->setVisible(on);
		// The hums go quiet with their lights.
		for (u32 i = 0; i < kHums; ++i)
			audio_.pause(hums_[i], !on || (i >= kFirstSpotHum && noSpots_));
	}

	// --bench: the views, each in forward, deferred, deferred-spu lit by the GPU, deferred-spu.
	struct BenchStop {
		const char *name;
		Point3 eye, target;
	};
	static constexpr u32 kBenchStops = 5;
	static constexpr u32 kBenchModes = 4;
	static constexpr u32 kBenchLines = 2;	// perf lines per mode (120 frames each), the last counts
	static const BenchStop &benchStop(u32 i)
	{
		static const BenchStop kStops[kBenchStops] = {
			{"field", Point3(13.5f, 7.8f, 11.7f), Point3(7.1f, 6.7f, 4.1f)},		// the swarm over the cubes
			{"row", Point3(6.0f, 6.5f, 13.0f), Point3(0.0f, 0.0f, 0.0f)},		// the start view
			{"fence", Point3(-3.0f, 1.2f, 4.5f), Point3(1.0f, 0.6f, -3.6f)},	// low, at the fence
			{"overview", Point3(0.0f, 32.0f, 30.0f), Point3(0.0f, 0.0f, 8.0f)},	// from high above
			{"close", Point3(2.9f, 1.4f, 1.0f), Point3(1.6f, -1.7f, -8.4f)},	// low, over the floor towards the fence
		};
		return kStops[i];
	}
	// --bench-stop: that view's index, else the first.
	u32 firstBenchStop() const
	{
		for (u32 i = 0; benchOnly_ && i < kBenchStops; ++i)
			if (strcmp(benchStop(i).name, benchOnly_) == 0)
				return i;
		return 0;
	}
	void setBenchStop(u32 stop)
	{
		benchStop_ = stop;
		camera_.lookAt(benchStop(stop).eye, benchStop(stop).target);
		loadStep_ = 0;
		setBoxStep(0);
		setBenchMode(loadMemory_ || world_.valid() ? kBenchModes - 1 : 0);
	}
	void setBenchMode(u32 step)
	{
		scene_.setSpuLightsOnGpu(step == 2);
		scene_.setLightingMode(step == 0 ? LightingMode::Forward
							   : step == 1 || !scene_.deferredSpuReady() ? LightingMode::Deferred
							   : LightingMode::DeferredSpu);
		benchStep_ = step;
		benchLines_ = 0;
	}
	void benchLine(f32 gpuMs, f32 postMs)
	{
		const u32 lines = world_.valid() && boxStep_ == 1 ? kBoxLines : kBenchLines;
		if (!bench_ || benchStep_ >= kBenchModes || ++benchLines_ < lines)
			return;
		printf("bench: %s %s gpu %.2f post %.2f\n", benchStop(benchStop_).name, modeName(), gpuMs, postMs);
		if (loadMemory_ && loadStep_ < kLoadSteps) {	// the same view with more load
			++loadStep_;
			benchLines_ = kBenchLines - 1;
			perfSettle_ = kLoadSettle;
			return;
		}
		if (world_.valid() && boxStep_ < 2) {	// the same view with physics, then with crates
			setBoxStep(boxStep_ + 1);
			benchLines_ = 0;
			perfSettle_ = kLoadSettle;
			return;
		}
		benchShot_ = true;	// onUpdate takes the screenshot (not inside a frame), then benchNext()
	}
	void benchNext()
	{
		char name[64];
		snprintf(name, sizeof(name), "bench-%s-%s", benchStop(benchStop_).name,
				 benchStep_ == 0 ? "forward" : benchStep_ == 1 ? "deferred" : benchStep_ == 2 ? "gpu-lights" : "spu");
		screenshot(name);
		benchShot_ = false;
		if (benchStep_ + 1 < kBenchModes) {
			setBenchMode(benchStep_ + 1);
		} else if (benchStop_ == 0 && benchDump_ && !benchOnly_ && scene_.deferredSpuReady()) {
			benchStep_ = kBenchModes;	// the SPU frame's dump (a reference can be computed from it), then nextBenchStop()
			startDump(kDumpSteps - 1);
		} else {
			nextBenchStop();
		}
	}
	void nextBenchStop()
	{
		if (benchStop_ + 1 < kBenchStops && !benchOnly_) {
			setBenchStop(benchStop_ + 1);
		} else {
			printf("bench: done\n");
			quit();
		}
	}

	// --boxes: the world, its queue beside the lights', the crates' nodes.
	Result initBoxes()
	{
		if (!jobs_.ready())
			return Result::ErrNotInitialized;
		// One SPU: with more, a step queued behind an unfinished one is spread over SPUs that leave
		// for the lights with its jobs in hand, and it waits until the lights are done.
		SpuJobsConfig queue;
		queue.spuCount = boxSpus_;
		Result r = boxQueue_.init(jobs_, queue);
		if (!ok(r))
			return r;
		PhysicsConfig config;
		config.maxPairs = 6144;
		config.jobs = &boxQueue_;
		r = world_.init(config);
		if (!ok(r))
			return r;
		constexpr f32 kFloor = -1.0f, kPitX = 100.0f, kPit = 7.0f;
		world_.add(PhysicsBody::plane(Vector3(0.0f, 1.0f, 0.0f), Point3(0.0f, kFloor, 0.0f)));
		for (u32 i = 0; i < 4; ++i) {
			const f32 side = (i % 2 ? 1.0f : -1.0f) * (kPit + 0.25f);
			PhysicsBody wall = PhysicsBody::box(i < 2 ? Vector3(0.25f, 1.5f, kPit + 0.5f) : Vector3(kPit + 0.5f, 1.5f, 0.25f), 0.0f);
			wall.position = Point3(kPitX + (i < 2 ? side : 0.0f), kFloor + 1.5f, i < 2 ? 0.0f : side);
			world_.add(wall);
		}
		u32 seed = 11, missing = 0;
		auto random = [&seed](f32 from, f32 to) {
			seed = seed * 1664525u + 1013904223u;
			return from + (to - from) * static_cast<f32>(seed >> 8) / 16777216.0f;
		};
		for (u32 i = 0; i < 512; ++i) {
			const f32 a = random(0.25f, 0.45f), b = random(0.25f, 0.45f), c = random(0.25f, 0.45f);
			PhysicsBody body = i % 4 == 0 ? PhysicsBody::sphere(a, 200.0f) : PhysicsBody::box(Vector3(a, b, c), 200.0f);
			body.position = Point3(kPitX - 6.0f + 1.7f * static_cast<f32>(i % 8), kFloor + 1.0f + 1.3f * static_cast<f32>(i / 64),
								   -6.0f + 1.7f * static_cast<f32>(i / 8 % 8));
			body.rotation = Quat(random(-1.0f, 1.0f), random(-1.0f, 1.0f), random(-1.0f, 1.0f), 1.0f);
			missing += world_.add(body) == kNoBody;
		}
		for (u32 i = 0; i < kCrates; ++i) {
			SceneNode *node = scene_.createNode();
			if (!node)
				return Result::ErrOutOfMemory;
			node->setRenderable(&meshes_[MeshCube], &warmMat_);
			node->setScale(0.5f);
			crates_[i] = node;
			PhysicsBody body = PhysicsBody::box(Vector3(0.25f), 100.0f);
			body.position = Point3(0.9f + 0.7f * static_cast<f32>(i % 4) + random(-0.08f, 0.08f),
								   kFloor + 0.3f + 0.8f * static_cast<f32>(i / 8), -2.6f + 0.8f * static_cast<f32>(i / 4 % 2) + random(-0.08f, 0.08f));
			body.rotation = Quat::rotationY(random(-0.5f, 0.5f));
			body.node = node;
			missing += world_.add(body) == kNoBody;
		}
		return missing ? Result::ErrOutOfMemory : Result::Ok;
	}
	void releaseBoxes()
	{
		world_.release();	// waits for its jobs
		boxQueue_.release();
	}
	// 0: without physics, 1: with it, unseen, 2: with the crates drawn.
	void setBoxStep(u32 step)
	{
		boxStep_ = step;
		for (SceneNode *crate : crates_)
			if (crate)
				crate->setVisible(step == 2);
	}

	// --spu-load: the queue beside the lights', and the jobs of the heaviest step.
	Result initLoad()
	{
		SpuJobsConfig config;
		config.spuCount = loadSpus_;
		config.priority = 64;	// below the lights' queue
		Result r = loadQueue_.init(jobs_, config);
		if (ok(r)) r = loadProgram_.init(load_job, load_job_size);
		if (ok(r)) r = loadFence_.init();
		if (!ok(r))
			return r;
		// On the heap: SPU DMA does not reach the demo object, on main()'s stack.
		loadMemory_ = memalign(128, 128 + kLoadJobsMax * sizeof(SpuJob));
		if (!loadMemory_)
			return Result::ErrOutOfMemory;
		loadTicks_ = static_cast<volatile u32 *>(loadMemory_);
		*loadTicks_ = 0;
		SpuJob *jobs = reinterpret_cast<SpuJob *>(static_cast<u8 *>(loadMemory_) + 128);
		for (u32 i = 0; i < kLoadJobsMax; ++i) {
			new (&jobs[i]) SpuJob();
			jobs[i].reset(loadProgram_);
			LoadParams *p = jobs[i].params<LoadParams>();
			if (!p)
				return Result::ErrInvalidArgument;
			p->ticks_ea = reinterpret_cast<uintptr_t>(loadTicks_);
			p->ticks = kLoadJobTicks;
			p->pad = 0;
			loadJobs_[i] = &jobs[i];
		}
		return Result::Ok;
	}
	void releaseLoad()
	{
		if (loadFence_.valid() && !ok(loadFence_.wait(1000000))) {
			printf("camera_demo: the SPU load did not finish\n");
			return;
		}
		loadFence_.release();
		loadQueue_.release();
		loadProgram_.release();
		free(loadMemory_);
		loadMemory_ = nullptr;
	}
	// The frame's load, if the last one finished: a game needs its results by then.
	void submitLoad()
	{
		if (!loadMemory_ || !loadStep_)
			return;
		if (!loadFence_.done()) {
			++perf_.loadLate;
			return;
		}
		perf_.load += static_cast<f32>(*loadTicks_) / 79800.0f;
		*loadTicks_ = 0;
		if (!ok(loadQueue_.submitList(loadJobs_, loadStep_ * kLoadJobsPerStep, loadFence_)))
			loadStep_ = kLoadSteps;	// ends the test
	}

	void onShutdown() override
	{
		releaseLoad();	// before the queue it shares SPUs with
		releaseBoxes();
		post_.release();
		music_.close();
		audio_.release();	// before the scene (its voices follow nodes) and the sounds
		hum_.release();
		scene_.release();
		sparks_.release();	// after the scene, before the job queue
		smoke_.release();
		mist_.release();
		particleTex_.release();
		scorchTex_.release();
		ringTex_.release();
		crackTex_.release();
		crackNormalTex_.release();
		dentNormalTex_.release();
		jobs_.release();	// after the scene: its light jobs run on it
		gridTex_.release();
		gridNormalTex_.release();
		fenceTex_.release();
		floorTex_.release();
		floorNormalTex_.release();
		skyTex_.release();
		envTex_.release();
		for (Mesh &m : meshes_)
			m.release();
		litPointNormalMap_.release();
		litEnvNormalMap_.release();
		litEnv_.release();
		litSpotNormalMap_.release();
		litSpot_.release();
		litNormalMap_.release();
		litPoint_.release();
		lit_.release();
		unlit_.release();
		unlitSoft_.release();
	}

	void onFixedUpdate(f32 dt) override
	{
		if (!boxStep_)
			return;
		world_.step(dt);	// does nothing without init
		const PhysicsStats &p = world_.stats();
		++perf_.steps;
		perf_.physics += p.spuMs;
		perf_.physicsMax = std::max(perf_.physicsMax, p.spuMs);
		perf_.physicsPpu += p.ppuMs;
		perf_.physicsWait += p.waitMs;
		perf_.physicsLate += p.behind > 1 ? 1 : 0;
		perf_.physicsWaitMax = std::max(perf_.physicsWaitMax, p.waitMs);
	}

	void onUpdate(f32 dt) override
	{
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (in.pressed(BtnSquare) && in.held(BtnSelect)) {
			particlesOn_ = !particlesOn_;
			applyParticles();
		} else if (in.pressed(BtnSquare) && dumpStep_ < 0) {
			paused_ = !paused_;
		}
		if (in.pressed(BtnL3) && dumpStep_ < 0) {
			if (in.held(BtnSelect)) {
				if (scene_.deferredSpuReady())
					startDump();
			} else {
				screenshot();
			}
		}
		if (benchShot_)
			benchNext();
		if (dumpStep_ >= 0)
			continueDump();
		if (in.pressed(BtnLeft) && in.held(BtnSelect)) {
			skyOn_ = !skyOn_;
			applySky();
		} else if (in.pressed(BtnLeft) && dumpStep_ < 0) {
			// forward -> deferred -> deferred-spu lit by the GPU (the packed G-buffer, for comparing;
			// profile builds) -> deferred-spu (when available)
			const LightingMode m = scene_.lightingMode();
			if (m == LightingMode::Forward) {
				scene_.setLightingMode(LightingMode::Deferred);
			} else if (m == LightingMode::Deferred && scene_.deferredSpuReady()) {
				scene_.setSpuLightsOnGpu(true);
				scene_.setLightingMode(LightingMode::DeferredSpu);
			} else if (m == LightingMode::DeferredSpu && scene_.spuLightsOnGpu()) {
				scene_.setSpuLightsOnGpu(false);
			} else {
				scene_.setLightingMode(LightingMode::Forward);
			}
		}
		if (in.pressed(BtnRight) && in.held(BtnSelect)) {
			postMode_ = (postMode_ + 1) % 5;
			applyPostMode();
		} else if (in.pressed(BtnRight)) {
			textures_ = (textures_ + 1) % 3;
			applyTextures();
		}
		if (in.pressed(BtnCircle) && in.held(BtnSelect)) {
			decalsOn_ = !decalsOn_;
			applyDecals();
		} else if (in.pressed(BtnCircle)) {
			// directional light with shadows -> without -> off; the spot lights' shadows follow
			DirectionalLight &d = scene_.lighting().directional;
			if (d.enabled && d.castShadows) {
				d.castShadows = false;
			} else if (d.enabled) {
				d.enabled = false;
			} else {
				d.enabled = true;
				d.castShadows = true;
			}
			setSpotShadows(d.castShadows && !noSpotShadows_);
		}
		if (in.pressed(BtnCross)) {
			// the twelve -> with the swarm -> none
			const bool swarm = pointLightsOn_ && !swarmOn_;
			setPointLights(!pointLightsOn_ || swarm, swarm);
		}
		if (in.held(BtnSelect)) {
			if (in.held(BtnUp))
				post_.setExposure(post_.exposure() * (1.0f + 1.0f * dt));
			if (in.held(BtnDown))
				post_.setExposure(post_.exposure() / (1.0f + 1.0f * dt));
		} else {
			if (in.held(BtnUp))
				shininess_ *= 1.0f + 1.5f * dt;
			if (in.held(BtnDown))
				shininess_ /= 1.0f + 1.5f * dt;
		}
		shininess_ = shininess_ < 2.0f ? 2.0f : shininess_ > 256.0f ? 256.0f : shininess_;
		shapeMat_.shininess = shininess_;
		if (in.pressed(BtnTriangle) && in.held(BtnSelect)) {
			aoOn_ = !aoOn_;
			applyAo();
		} else if (in.pressed(BtnTriangle)) {
			const CullMode m = renderer().cullMode();
			renderer().setCullMode(m == CullMode::Back ? CullMode::Front
								   : m == CullMode::Front ? CullMode::None : CullMode::Back);
		}

		if (dumpStep_ < 0 && !bench_)	// the camera holds still while dumping (clicking L3 nudges the stick)
			fly_.update(in, dt, camera_);

		if (!paused_)
			animate(dt);
		// The particles go on while the animation holds still: in the bench by a fixed step, so
		// every run draws the same ones.
		const f32 particleDt = bench_ ? 1.0f / 60.0f : paused_ && dumpStep_ >= 0 ? 0.0f : dt;
		sparks_.update(particleDt);
		smoke_.update(particleDt);
		mist_.update(particleDt);
		audio_.update(camera_);	// does nothing without init
		music_.update(dt);
	}

	// L3 (click): the frame on screen to <dir>nucleus-shot-<n>.png; named: to <dir>nucleus-<name>.png,
	// without the shadow map.
	void screenshot(const char *name = nullptr)
	{
		Renderer &r = renderer();
		const u32 w = r.width(), h = r.height();
		u8 *pixels = static_cast<u8 *>(malloc(w * h * 3));
		if (!pixels || !r.readFrame(pixels)) {
			printf("screenshot: not in this build (make PROFILE=1)\n");
			free(pixels);
			return;
		}
		char path[320];
		if (name)
			snprintf(path, sizeof(path), "%snucleus-%s.png", dumpDir_, name);
		else
			snprintf(path, sizeof(path), "%snucleus-shot-%u.png", dumpDir_, ++shotCount_);
		const u64 start = sysGetSystemTime();
		u32 size = 0;
		u8 *file = png::encode(pixels, w, h, size);
		free(pixels);
		const u64 encoded = sysGetSystemTime();
		const bool written = file && png::writeFile(path, file, size);
		free(file);
		const u64 end = sysGetSystemTime();
		printf("screenshot: %s %s (%s), %u KB, encoded in %u ms, written in %u ms\n", path, written ? "written" : "failed",
			   modeName(), size / 1024, static_cast<u32>((encoded - start) / 1000), static_cast<u32>((end - encoded) / 1000));
		if (name)
			return;
		snprintf(path, sizeof(path), "%snucleus-shot-%u-", dumpDir_, shotCount_);
		const Result s = scene_.dumpShadows(r, path);
		if (s != Result::ErrInvalidArgument)
			printf("screenshot: %sshadow.* %s\n", path, ok(s) ? "written" : resultString(s));
	}

	// The light buffer dump (Select + L3): one step per mode, each kDumpSettle frames after switching
	// (frames in flight drawn in the old mode), the animation frozen meanwhile.
	static constexpr u32 kDumpSteps = 3;
	static constexpr u32 kDumpSettle = 6;

	void setDumpMode(u32 step)
	{
		if (step == 0) {
			scene_.setLightingMode(LightingMode::Deferred);
		} else {
			scene_.setSpuLightsOnGpu(step == 1);
			scene_.setLightingMode(LightingMode::DeferredSpu);
		}
		dumpWait_ = kDumpSettle;
	}

	void startDump(u32 firstStep = 0)
	{
		dumpSavedMode_ = scene_.lightingMode();
		dumpSavedGpu_ = scene_.spuLightsOnGpu();
		dumpSavedPaused_ = paused_;
		paused_ = true;
		dumpStep_ = static_cast<s32>(firstStep);
		++dumpCount_;
		setDumpMode(firstStep);
	}

	void continueDump()
	{
		if (--dumpWait_ > 0)
			return;
		static const char *const kNames[kDumpSteps] = { "deferred", "gpu-lights", "spu" };
		char prefix[320];
		snprintf(prefix, sizeof(prefix), "%snucleus-%u-%s-", dumpDir_, dumpCount_, kNames[dumpStep_]);
		const Result r = scene_.dumpLighting(renderer(), prefix);
		printf("dump: %s* %s\n", prefix, ok(r) ? "written" : resultString(r));
		if (++dumpStep_ < static_cast<s32>(kDumpSteps)) {
			setDumpMode(static_cast<u32>(dumpStep_));
			return;
		}
		scene_.setSpuLightsOnGpu(dumpSavedGpu_);
		scene_.setLightingMode(dumpSavedMode_);
		paused_ = dumpSavedPaused_;
		dumpStep_ = -1;
		if (bench_)
			nextBenchStop();
	}

	// The lighting mode's name, for the overlay's short label and the console log.
	const char *modeName() const
	{
		switch (scene_.lightingMode()) {
		case LightingMode::Forward:
			return "forward";
		case LightingMode::Deferred:
			return "deferred";
		case LightingMode::DeferredSpu:
			return scene_.spuLightsOnGpu() ? "deferred-spu/gpu-lights" : "deferred-spu";
		}
		return "?";
	}

	// Prints the GPU pass times to the console, averaged over kPerfFrames frames of one mode,
	// with the camera's place (the same view gives comparable numbers). After a mode change the
	// first kFramesSettle frames are skipped: their stats are of frames drawn in the old mode.
	void logPerf()
	{
#ifndef NUCLEUS_PROFILE
		return;	// nothing measured
#endif
		static constexpr u32 kPerfFrames = 120;
		static constexpr u32 kFramesSettle = 4;
		const char *mode = modeName();
		if (mode != perfMode_) {
			perfMode_ = mode;
			perf_ = Perf{};
			perfSettle_ = kFramesSettle;
			printf("perf: mode %s\n", mode);
			return;
		}
		if (perfSettle_ > 0) {
			--perfSettle_;
			perf_.load = 0.0f;	// submitLoad() counts these frames too
			perf_.loadLate = 0;
			perf_.steps = 0;	// and onFixedUpdate()
			perf_.physics = perf_.physicsMax = perf_.physicsPpu = perf_.physicsWait = perf_.physicsWaitMax = 0.0f;
			perf_.physicsLate = 0;
			return;
		}
		const SceneStats &st = scene_.stats();
		auto add = [](f32 &sum, f32 v) { sum += v > 0.0f ? v : 0.0f; };
		add(perf_.total, st.gpuTotalMs);
		add(perf_.gbuffer, st.gpuGBufferMs);
		add(perf_.copy, st.gpuCopyMs);
		add(perf_.lights, st.gpuLightsMs);
		add(perf_.shading, st.gpuShadingMs);
		add(perf_.shadow, st.gpuShadowMs);
		add(perf_.spu, st.spuMs);
		add(perf_.spuWait, st.spuWaitMs);
		add(perf_.ao, st.spuAoMs);
		add(perf_.particles, sparks_.spuMs() + smoke_.spuMs() + mist_.spuMs());
		add(perf_.particlesGpu, st.gpuParticlesMs);
		add(perf_.passes, st.gpuLightPassesMs);
		add(perf_.decals, st.gpuDecalsMs);
		add(perf_.gpuFrame, renderer().gpuFrameMs());
		add(perf_.gpuIdle, renderer().gpuIdleMs());
		add(perf_.backBuffer, renderer().gpuBackBufferWaitMs());
		add(perf_.post, post_.gpuMs(renderer()));
		perf_.cpu += cpuMs();
		perf_.frame += frameMs();
		perf_.frameMax = std::max(perf_.frameMax, frameMs());
		if (++perf_.frames < kPerfFrames)
			return;
		const f32 n = static_cast<f32>(perf_.frames);
		const Point3 &pos = camera_.position();
		const Vector3 fwd = camera_.forward();
		printf("perf: %s gpu %.2f = gbuffer %.2f (copy %.2f) + lights %.2f + shading %.2f (shadows %.2f, %u casters, "
			   "%u spot maps, %u casters; light passes %.2f, decals %.3f of %u) | gpu frame %.2f idle %.2f back buffer %.2f"
			   " | post %.2f | cpu %.2f frame %.2f | draws %u lights %u | spu %.2f wait %.2f ao %.2f particles %.2f gpu %.2f (%u, hits %u) tiles %u/%u lights/tile %.1f timeouts %u"
			   " | pos %.1f %.1f %.1f fwd %.2f %.2f %.2f\n",
			   mode, perf_.total / n, perf_.gbuffer / n, perf_.copy / n, perf_.lights / n, perf_.shading / n,
			   perf_.shadow / n, st.shadowCasters, st.spotShadows, st.spotShadowCasters, perf_.passes / n, perf_.decals / n, st.decals,
			   perf_.gpuFrame / n, perf_.gpuIdle / n, perf_.backBuffer / n, perf_.post / n, perf_.cpu / n, perf_.frame / n, st.drawn, st.deferredLights, perf_.spu / n, perf_.spuWait / n, perf_.ao / n,
			   perf_.particles / n, perf_.particlesGpu / n, sparks_.alive() + smoke_.alive() + mist_.alive(),
			   sparks_.sceneHits(), st.spuTilesLit, st.spuTiles, st.spuTilesLit ? static_cast<f32>(st.spuTileLights) / st.spuTilesLit : 0.0f,
			   st.spuTimeouts, static_cast<f32>(pos.getX()),
			   static_cast<f32>(pos.getY()), static_cast<f32>(pos.getZ()), static_cast<f32>(fwd.getX()),
			   static_cast<f32>(fwd.getY()), static_cast<f32>(fwd.getZ()));
		if (audio_.ready())
			printf("perf: audio voices %u underruns %u mix %.0f us (max %.0f) per 5333 us block\n", audioStats_.voicesPlaying,
				   audioStats_.underruns, audioStats_.mixUs, audioStats_.mixMaxUs);
		if (loadMemory_)
			printf("perf: load %.1f ms on %u SPUs: ran %.2f ms per frame, late %u of %u frames; frame %.2f max %.2f, GPU "
				   "waited for the lights %.2f\n",
				   loadStep_ * kLoadJobsPerStep * (kLoadJobTicks / 79800.0f), loadSpus_, perf_.load / n, perf_.loadLate,
				   perf_.frames, perf_.frame / n, perf_.frameMax, perf_.lights / n);
		if (world_.valid()) {
			const f32 steps = perf_.steps ? static_cast<f32>(perf_.steps) : 1.0f;
			const PhysicsStats &p = world_.stats();
			printf("perf: physics %s: %u steps, %u contacts: spu %.2f ms a step (max %.2f), ppu %.2f, of it waiting %.2f (max "
				   "%.2f), %u late, %u asleep, last pairs %.2f contacts %.2f solver %.2f; frame %.2f max %.2f, GPU waited for the lights %.2f\n",
				   boxStep_ == 0 ? "off" : boxStep_ == 1 ? "unseen" : "with crates", perf_.steps, p.contacts, perf_.physics / steps,
				   perf_.physicsMax, perf_.physicsPpu / steps, perf_.physicsWait / steps, perf_.physicsWaitMax, perf_.physicsLate, p.asleep,
				   p.pairsMs, p.contactsMs, p.solveMs,
				   perf_.frame / n, perf_.frameMax, perf_.lights / n);
		}
		const f32 gpuMs = perf_.total / n;
		const f32 postMs = perf_.post / n;
		perf_ = Perf{};
		benchLine(gpuMs, postMs);
	}

	void onRender(f32 alpha) override
	{
		world_.updateNodes(alpha);
		submitLoad();
		scene_.render(renderer(), camera_);
		post_.apply(renderer(), &camera_);	// the overlay below goes on top, untouched
		// The mixer's stats over 120 frames (stats() averages since its last call).
		if (audio_.ready() && ++audioFrames_ >= 120) {
			audioStats_ = audio_.stats();
			audioFrames_ = 0;
		}
		logPerf();

		DebugText &t = debugText();
		const s32 line = t.lineHeight();
		s32 y = 2 * line;
		t.setColor(0.6f, 0.9f, 1.0f);
		y = t.print(0, y, "nucleus camera_demo - fly camera, forward / deferred lights");
		t.setColor(1.0f, 1.0f, 1.0f);
#ifdef NUCLEUS_PROFILE
		const SceneStats &st = scene_.stats();
		y = t.printf(0, y, "nodes %u  candidates %u  culled %u  drawn %u  dropped %u",
					 st.nodes, st.candidates, st.culled, st.drawn, st.dropped);
#endif
		y = t.printf(0, y, "directional %s  point lights %s  shininess %.0f  textures %s",
					 !scene_.lighting().directional.enabled		 ? "off"
					 : scene_.lighting().directional.castShadows ? "on, shadows"
																 : "on",
					 !pointLightsOn_ ? "off"
					 : swarmOn_		 ? (noSpots_ ? "112" : "112 + 4 spots")
									 : (noSpots_ ? "12" : "12 + 4 spots"),
					 shininess_, textures_ == 0 ? "on, normal maps" : textures_ == 1 ? "on" : "off");
#ifdef NUCLEUS_PROFILE
		const bool deferred = scene_.lightingMode() != LightingMode::Forward;
		if (deferred) {
			y = t.printf(0, y, "%s  g-buffer draws %u  lights %u  forward light passes %u",
						 scene_.lightingMode() != LightingMode::DeferredSpu ? "DEFERRED"
						 : scene_.spuLightsOnGpu()							 ? "DEFERRED SPU, lit by the GPU (packed g-buffer)"
																			 : "DEFERRED SPU (lit by the SPUs)",
						 st.gbufferDraws, st.deferredLights, st.lightPasses);
			y = t.printf(0, y, "gpu scene %5.2f ms = g-buffer %5.2f + lights %5.2f + shading %5.2f", st.gpuTotalMs,
						 st.gpuGBufferMs, st.gpuLightsMs, st.gpuShadingMs);
			if (scene_.lightingMode() == LightingMode::DeferredSpu) {
				y = t.printf(0, y, "  g-buffer copy into main memory %5.2f ms (in the g-buffer time); lights: GPU waits",
							 st.gpuCopyMs);
				y = t.printf(0, y, "  spu: %u jobs, tiles %u lit of %u, %.1f lights per lit tile, %.2f ms SPU time, "
							 "%.2f ms waiting%s",
							 st.spuJobs, st.spuTilesLit, st.spuTiles,
							 st.spuTilesLit ? static_cast<f32>(st.spuTileLights) / st.spuTilesLit : 0.0f, st.spuMs,
							 st.spuWaitMs, st.spuTimeouts ? "  TIMEOUTS" : "");
				if (scene_.ambientOcclusion())
					y = t.printf(0, y, "  ambient occlusion: %.2f ms SPU time", st.spuAoMs > 0.0f ? st.spuAoMs : 0.0f);
				else
					y = t.print(0, y, "  ambient occlusion: off");
			}
		} else {
			y = t.printf(0, y, "FORWARD  light passes %u  light draws %u", st.lightPasses, st.lightDraws);
			y = t.printf(0, y, "gpu scene %5.2f ms", st.gpuTotalMs);
		}
		if (particlesOn_ && sparks_.valid())
			y = t.printf(0, y, "particles: %u alive, %.2f ms SPU time, %.2f ms GPU time, %u scene hits%s",
						 sparks_.alive() + smoke_.alive() + mist_.alive(), sparks_.spuMs() + smoke_.spuMs() + mist_.spuMs(),
						 st.gpuParticlesMs > 0.0f ? st.gpuParticlesMs : 0.0f, sparks_.sceneHits(),
						 sparks_.sceneTimeouts() ? "  TIMEOUTS" : "");
		else
			y = t.print(0, y, "particles: off");
		y = t.printf(0, y, "decals: %u drawn, %.2f ms GPU time; %u with relief, over %u objects", st.decals,
					 st.gpuDecalsMs > 0.0f ? st.gpuDecalsMs : 0.0f, st.reliefDecals, st.reliefDraws);
#else
		// The stats and times are measured in profile builds only: just the mode.
		y = t.print(0, y, scene_.lightingMode() == LightingMode::Forward	 ? "FORWARD"
						  : scene_.lightingMode() == LightingMode::Deferred ? "DEFERRED"
																			 : "DEFERRED SPU");
#endif
		const Point3 &pos = camera_.position();
		const Vector3 fwd = camera_.forward();
		const Vector3 up = camera_.up();
		y = t.printf(0, y, "pos (%.1f %.1f %.1f)  fwd (%.2f %.2f %.2f)  up (%.2f %.2f %.2f)",
					 static_cast<f32>(pos.getX()), static_cast<f32>(pos.getY()), static_cast<f32>(pos.getZ()),
					 static_cast<f32>(fwd.getX()), static_cast<f32>(fwd.getY()), static_cast<f32>(fwd.getZ()),
					 static_cast<f32>(up.getX()), static_cast<f32>(up.getY()), static_cast<f32>(up.getZ()));
		y = t.printf(0, y, "speed %.1f  cull %s%s%s", static_cast<f32>(length(fly_.linearVelocity())),
					 cullModeName(renderer().cullMode()), fly_.settings().invertY ? "  [invert Y]" : "",
					 paused_ ? "  [paused]" : "");
		if (post_.ready())
			y = t.printf(0, y, "post: %s  exposure %.2f  %.2f ms  sky %s%s",
						 !post_.enabled() ? "off"
						 : post_.fxaa()	  ? "tone mapping + bloom + fxaa"
						 : post_.mlaa()	  ? "tone mapping + bloom + mlaa"
						 : post_.bloom()  ? "tone mapping + bloom"
										  : "tone mapping",
						 post_.exposure(), post_.enabled() ? post_.gpuMs(renderer()) : 0.0f, scene_.sky() ? "on" : "off",
						 post_.fog() ? ", fog" : "");
		if (audio_.ready())
			y = t.printf(0, y, "audio: %u voices  underruns %u  mix %.0f us (max %.0f) per 5333 us%s", audioStats_.voicesPlaying,
						 audioStats_.underruns, audioStats_.mixUs, audioStats_.mixMaxUs,
						 music_.playing() ? "  music" : "");
		t.setColor(0.7f, 0.7f, 0.7f);
		y = t.print(0, y, "L stick: move  R stick: look  L1/R1: roll  L2/R2: down/up  L3: boost/dump  R3: reset");
		y = t.print(0, y, "O: directional  X: point lights  UP/DOWN: shininess  LEFT: fwd/deferred  RIGHT: textures");
		y = t.print(0, y, "SELECT+RIGHT: post-processing  SELECT+UP/DOWN: exposure  SELECT+LEFT: sky");
		t.print(0, y, "TRI: cull  SQ: pause  START: quit");
	}

private:
	// The mixer, the hum (synthesized) and the music (--music).
	void initAudio()
	{
		Result r = audio_.init();
		if (ok(r))
			r = createHum(hum_);
		if (!ok(r)) {
			printf("camera_demo: no audio (%s)\n", resultString(r));
			audio_.release();
			return;
		}
		if (musicPath_) {
			r = music_.open(audio_, musicPath_);
			if (ok(r))
				r = music_.play(2.0f);
			if (!ok(r))
				printf("camera_demo: music %s: %s\n", musicPath_, resultString(r));
			music_.setVolume(0.6f);
		}
	}

	// One second of a buzzing hum at 22.05 kHz: 100 Hz with odd harmonics, its loudness swelling
	// twice a second; whole periods of both, so it loops without a click.
	static Result createHum(Sound &sound)
	{
		constexpr u32 kRate = 22050;
		s16 *samples = static_cast<s16 *>(malloc(kRate * sizeof(s16)));
		if (!samples)
			return Result::ErrOutOfMemory;
		for (u32 i = 0; i < kRate; ++i) {
			const f32 t = static_cast<f32>(i) / kRate;
			const f32 w = 2.0f * kPi * 100.0f * t;
			const f32 v = sinf(w) + 0.5f * sinf(3.0f * w) + 0.25f * sinf(5.0f * w) + 0.12f * sinf(7.0f * w);
			const f32 swell = 0.75f + 0.25f * sinf(2.0f * kPi * 2.0f * t);
			samples[i] = static_cast<s16>(v * swell * 0.45f * 32767.0f);
		}
		const Result r = sound.loadPcm16(samples, kRate, 1, kRate);
		free(samples);
		return r;
	}

	// The eight hums, looped and positional: the orbit lights' and the sun's follow their nodes,
	// the spots' sit at their lamps. Each at its own pitch, so they tell apart.
	void startHums()
	{
		if (!audio_.ready())
			return;
		for (u32 i = 0; i < kHums; ++i) {
			PlayParams p;
			p.loop = true;
			p.positional = true;
			p.volume = 0.5f;
			p.nearDistance = 1.5f;
			p.farDistance = 30.0f;
			p.farCutoff = 2000;
			p.priority = 100;
			if (i < kOrbitLights) {
				p.node = markers_[i];
				p.pitch = 2.0f + 0.25f * static_cast<f32>(i);
			} else if (i == kOrbitLights) {
				p.node = sun_;
				p.pitch = 0.5f;
				p.nearDistance = 3.0f;
				p.volume = 0.8f;
			} else {
				const u32 s = i - kFirstSpotHum;
				p.position = Vector3((static_cast<f32>(s) - 1.5f) * 3.0f, 5.5f, 1.0f);	// placeLights()
				p.pitch = 1.0f + 0.125f * static_cast<f32>(s);
			}
			hums_[i] = audio_.play(hum_, p);
			if (i >= kFirstSpotHum && noSpots_)
				audio_.pause(hums_[i], true);
		}
	}

	void applyTextures()
	{
		const bool on = textures_ < 2, normalMaps = textures_ == 0;
		floorMat_.diffuseMap = on ? &floorTex_ : nullptr;
		shapeMat_.diffuseMap = on ? &gridTex_ : nullptr;
		for (Material *m : { &floorMat_, &shapeMat_ }) {
			m->shader = normalMaps ? &litNormalMap_ : &lit_;
			m->lightShader = normalMaps ? &litPointNormalMap_ : &litPoint_;
			m->spotShader = normalMaps ? &litSpotNormalMap_ : &litSpot_;
		}
		// The sky's reflection on the shapes, not on the floor: it fills most of the screen up
		// close, and its dull specular would show next to nothing of it (flat ambient light).
		shapeMat_.envShader = normalMaps ? &litEnvNormalMap_ : &litEnv_;
		floorMat_.normalMap = &floorNormalTex_;
		shapeMat_.normalMap = &gridNormalTex_;
	}

	// size x size normal map: flat cells, every spacing pixels a groove lineWidth wide (as
	// Textures::createGrid draws its lines), sloping up to the cells over 3 pixels.
	static Result createGrooves(Texture &texture, u32 size, u32 spacing, u32 lineWidth)
	{
		f32 *heights = static_cast<f32 *>(malloc(size * size * sizeof(f32)));
		if (!heights)
			return Result::ErrOutOfMemory;
		const auto edge = [=](u32 i) {
			// Pixels from the groove: the line covers i % spacing < lineWidth.
			const s32 k = static_cast<s32>(i % spacing);
			const s32 d = std::min(k - static_cast<s32>(lineWidth) + 1, static_cast<s32>(spacing) - k);
			return std::min(std::max(static_cast<f32>(d) / 3.0f, 0.0f), 1.0f);
		};
		for (u32 y = 0; y < size; ++y)
			for (u32 x = 0; x < size; ++x)
				heights[y * size + x] = std::min(edge(x), edge(y));
		const Result r = Textures::createNormalMap(texture, heights, size, size, 2.0f);
		free(heights);
		return r;
	}

	Result createMeshes()
	{
		Result r = Primitives::createCube(meshes_[MeshCube], 1.0f);
		if (ok(r)) r = Primitives::createPlane(meshes_[MeshPlane], 1.2f, 1.2f, 4, 4);
		if (ok(r)) r = Primitives::createSphere(meshes_[MeshSphere], 0.6f, 32, 20);
		if (ok(r)) r = Primitives::createCylinder(meshes_[MeshCylinder], 0.45f, 1.2f, 32);
		if (ok(r)) r = Primitives::createCone(meshes_[MeshCone], 0.55f, 1.2f, 32);
		if (ok(r)) r = Primitives::createTorus(meshes_[MeshTorus], 0.45f, 0.18f, 40, 20);
		// Lights are evaluated per pixel, so the floor needs no tessellation for them.
		if (ok(r)) r = Primitives::createPlane(meshes_[MeshFloor], 160.0f, 160.0f, 16, 16);
		if (ok(r)) r = Primitives::createSphere(meshes_[MeshMarker], 0.12f, 12, 8);
		if (ok(r)) r = Primitives::createPlane(meshes_[MeshFence], 16.0f, 2.5f);
		if (ok(r)) r = Primitives::createPlane(meshes_[MeshPane], 2.4f, 2.0f);
		return r;
	}

	Result buildScene()
	{
		SceneNode *floor = scene_.createNode();
		if (!floor)
			return Result::ErrOutOfMemory;
		floor->setPosition(Vector3(0.0f, -1.0f, 0.0f));
		floor->setRenderable(&meshes_[MeshFloor], &floorMat_);

		// Row of the six primitives, each its bounding radius above the floor: tumbling, their
		// lowest point just touches it (contact for ambient occlusion).
		const MeshId row[6] = { MeshCube, MeshPlane, MeshSphere, MeshCylinder, MeshCone, MeshTorus };
		const f32 radius[6] = { 0.87f, 0.85f, 0.6f, 0.75f, 0.75f, 0.63f };
		for (u32 i = 0; i < 6; ++i) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setPosition(Vector3((static_cast<f32>(i) - 2.5f) * 2.0f, -1.0f + radius[i], 0.0f));
			n->setRenderable(&meshes_[row[i]], &shapeMat_);
			spinners_[i] = n;
		}

		// Fence behind the row, inside the orbit lights' reach; planes face +Y, turned to face +Z.
		SceneNode *fence = scene_.createNode();
		if (!fence)
			return Result::ErrOutOfMemory;
		fence->setPosition(Vector3(0.0f, 0.25f, -3.6f));
		fence->setRotation(Quat::rotationX(degToRad(90.0f)));
		fence->setRenderable(&meshes_[MeshFence], &fenceMat_);

		// Overlapping glass panes in front of the row.
		for (u32 i = 0; i < kGlassPanes; ++i) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setPosition(Vector3((static_cast<f32>(i) - 1.0f) * 1.5f, 0.2f, 4.0f + 0.6f * static_cast<f32>(i)));
			n->setRotation(Quat::rotationY(degToRad(-15.0f + 15.0f * static_cast<f32>(i))) *
						   Quat::rotationX(degToRad(90.0f)));
			n->setRenderable(&meshes_[MeshPane], &glassMat_[i]);
		}

		// Orrery: the moon inherits the planet's orbit, which inherits the sun's spin.
		sun_ = scene_.createNode();
		planet_ = sun_ ? scene_.createNode(sun_) : nullptr;
		moon_ = planet_ ? scene_.createNode(planet_) : nullptr;
		if (!moon_)
			return Result::ErrOutOfMemory;
		sun_->setPosition(Vector3(0.0f, 1.5f, -8.0f));
		sun_->setScale(2.0f);
		sun_->setRenderable(&meshes_[MeshSphere], &sunMat_);	// unlit: it is the light source
		planet_->setPosition(Vector3(2.0f, 0.0f, 0.0f));
		planet_->setScale(0.5f);
		planet_->setRenderable(&meshes_[MeshTorus], &coolMat_);
		moon_->setPosition(Vector3(1.2f, 0.0f, 0.0f));
		moon_->setScale(0.5f);
		moon_->setRenderable(&meshes_[MeshCone], &shapeMat_);

		// Lights. The directional light comes from above, slightly from the front left.
		Lighting &lighting = scene_.lighting();
		lighting.ambient = Color(0.06f, 0.06f, 0.08f);	// applySky() sets it with the sky
		lighting.ambientGround = lighting.ambient;
		lighting.directional.direction = Vector3(0.35f, -1.0f, -0.45f);
		lighting.directional.color = Color(1.0f, 0.95f, 0.85f);
		lighting.directional.intensity = 0.6f;

		// Each orbit light follows a marker node, so moving the node moves the light.
		for (u32 i = 0; i < kOrbitLights; ++i) {
			markers_[i] = scene_.createNode();
			if (!markers_[i])
				return Result::ErrOutOfMemory;
			markers_[i]->setRenderable(&meshes_[MeshMarker], &markerMat_[i]);
			SceneNode *halo = scene_.createNode(markers_[i]);
			if (!halo)
				return Result::ErrOutOfMemory;
			halo->setScale(0.6f);	// sphere radius 0.6 -> 0.36
			halo->setRenderable(&meshes_[MeshSphere], &haloMat_[i]);
			PointLight &p = lighting.points[i];
			p.node = markers_[i];
			p.color = kOrbitLightColors[i];
			p.intensity = 1.5f;
			p.range = 7.0f;
			p.enabled = true;
		}
		PointLight &sunLight = lighting.points[kSunLight];
		sunLight.node = sun_;	// position (0, 0, 0): the sun's centre
		sunLight.color = Color(1.0f, 0.75f, 0.4f);
		sunLight.intensity = 2.0f;
		sunLight.range = 12.0f;
		sunLight.enabled = true;
		for (u32 i = 0; i < kFieldLights; ++i) {
			PointLight &p = lighting.points[kFirstFieldLight + i];
			p.position = Point3((static_cast<f32>(i % 4) - 1.5f) * 28.0f, 2.0f, i < 4 ? -28.0f : 52.0f);
			p.color = kFieldLightColors[i];
			p.intensity = 1.2f;
			p.range = 16.0f;
			p.enabled = true;
		}
		for (u32 i = 0; i < kSwarmLights; ++i) {
			PointLight &p = lighting.points[kFirstSwarmLight + i];
			p.color = hueColor(fmodf(static_cast<f32>(i) * 0.618034f, 1.0f));
			p.intensity = 1.2f;
			p.range = 6.0f;
			p.enabled = false;	// Cross
		}
		for (u32 i = 0; i < kSpotLights; ++i) {
			PointLight &p = lighting.points[kFirstSpotLight + i];
			p.color = i % 2 ? Color(0.8f, 0.9f, 1.0f) : Color(1.0f, 0.85f, 0.6f);
			p.intensity = 2.0f;
			p.range = 12.0f;
			p.spotAngle = degToRad(22.0f);
			p.spotSoftness = 0.3f;
			p.enabled = !noSpots_;
			p.castShadows = !noSpotShadows_;
		}
		placeLights();

		// Wide field of cubes: most are outside the view at any time.
		for (s32 z = 0; z < 12; ++z) {
			for (s32 x = 0; x < 12; ++x) {
				SceneNode *n = scene_.createNode();
				if (!n)
					return Result::ErrOutOfMemory;
				const f32 px = (static_cast<f32>(x) - 5.5f) * 10.0f;
				const f32 pz = (static_cast<f32>(z) - 5.5f) * 10.0f + 20.0f;
				n->setPosition(Vector3(px, -0.5f, pz));
				n->setRotation(Quat::rotationY(static_cast<f32>(x * 7 + z * 13)));
				n->setRenderable(&meshes_[MeshCube], (x + z) % 2 ? &warmMat_ : &coolMat_);
			}
		}
		return Result::Ok;
	}

	void animate(f32 dt)
	{
		time_ += dt;
		for (u32 i = 0; i < 6; ++i)
			spinners_[i]->setRotation(Quat::rotationY(time_ * 0.8f + static_cast<f32>(i)) *
									  Quat::rotationX(time_ * 0.5f));
		sun_->setRotation(Quat::rotationY(time_ * 0.6f));
		planet_->setRotation(Quat::rotationY(time_ * 2.0f));
		moon_->setRotation(Quat::rotationZ(time_ * 3.0f));
		placeLights();
	}

	// The orbit lights circle the row of shapes at different heights and speeds.
	void placeLights()
	{
		for (u32 i = 0; i < kOrbitLights; ++i) {
			const f32 a = time_ * (0.5f + 0.2f * static_cast<f32>(i)) + static_cast<f32>(i) * (2.0f * kPi / 3.0f);
			markers_[i]->setPosition(Vector3(6.5f * cosf(a), 0.6f + 0.5f * static_cast<f32>(i), 2.5f * sinf(a)));
		}
		// Each swarm light circles its grid point over the field, at its own speed and phase.
		for (u32 i = 0; i < kSwarmLights; ++i) {
			const f32 cx = (static_cast<f32>(i % 10) - 4.5f) * 11.0f, cz = (static_cast<f32>(i / 10) - 4.5f) * 11.0f + 20.0f;
			const f32 a = time_ * (0.6f + 0.08f * static_cast<f32>(i % 11)) + static_cast<f32>(i) * 2.4f;
			scene_.lighting().points[kFirstSwarmLight + i].position =
				Point3(cx + 3.0f * cosf(a), 1.2f + 0.6f * sinf(a * 1.7f), cz + 3.0f * sinf(a));
		}
		// The spot lights hang over the row and sweep sideways, down onto the floor and the fence.
		for (u32 i = 0; i < kSpotLights; ++i) {
			PointLight &p = scene_.lighting().points[kFirstSpotLight + i];
			const f32 a = time_ * 0.7f + static_cast<f32>(i) * 1.9f;
			p.position = Point3((static_cast<f32>(i) - 1.5f) * 3.0f, 5.5f, 1.0f);
			p.direction = Vector3(0.45f * sinf(a), -1.0f, -0.4f);
		}
	}

	ShaderProgram unlit_;
	ShaderProgram unlitSoft_;	// the smoke
	ShaderProgram lit_;
	ShaderProgram litPoint_;
	ShaderProgram litNormalMap_;
	ShaderProgram litPointNormalMap_;
	ShaderProgram litSpot_;
	ShaderProgram litSpotNormalMap_;
	ShaderProgram litEnv_;			// with the sky: its reflection and ambient light
	ShaderProgram litEnvNormalMap_;
	Mesh meshes_[MeshCount];
	Texture floorTex_;
	Texture skyTex_;
	Texture envTex_;	// the sky for reflections: 8 bits, 128 x 128
	static constexpr f32 kReflection = 0.15f;
	bool skyOn_ = true;
	bool fogOn_ = true;
	bool aoOn_ = true;
	bool particlesOn_ = true;
	bool softParticles_ = true;
	bool sortParticles_ = true;
	bool unlitParticles_ = false;	// measuring: smoke and mist on Unlit
	bool sceneCollision_ = true;
	Texture particleTex_;
	static constexpr u32 kDecals = 5;
	Decal decals_[kDecals];
	Texture scorchTex_;
	Texture ringTex_;
	static constexpr u32 kReliefDecals = 3;
	Decal reliefDecals_[kReliefDecals];
	Texture crackTex_;
	Texture crackNormalTex_;
	Texture dentNormalTex_;
	bool decalsOn_ = true;
	bool relief_ = true;
	Material sparkMat_;
	Material smokeMat_;
	Texture gridTex_;
	Texture gridNormalTex_;
	Texture floorNormalTex_;
	Texture fenceTex_;
	Material floorMat_;
	Material shapeMat_;
	Material warmMat_;
	Material coolMat_;
	Material sunMat_;
	Material markerMat_[kOrbitLights];
	Material haloMat_[kOrbitLights];
	Material fenceMat_;
	Material glassMat_[kGlassPanes];

	SpuJobs jobs_;	// before scene_ and the particles: destroyed after them
	// --spu-load
	static constexpr u32 kLoadSteps = 16;
	static constexpr u32 kLoadJobsPerStep = 5;
	static constexpr u32 kLoadJobsMax = kLoadSteps * kLoadJobsPerStep;
	static constexpr u32 kLoadJobTicks = 39900;	// 0.5 ms
	static constexpr u32 kLoadSettle = 10;		// frames skipped after a step
	u32 loadSpus_ = 0;	// the load queue's, 0: no load
	u32 loadStep_ = 0;
	SpuJobs loadQueue_;
	SpuProgram loadProgram_;
	SpuFence loadFence_;
	void *loadMemory_ = nullptr;	// the ticks the jobs took (a line of its own), the jobs
	volatile u32 *loadTicks_ = nullptr;
	const SpuJob *loadJobs_[kLoadJobsMax] = {};
	// --boxes
	static constexpr u32 kCrates = 24;
	static constexpr u32 kBoxLines = 4;		// perf lines with physics unseen
	bool boxes_ = false;
	u32 boxStep_ = 2;
	SpuJobs boxQueue_;
	u32 boxSpus_ = 1;
	PhysicsWorld world_;
	SceneNode *crates_[kCrates] = {};
	ParticleSystem sparks_;
	ParticleSystem smoke_;
	ParticleSystem mist_;
	static constexpr u32 kHums = kOrbitLights + 1 + kSpotLights;	// orbit lights, sun, spots
	static constexpr u32 kFirstSpotHum = kOrbitLights + 1;
	Audio audio_;
	Sound hum_;
	Music music_;
	Voice hums_[kHums];
	AudioStats audioStats_;
	u32 audioFrames_ = 0;
	bool audioOn_ = true;
	const char *musicPath_ = nullptr;
	Scene scene_;
	SceneNode *spinners_[6] = {};
	SceneNode *sun_ = nullptr;
	SceneNode *planet_ = nullptr;
	SceneNode *moon_ = nullptr;
	SceneNode *markers_[kOrbitLights] = {};

	Camera camera_;
	FlyCameraController fly_;
	f32 time_ = 0.0f;
	f32 shininess_ = 32.0f;
	struct Perf {
		f32 total = 0, gbuffer = 0, copy = 0, lights = 0, shading = 0, shadow = 0, cpu = 0, frame = 0, spu = 0, spuWait = 0;
		f32 passes = 0, gpuFrame = 0, gpuIdle = 0, backBuffer = 0, post = 0, ao = 0, particles = 0, particlesGpu = 0, decals = 0;
		f32 load = 0, frameMax = 0;
		u32 loadLate = 0;
		f32 physics = 0, physicsMax = 0, physicsPpu = 0, physicsWait = 0, physicsWaitMax = 0;
		u32 physicsLate = 0;			// steps queued behind an unfinished one
		u32 steps = 0;
		u32 frames = 0;
	};
	Perf perf_;
	const char *perfMode_ = nullptr;
	u32 perfSettle_ = 0;
	bool pointLightsOn_ = true;
	bool swarmOn_ = false;
	bool bench_ = false;
	TextureOptions colorOptions_;
	u32 benchStep_ = 0;
	u32 benchLines_ = 0;
	u32 benchStop_ = 0;
	bool benchShot_ = false;
	bool noSpots_ = false;
	const char *benchOnly_ = nullptr;
	bool benchDump_ = false;	// --bench-dump
	bool noSpotShadows_ = false;
	bool noCascadeMix_ = false;
	bool spuSpotShadows_ = false;
	u32 spotMaps_ = 4;
	u32 textures_ = 0;	// 0: with normal maps, 1: without, 2: off
	PostProcess post_;
	u32 postMode_ = 0;	// 0: tone mapping + bloom, 1: + FXAA, 2: + MLAA, 3: tone mapping, 4: off
	bool paused_ = false;
	char dumpDir_[256] = "/app_home/";
	s32 dumpStep_ = -1;	// the dump's step, -1: not dumping
	u32 dumpWait_ = 0;
	u32 shotCount_ = 0;
	u32 dumpCount_ = 0;
	LightingMode dumpSavedMode_ = LightingMode::Forward;
	bool dumpSavedGpu_ = false;
	bool dumpSavedPaused_ = false;
};

} // namespace

int main(int argc, const char **argv)
{
	CameraDemo demo;
	for (int i = 1; i < argc; ++i) {
		if (strcmp(argv[i], "--bench") == 0)
			demo.setBench();
		else if (strcmp(argv[i], "--bench-dump") == 0)
			demo.setBenchDump();
		else if (strcmp(argv[i], "--bench-stop") == 0 && i + 1 < argc)
			demo.setBenchOnly(argv[++i]);
		else if (strcmp(argv[i], "--spu-load") == 0 && i + 1 < argc)
			demo.setSpuLoad(static_cast<u32>(atoi(argv[++i])));
		else if (strcmp(argv[i], "--boxes") == 0)
			demo.setBoxes();
		else if (strcmp(argv[i], "--box-spus") == 0 && i + 1 < argc) {
			const int spus = atoi(argv[++i]);
			demo.setBoxSpus(spus < 1 ? 1 : spus > 5 ? 5 : static_cast<u32>(spus));
		}
		else if (strcmp(argv[i], "--dxt") == 0)
			demo.setCompressed();
		else if (strcmp(argv[i], "--no-spots") == 0)
			demo.setNoSpots();
		else if (strcmp(argv[i], "--no-spot-shadows") == 0)
			demo.setNoSpotShadows();
		else if (strcmp(argv[i], "--no-spot-masks") == 0)
			demo.setNoSpotMasks();
		else if (strcmp(argv[i], "--spot-maps") == 0 && i + 1 < argc)
			demo.setSpotMaps(static_cast<u32>(atoi(argv[++i])));
		else if (strcmp(argv[i], "--no-audio") == 0)
			demo.setNoAudio();
		else if (strcmp(argv[i], "--no-post") == 0)
			demo.setPostMode(4);
		else if (strcmp(argv[i], "--no-bloom") == 0)
			demo.setPostMode(3);
		else if (strcmp(argv[i], "--no-sky") == 0)
			demo.setNoSky();
		else if (strcmp(argv[i], "--no-fog") == 0)
			demo.setNoFog();
		else if (strcmp(argv[i], "--no-ao") == 0)
			demo.setNoAo();
		else if (strcmp(argv[i], "--no-particles") == 0)
			demo.setNoParticles();
		else if (strcmp(argv[i], "--no-decals") == 0)
			demo.setNoDecals();
		else if (strcmp(argv[i], "--no-relief") == 0)
			demo.setNoRelief();
		else if (strcmp(argv[i], "--hard-particles") == 0)
			demo.setHardParticles();
		else if (strcmp(argv[i], "--unlit-particles") == 0)
			demo.setUnlitParticles();
		else if (strcmp(argv[i], "--unsorted-particles") == 0)
			demo.setUnsortedParticles();
		else if (strcmp(argv[i], "--no-collision") == 0)
			demo.setNoSceneCollision();
		else if (strcmp(argv[i], "--spu-spot-shadows") == 0)
			demo.setSpuSpotShadows();
		else if (strcmp(argv[i], "--half-lights") == 0)
			demo.setHalfResLights();
		else if (strcmp(argv[i], "--no-cascade-mix") == 0)
			demo.setNoCascadeMix();
		else if (strcmp(argv[i], "--fxaa") == 0)
			demo.setPostMode(1);
		else if (strcmp(argv[i], "--mlaa") == 0)
			demo.setPostMode(2);
		else if (strcmp(argv[i], "--music") == 0 && i + 1 < argc)
			demo.setMusic(argv[++i]);
		else
			demo.setDumpDir(argv[i]);
	}
	AppConfig config;
	config.renderer.hostBufferSize = 48 * 1024 * 1024;	// room for DeferredSpu's main-memory buffers (2 sets)
	return demo.run(config);
}
