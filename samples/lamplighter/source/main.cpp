// lamplighter — a small third-person game: a robot walks through a village at dusk and lights its
// lamps, and keeps away from the three guards.
//
// All 24 lamps burning wins; the guards put some out again on their rounds. Caught three times loses.
//
//   Left stick: walk, run    Right stick: turn the camera
//   Cross: jump              Square, held by a lamp: light it
//   Triangle: begin anew     Start: quit
//   Select: times on screen (profile builds, make PROFILE=1)
//
// Arguments:
//   --demo: plays one game by itself, prints a "lamplighter:" line every ten seconds, and
//   quits. In profile builds it also writes pictures to <dir>lamplighter-<n>.png.
//   --bench (profile builds): prints the times of six views with every lamp burning and all robots in
//   the square, with the lamps' shadows and without, writes a picture of each and quits
//   --no-lamp-shadows: the four lamps about the square throw none, as the others
//   <a number>: seconds after which the demo ends at the latest
//   <dir>: where to, with a trailing slash (default /app_home/, under ps3run the program's own directory)
//
// village.cpp has the layout, village_view.cpp its meshes, round.cpp the rules, guards.cpp what the
// guards do, paths.cpp how they find their way, pilot.cpp plays for --demo (all of them tested on the
// PC, tests/), robot.cpp the robots' animations,
// content.cpp the textures and sounds, models/make_robot.py makes the robots.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <sys/process.h>
#include <sys/systime.h>

#include <nucleus/nucleus.hpp>

#include "content.hpp"
#include "guard_nmdl.h"
#include "guards.hpp"
#include "pilot.hpp"
#include "player_nmdl.h"
#include "png.hpp"
#include "robot.hpp"
#include "round.hpp"
#include "village.hpp"
#include "village_view.hpp"

SYS_PROCESS_PARAM(1001, 0x100000);

namespace lamplighter {

namespace {

// Groups of bodies.
constexpr u8 kPeople = 1, kCrate = 2;

const Color kLampColor(1.0f, 0.72f, 0.38f);

constexpr u32 kSquareLamps = 4;		// the first ones: spot lights that can throw shadows
constexpr u32 kLampShadows = 4;		// at a time, those largest on the screen: the SPUs draw them

class Lamplighter : public Application {
public:
	void setDemo() { demo_ = true; }
	void setBench() { bench_ = true; }
	void setLampShadows(bool on) { lampShadows_ = on; }
	void setSeconds(u32 seconds) { lastStep_ = seconds * 60; }
	void setDir(const char *dir) { dir_ = dir; }

protected:
	Result onInit() override
	{
		village_.build();
		const struct {
			ShaderProgram *shader;
			BuiltinShaders::Id id;
		} shaders[] = {{&lit_, BuiltinShaders::Id::Lit}, {&litPoint_, BuiltinShaders::Id::LitPoint}, {&unlit_, BuiltinShaders::Id::Unlit},
					   {&litSkinned_, BuiltinShaders::Id::LitSkinned}, {&litPointSkinned_, BuiltinShaders::Id::LitPointSkinned},
					   {&unlitSkinned_, BuiltinShaders::Id::UnlitSkinned}, {&litSpot_, BuiltinShaders::Id::LitSpot},
					   {&litSpotSkinned_, BuiltinShaders::Id::LitSpotSkinned}, {&unlitSoft_, BuiltinShaders::Id::UnlitSoft}};
		Result r = Result::Ok;
		for (const auto &s : shaders)
			if (ok(r)) r = BuiltinShaders::load(*s.shader, s.id);
		if (ok(r)) r = createCobbles(cobbles_);
		if (ok(r)) r = createBlocks(blocks_);
		if (ok(r)) r = createPlaster(plaster_);
		if (ok(r)) r = createTiles(tiles_);
		if (ok(r)) r = createWood(wood_);
		if (ok(r)) r = Primitives::createCube(cube_, 1.0f);
		if (ok(r)) r = scene_.init(512, 512);
		if (ok(r)) r = scene_.initShadows(renderer(), 1024, 4);
		if (ok(r)) r = jobs_.init();
		if (ok(r)) r = scene_.initDeferred(renderer(), &jobs_);
		if (ok(r) && lampShadows_) r = scene_.initSpotShadows(renderer(), 512, kLampShadows);
		if (ok(r)) r = post_.init(renderer());
		if (ok(r)) r = post_.initMlaa(jobs_);	// the edges smoothed on the SPUs
		if (ok(r)) r = font_.loadBuiltin();
		if (ok(r)) r = canvas_.init(renderer());
		if (ok(r)) r = createMaterials();
		if (ok(r)) r = createLight();
		if (ok(r)) r = createBodies();
		if (ok(r)) r = createParticles();
		if (!ok(r))
			return r;
		createSounds();
		r = scene_.setLightingMode(scene_.deferredSpuReady() ? LightingMode::DeferredSpu : LightingMode::Deferred);
		if (ok(r) && scene_.deferredSpuReady() && scene_.spotShadowsReady())
			r = scene_.setSpotShadowsOnSpus(renderer(), true);
		if (!ok(r))
			return r;
		camera_.setPerspective(degToRad(62.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		follow_.settings().ignoredGroups = kPeople | kCrate;
		round_.init(village_, player_, guards_);
		if (demo_)
			pilot_.init(village_);
		begin();
		return Result::Ok;
	}

	void onFixedUpdate(f32 dt) override
	{
		if (bench_) {
			player_.move(Vector3(0.0f), false, dt);
			for (u32 i = 0; i < kGuards; ++i)
				guards_.stand(i, dt);
			world_.step(dt);
			return;
		}
		if (demo_)
			demoStep(dt);
		const Round::Phase before = round_.phase();
		const u64 start = sysGetSystemTime();
		round_.step(controls_, crates_, kCrates, dt);
		mostRulesMs_ = fmaxf(mostRulesMs_, 0.001f * static_cast<f32>(sysGetSystemTime() - start));
		controls_.jump = false;		// once a press, however many steps the frame has
		if (before == Round::Phase::Caught && round_.phase() == Round::Phase::Playing)
			face();
		if (player_.landed() > 2.0f)
			play(landing_, fminf(0.12f * player_.landed(), 1.0f), player_.feet());
		happened(round_.events());
		world_.step(dt);
	}

	void onUpdate(f32 dt) override
	{
#ifdef NUCLEUS_PROFILE
		if (picture_ && !--picture_) {	// of the frame before: one that is being drawn can't be read
			screenshot();
			timed_ = 0;			// the next frames' times count that too
		} else if (++timed_ > 3 && demo_) {
			// What the GPU works on the scene: not its waits for the screen and for the SPUs' lights.
			const f32 gpu = scene_.stats().gpuGBufferMs + scene_.stats().gpuShadingMs;
			mostGpuMs_ = fmaxf(mostGpuMs_, gpu);
			mostCpuMs_ = fmaxf(mostCpuMs_, cpuMs());
			mostSpuMs_ = fmaxf(mostSpuMs_, scene_.stats().spuMs);
			sumGpuMs_ += gpu;
			late_ += dt > 1.5f / 60.0f;
			++frames_;
		}
#endif
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (in.pressed(BtnTriangle))
			begin();
		if (!demo_) {
			controls_.velocity = follow_.onGround(in.leftStick()) * kRunSpeed;
			controls_.jump |= in.pressed(BtnCross);
			controls_.light = in.held(BtnSquare);
		}
		frameTime_ = dt;
		updateLamps(dt);
		for (ParticleSystem *p : {&sparks_, &smoke_})
			p->update(dt);
		const Vector3 velocity = round_.phase() == Round::Phase::Playing ? controls_.velocity : Vector3(0.0f);
		robot_.update(player_, velocity, dt);
		if (robot_.stepped())
			play(step_, 0.12f + 0.25f / kRunSpeed * length(velocity), player_.feet());
		for (u32 i = 0; i < kGuards; ++i) {
			Robot &r = guardRobots_[i];
			r.look(guards_.looking(i));
			r.update(guards_.body(i), guards_.velocity(i), dt);
			if (r.stepped())
				play(step_, guards_.mood(i) == Guards::Mood::Chase ? 0.5f : 0.3f, guards_.body(i).feet(), 0.8f);
			// Yellow eyes on its round, redder the surer it is.
			const f32 red = guards_.mood(i) == Guards::Mood::Chase ? 1.0f : guards_.suspicion(i);
			guardGlow_[i].diffuse = Color(2.2f, 1.5f * (1.0f - red) + 0.1f, 0.25f * (1.0f - red) + 0.05f);
		}
		if (audio_.ready())
			audio_.update(camera_);
	}

	void onRender(f32 alpha) override
	{
		world_.updateNodes(alpha);
		const Point3 feet = Point3(playerNode_->position()) - Vector3(0.0f, player_.centreHeight(), 0.0f);
		if (demo_) {	// behind the robot, slowly
			const f32 turn = remainderf(robot_.heading() + kPi - follow_.yaw(), 2.0f * kPi);
			follow_.turn(turn * (1.0f - expf(-frameTime_ / 0.8f)), 0.0f);
			follow_.update(&world_, feet, frameTime_, camera_);
		} else {
			follow_.update(input(), &world_, feet, frameTime_, camera_);
		}
		robot_.setVisible(follow_.distance() > 0.55f || bench_);
#ifdef NUCLEUS_PROFILE
		if (bench_)
			benchView();
#endif
		scene_.render(renderer(), camera_);
		post_.apply(renderer(), &camera_);
		drawDisplay();
	}

	void onShutdown() override
	{
		audio_.release();	// stops the voices: then the sounds may go
		for (Sound *s : {&step_, &landing_, &alarm_, &caught_, &light_, &puff_, &won_, &lost_})
			s->release();
		guards_.release();
		player_.release();
		world_.release();
		physicsJobs_.release();
		for (ParticleSystem *p : {&sparks_, &smoke_})
			p->release();
		scene_.release();
		jobs_.release();
		post_.release();
		canvas_.release();
		font_.release();
		view_.release();
		guardModel_.release();
		playerModel_.release();
		cube_.release();
		for (Texture *t : {&sprite_, &sky_, &fogSky_, &wood_, &tiles_, &plaster_, &blocks_, &cobbles_})
			t->release();
		for (ShaderProgram *s : {&unlitSoft_, &litSpotSkinned_, &litSpot_, &unlitSkinned_, &litPointSkinned_, &litSkinned_, &unlit_, &litPoint_, &lit_})
			s->release();
	}

private:
	Result createMaterials()
	{
		const Texture *const maps[VillageView::kSurfaces] = {&cobbles_, &blocks_, &plaster_, &tiles_, &wood_, nullptr, nullptr, nullptr};
		const f32 shine[VillageView::kSurfaces] = {0.22f, 0.1f, 0.03f, 0.12f, 0.08f, 0.7f, 0.0f, 0.3f};
		const Material *materials[VillageView::kSurfaces];
		for (u32 i = 0; i < VillageView::kSurfaces; ++i) {
			Material &m = surfaces_[i];
			m.shader = &lit_;
			m.lightShader = &litPoint_;
			m.spotShader = &litSpot_;
			m.diffuseMap = maps[i];
			m.specular = Color(shine[i], shine[i], shine[i]);
			m.shininess = 24.0f;
			materials[i] = &m;
		}
		surfaces_[static_cast<u32>(Surface::Cobbles)].castShadows = false;
		// Beams, doors and window frames lie flat on the walls: most of the triangles, no shadow to see.
		Material &wood = surfaces_[static_cast<u32>(Surface::Wood)];
		crateMaterial_ = wood;
		wood.castShadows = false;
		Material &water = surfaces_[static_cast<u32>(Surface::Water)];
		water.diffuse = Color(0.05f, 0.09f, 0.12f);
		water.shininess = 80.0f;
		Material &window = surfaces_[static_cast<u32>(Surface::Window)];
		window.shader = &unlit_;		// someone is at home
		window.lightShader = window.spotShader = nullptr;
		window.diffuse = Color(0.75f, 0.48f, 0.2f);
		window.castShadows = false;
		Material &iron = surfaces_[static_cast<u32>(Surface::Iron)];
		iron.diffuse = Color(0.07f, 0.07f, 0.08f);
		iron.castShadows = false;	// the lamps' posts: they stand under their own light
		Result r = view_.create(village_, scene_, materials);
		if (!ok(r))
			return r;

		lampOn_.shader = &unlit_;
		lampOn_.diffuse = Color(1.7f, 0.62f, 0.18f);	// beyond 1: it glows
		lampOn_.castShadows = false;
		lampOff_.shader = &lit_;
		lampOff_.lightShader = &litPoint_;
		lampOff_.spotShader = &litSpot_;
		lampOff_.diffuse = Color(0.2f, 0.23f, 0.27f);
		lampOff_.castShadows = false;
		for (u32 i = 0; i < kLamps; ++i) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setPosition(Vector3(village_.lamp(i)) + Vector3(0.0f, kLampHeight, 0.0f));
			n->setScale(Vector3(0.22f, 0.32f, 0.22f));
			n->setRenderable(&cube_, &lampOff_);
			panes_[i] = n;
		}

		ModelOptions options;
		options.shader = &lit_;
		options.lightShader = &litPoint_;
		options.unlitShader = &unlit_;
		options.skinnedShader = &litSkinned_;
		options.skinnedLightShader = &litPointSkinned_;
		options.skinnedUnlitShader = &unlitSkinned_;
		options.spotShader = &litSpot_;
		options.skinnedSpotShader = &litSpotSkinned_;
		r = playerModel_.load(player_nmdl, player_nmdl_size, options);
		if (ok(r)) r = guardModel_.load(guard_nmdl, guard_nmdl_size, options);
		for (Material &m : guardGlow_) {
			m.shader = &unlitSkinned_;
			m.castShadows = false;
		}
		for (u32 i = 0; ok(r) && i < playerModel_.materialCount(); ++i)
			if (playerModel_.material(i).shader == &unlitSkinned_)
				playerModel_.material(i).diffuse = Color(1.8f, 1.8f, 1.8f);		// its eyes
		return r;
	}

	// Dusk: the last light from the west, a blue sky, a haze.
	Result createLight()
	{
		Lighting &lighting = scene_.lighting();
		lighting.ambient = lighting.ambientGround = Color(0.17f, 0.18f, 0.27f);
		DirectionalLight &sun = lighting.directional;
		sun.direction = Vector3(0.72f, -0.42f, -0.5f);
		sun.color = Color(0.42f, 0.27f, 0.24f);
		sun.castShadows = true;
		sun.shadowDistance = 45.0f;
		sun.shadowSplit = 0.5f;
		for (u32 i = 0; i < kLamps; ++i) {
			PointLight &l = lighting.points[i];
			l.position = village_.lamp(i) + Vector3(0.0f, kLampHeight, 0.0f);
			l.color = kLampColor;
			l.range = 7.5f;
			if (i < kSquareLamps && lampShadows_) {	// downwards, so that one map holds all it lights
				l.spotAngle = degToRad(74.0f);	// up to 75 only the pixels in the cone are shaded
				l.spotSoftness = 0.35f;
				l.castShadows = true;
			}
		}
		Textures::SkyDesc sky;
		sky.zenith = Color(0.05f, 0.08f, 0.2f);
		sky.horizon = Color(0.5f, 0.3f, 0.26f);
		sky.ground = Color(0.06f, 0.06f, 0.08f);
		sky.sunDirection[0] = -0.72f;
		sky.sunDirection[1] = 0.06f;
		sky.sunDirection[2] = 0.5f;
		sky.sun = Color(1.0f, 0.55f, 0.3f);
		sky.sunIntensity = 1.5f;
		sky.glow = 0.5f;
		sky.glowFalloff = 5.0f;
		Result r = Textures::createSky(sky_, 128, sky);
		sky.halfFloat = false;
		if (ok(r)) r = Textures::createSky(fogSky_, 32, sky);
		if (!ok(r))
			return r;
		scene_.setSky(&sky_);
		Fog fog;
		fog.start = 8.0f;
		fog.density = 0.012f;
		fog.cubeMap = &fogSky_;
		fog.cubeLod = 2.0f;
		post_.setFog(&fog);
		post_.setBloomIntensity(0.6f);
		return Result::Ok;
	}

	Result createBodies()
	{
		SpuJobsConfig one;
		one.spuCount = 1;	// the lights need the others
		Result r = physicsJobs_.init(jobs_, one);
		if (!ok(r))
			return r;
		PhysicsConfig config;
		config.maxBodies = 256;
		config.maxPairs = 1024;
		config.jobs = &physicsJobs_;
		r = world_.init(config);
		if (!ok(r))
			return r;
		for (u32 i = 0; i < village_.boxCount(); ++i) {
			const Box &b = village_.box(i);
			if (!b.solid)
				continue;
			PhysicsBody body = PhysicsBody::box(b.half, 0.0f);
			body.position = b.centre;
			body.rotation = b.tiltX != 0.0f ? Quat::rotationX(b.tiltX) : Quat::rotationZ(b.tiltZ);
			if (world_.add(body) == kNoBody)
				return Result::ErrOutOfMemory;
		}
		for (u32 i = 0; i < kCrates; ++i) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setScale(2.0f * kCrateHalf);
			n->setRenderable(&cube_, &crateMaterial_);
			PhysicsBody body = PhysicsBody::box(Vector3(kCrateHalf), 15.0f);
			body.position = village_.crate(i);
			body.friction = 0.6f;
			body.groups = kCrate;
			body.node = n;
			crates_[i] = world_.add(body);
			if (crates_[i] == kNoBody)
				return Result::ErrOutOfMemory;
		}
		playerNode_ = scene_.createNode();
		if (!playerNode_)
			return Result::ErrOutOfMemory;
		CharacterConfig who;
		who.radius = 0.3f;
		who.acceleration = 22.0f;	// it is a heavy one
		who.groups = kPeople;
		who.node = playerNode_;
		r = player_.init(world_, who, village_.start());
		if (ok(r)) r = robot_.init(playerModel_, scene_, playerNode_, player_.centreHeight());
		SceneNode *nodes[kGuards] = {};
		for (SceneNode *&n : nodes) {
			n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
		}
		if (ok(r)) r = guards_.init(world_, village_, who, nodes);
		for (u32 i = 0; i < kGuards && ok(r); ++i) {
			r = guardRobots_[i].init(guardModel_, scene_, nodes[i], player_.centreHeight());
			if (ok(r))
				guardRobots_[i].setGlow(&unlitSkinned_, &guardGlow_[i]);
		}
		return r;
	}

	Result createParticles()
	{
		Result r = Textures::createParticle(sprite_, 32);
		if (!ok(r))
			return r;
		sparkMaterial_.shader = &unlit_;
		sparkMaterial_.diffuseMap = &sprite_;
		sparkMaterial_.diffuse = Color(2.0f, 1.3f, 0.6f);
		sparkMaterial_.blend = BlendMode::Additive;
		sparkMaterial_.doubleSided = true;
		smokeMaterial_ = sparkMaterial_;
		smokeMaterial_.shader = &unlitSoft_;
		smokeMaterial_.diffuse = Colors::White;
		smokeMaterial_.blend = BlendMode::AlphaBlend;
		r = sparks_.init(renderer(), jobs_, 512, &sparkMaterial_);
		if (ok(r)) r = smoke_.init(renderer(), jobs_, 256, &smokeMaterial_);
		if (!ok(r))
			return r;
		ParticleSystem::Emitter &s = sparks_.emitter();
		s.rate = 0.0f;		// bursts only
		s.sizeStart = 0.035f;
		s.sizeEnd = 0.01f;
		s.colorStart = Color(1.0f, 0.85f, 0.5f);
		s.colorEnd = Color(1.0f, 0.3f, 0.05f, 0.0f);
		ParticleSystem::Emitter &m = smoke_.emitter();
		m.rate = 0.0f;
		m.gravity = Vector3(0.0f, 0.5f, 0.0f);
		m.drag = 0.6f;
		m.sizeStart = 0.09f;
		m.sizeEnd = 0.4f;
		m.colorStart = Color(0.5f, 0.48f, 0.48f, 0.5f);
		m.colorEnd = Color(0.4f, 0.4f, 0.44f, 0.0f);
		return scene_.addParticles(&sparks_) && scene_.addParticles(&smoke_) ? Result::Ok : Result::ErrOutOfMemory;
	}

	// The game goes on without sound.
	void createSounds()
	{
		Result r = audio_.init();
		if (ok(r)) r = createStep(step_);
		if (ok(r)) r = createLanding(landing_);
		if (ok(r)) r = createAlarm(alarm_);
		if (ok(r)) r = createCaught(caught_);
		if (ok(r)) r = lamplighter::createLight(light_);
		if (ok(r)) r = createPuff(puff_);
		if (ok(r)) r = createWon(won_);
		if (ok(r)) r = createLost(lost_);
		if (!ok(r)) {
			printf("lamplighter: no sound: %s\n", resultString(r));
			audio_.release();
		} else {
			audio_.setReverb(0.15f, 0.5f, 0.5f);
		}
	}

	void play(const Sound &sound, f32 volume, const Point3 &where, f32 pitch = 1.0f)
	{
		if (!audio_.ready())
			return;
		PlayParams p;
		p.volume = volume;
		p.pitch = pitch * random(0.92f, 1.08f);
		p.positional = true;
		p.position = Vector3(where);
		p.nearDistance = 5.0f;
		audio_.play(sound, p);
	}

	void begin()
	{
		round_.begin();
		for (u32 i = 0; i < kCrates; ++i) {
			world_.setTransform(crates_[i], village_.crate(i), Quat::identity());
			world_.setVelocity(crates_[i], Vector3(0.0f));
			world_.setAngularVelocity(crates_[i], Vector3(0.0f));
		}
		face();
		if (bench_) {
			player_.place(Point3(2.4f, 0.0f, 3.6f));
			guards_.put(0, Point3(-3.6f, 0.0f, 3.2f));
			guards_.put(1, Point3(3.8f, 0.0f, -2.6f));
			guards_.put(2, Point3(-2.8f, 0.0f, -3.8f));
		}
	}

	// Everyone was put at their start.
	void face()
	{
		robot_.face(Vector3(0.0f, 0.0f, -1.0f));
		for (u32 i = 0; i < kGuards; ++i)
			guardRobots_[i].face(guards_.looking(i));
		follow_.reset(0.0f);
		controls_ = Round::Controls();
		if (demo_)
			pilot_.begin();
	}

	// Sounds, sparks and smoke for what the last step brought.
	void happened(const Round::Events &e)
	{
		if (e.lit >= 0 || e.out >= 0) {
			const Point3 lamp = village_.lamp(static_cast<u32>(e.lit >= 0 ? e.lit : e.out)) + Vector3(0.0f, kLampHeight, 0.0f);
			ParticleSystem::Source s;
			s.position = lamp + Vector3(0.0f, 0.1f, 0.0f);
			s.radius = 0.12f;
			if (e.lit >= 0) {
				s.spread = 1.0f;
				s.speedMin = 1.0f;
				s.speedMax = 3.2f;
				s.lifeMin = 0.4f;
				s.lifeMax = 1.1f;
				sparks_.burst(70, s);
				play(light_, 0.8f, lamp);
			} else {
				s.speedMin = 0.2f;
				s.speedMax = 0.6f;
				s.lifeMin = 0.8f;
				s.lifeMax = 1.8f;
				smoke_.burst(24, s);
				play(puff_, 0.9f, lamp);
			}
		}
		if (e.noticed >= 0)
			play(alarm_, 1.0f, guards_.body(static_cast<u32>(e.noticed)).feet());
		if (e.caught >= 0)
			play(caught_, 1.0f, player_.feet());
		if (e.ended)
			play(round_.phase() == Round::Phase::Won ? won_ : lost_, 0.9f, player_.feet());
		if (!demo_)
			return;
		if (e.caught >= 0 || e.ended) {
			printf("lamplighter: %s after %.0f s, %u lamps burn, %u tries left\n", !e.ended ? "caught" : round_.phase() == Round::Phase::Won ? "won" : "lost",
				   round_.time(), round_.litCount(), round_.tries());
			picture_ = 40;	// with the banner
		}
	}

	// A lamp takes a moment to burn up, and flickers a little.
	void updateLamps(f32 dt)
	{
		clock_ += dt;
		for (u32 i = 0; i < kLamps; ++i) {
			const bool lit = round_.lit(i) || bench_;
			f32 &level = lampLevel_[i];
			level += ((lit ? 1.0f : 0.0f) - level) * (1.0f - expf(-dt / (lit ? 0.25f : 0.08f)));
			const f32 at = clock_ + 1.7f * static_cast<f32>(i);
			PointLight &l = scene_.lighting().points[i];
			l.intensity = 1.5f * level * (1.0f + 0.05f * sinf(9.0f * at) * sinf(3.7f * at));
			l.enabled = level > 0.01f;
			panes_[i]->setRenderable(&cube_, lit ? &lampOn_ : &lampOff_);
		}
	}

	void drawDisplay()
	{
		Canvas &c = canvas_;
		const Color shade(0.0f, 0.0f, 0.0f, 0.45f), gold(1.0f, 0.8f, 0.35f), red(1.0f, 0.35f, 0.25f);
		const TextStyle left = {Colors::White, TextAlign::Left, 2.0f}, right = {Colors::White, TextAlign::Right, 2.0f};
		const TextStyle middle = {Colors::White, TextAlign::Centre, 2.0f};
		const f32 x = 0.5f * c.width(), y = 0.5f * c.height();
		const Round::Phase phase = round_.phase();

		c.text(font_, c.left(), c.top(), 20.0f, "TRIES", left);
		for (u32 i = 0; i < kTries; ++i) {
			const f32 at = c.left() + 32.0f * static_cast<f32>(i);
			c.rect(at - 2.0f, c.top() + 27.0f, 26.0f, 26.0f, shade);
			c.rect(at, c.top() + 29.0f, 22.0f, 22.0f, i < round_.tries() ? Color(0.45f, 0.95f, 1.0f) : Color(0.25f, 0.25f, 0.28f));
		}
		const u32 now = static_cast<u32>(round_.time()), best = static_cast<u32>(round_.best());
		c.printf(font_, c.right(), c.top(), 40.0f, right, "%u:%02u", now / 60, now % 60);
		if (best)
			c.printf(font_, c.right(), c.top() + 46.0f, 20.0f, right, "BEST %u:%02u", best / 60, best % 60);

		const f32 wide = 320.0f;
		c.printf(font_, x, c.top(), 20.0f, middle, "LAMPS %u / %u", round_.litCount(), kLamps);
		c.rect(x - 0.5f * wide - 3.0f, c.top() + 29.0f, wide + 6.0f, 18.0f, shade);
		c.rect(x - 0.5f * wide, c.top() + 32.0f, wide * static_cast<f32>(round_.litCount()) / static_cast<f32>(kLamps), 12.0f, gold);

		drawMap();

		if (phase == Round::Phase::Playing) {
			f32 most = 0.0f;
			bool chased = false;
			for (u32 i = 0; i < kGuards; ++i) {
				most = fmaxf(most, guards_.suspicion(i));
				chased |= guards_.mood(i) == Guards::Mood::Chase;
			}
			if (chased) {
				c.text(font_, x, c.top() + 56.0f, 28.0f, "RUN!", {red, TextAlign::Centre, 2.0f});
			} else if (most > 0.05f) {	// how sure a guard is
				c.rect(x - 63.0f, c.top() + 60.0f, 126.0f, 14.0f, shade);
				c.rect(x - 60.0f, c.top() + 63.0f, 120.0f * most, 8.0f, Color(1.0f, 0.9f - 0.6f * most, 0.25f));
			}
			if (round_.near() >= 0) {
				if (round_.lighting() > 0.0f) {
					c.rect(x - 63.0f, y + 187.0f, 126.0f, 16.0f, shade);
					c.rect(x - 60.0f, y + 190.0f, 120.0f * round_.lighting(), 10.0f, gold);
				} else {
					c.text(font_, x, y + 182.0f, 26.0f, "SQUARE: light the lamp", middle);
				}
			} else if (round_.litCount() == 0 && round_.time() < 12.0f && !bench_) {
				c.text(font_, x, c.bottom() - 110.0f, 26.0f,
					   "Light all the lamps. Keep away from the guards.\n"
					   "SQUARE, held: light a lamp     X: jump\n"
					   "TRIANGLE: begin anew     START: quit", middle);
			}
		} else {
			const bool over = phase != Round::Phase::Caught, won = phase == Round::Phase::Won;
			c.rect(0.0f, y - 100.0f, c.width(), over ? 170.0f : 110.0f, shade);
			c.text(font_, x, y - 92.0f, 80.0f, won ? "ALL LAMPS BURN!" : over ? "THE NIGHT WINS" : "CAUGHT!", {won ? gold : red, TextAlign::Centre, 4.0f});
			if (over)
				c.text(font_, x, y + 16.0f, 30.0f, "TRIANGLE: play again", middle);
		}
		c.flush();
	}

	// The village from above, north at the top: houses, lamps, the player, and who is after them.
	void drawMap()
	{
		Canvas &c = canvas_;
		constexpr f32 kScale = 3.4f, kSize = 2.0f * kInside * kScale;
		const f32 x = c.right() - 0.5f * kSize, y = c.bottom() - 0.5f * kSize;
		const auto at = [&](const Point3 &p, f32 halfX, f32 halfZ, const Color &color) {
			c.rect(x + kScale * p.getX() - halfX, y + kScale * p.getZ() - halfZ, 2.0f * halfX, 2.0f * halfZ, color);
		};
		c.rect(x - 0.5f * kSize - 3.0f, y - 0.5f * kSize - 3.0f, kSize + 6.0f, kSize + 6.0f, Color(0.02f, 0.02f, 0.05f, 0.6f));
		at(Point3(17.0f, 0.0f, -2.0f), 5.0f * kScale, 8.0f * kScale, Color(0.3f, 0.3f, 0.36f, 0.6f));
		for (u32 i = 0; i < village_.boxCount(); ++i) {
			const Box &b = village_.box(i);
			if (b.surface == Surface::Plaster)
				at(b.centre, kScale * b.half.getX(), kScale * b.half.getZ(), Color(0.45f, 0.38f, 0.36f, 0.8f));
		}
		for (u32 i = 0; i < kLamps; ++i) {
			const bool lit = round_.lit(i);
			at(village_.lamp(i), lit ? 3.0f : 2.5f, lit ? 3.0f : 2.5f, lit ? Color(1.0f, 0.8f, 0.35f) : Color(0.5f, 0.55f, 0.7f));
		}
		for (u32 i = 0; i < kGuards; ++i)
			if (guards_.mood(i) != Guards::Mood::Patrol)
				at(guards_.body(i).feet(), 3.5f, 3.5f, Color(1.0f, 0.25f, 0.2f));
		at(player_.feet(), 4.5f, 4.5f, Color(0.0f, 0.0f, 0.0f, 0.8f));
		at(player_.feet(), 3.5f, 3.5f, Color(0.45f, 0.95f, 1.0f));
	}

	f32 random(f32 from, f32 to)
	{
		seed_ = seed_ * 1664525u + 1013904223u;
		return from + (to - from) * static_cast<f32>(seed_ >> 8) / 16777216.0f;
	}

	void demoStep(f32 dt)
	{
		controls_ = pilot_.step(round_, player_, guards_, dt);
		++demoSteps_;
		if (demoSteps_ % 600 == 300)
			picture_ = 1;
		if (demoSteps_ % 600 == 0) {
			const PhysicsStats &p = world_.stats();
			printf("lamplighter: %u s, %u lamps burn, %u tries; a frame at most CPU %.2f ms, the scene on the GPU %.2f, mean %.2f (G-buffer %.2f, "
				   "waits %.2f, rest %.2f), its lights on the SPUs %.1f; physics: PPU %.2f ms, SPUs %.2f; rules at most %.2f ms; %u of %u frames late\n",
				   demoSteps_ / 60, round_.litCount(), round_.tries(), mostCpuMs_, mostGpuMs_, frames_ ? sumGpuMs_ / static_cast<f32>(frames_) : 0.0f,
				   scene_.stats().gpuGBufferMs, scene_.stats().gpuLightsMs, scene_.stats().gpuShadingMs, mostSpuMs_, p.ppuMs, p.spuMs, mostRulesMs_, late_, frames_);
		}
		const bool over = round_.phase() == Round::Phase::Won || round_.phase() == Round::Phase::Lost;
		if ((over && ++overSteps_ == 120) || demoSteps_ == lastStep_)
			quit();
	}

#ifdef NUCLEUS_PROFILE
	// --bench: each view with 4, 3, 2, 1 and 0 of the lamps throwing shadows.
	void benchView()
	{
		static const f32 views[][6] = {{0.0f, 2.2f, 8.5f, 0.0f, 1.2f, 0.0f}, {-8.0f, 2.6f, 0.0f, 0.0f, 1.0f, 0.0f}, {7.5f, 3.0f, 7.0f, 0.0f, 0.8f, 0.0f},
									   {4.6f, 1.2f, -4.4f, -3.0f, 0.8f, 3.0f}, {15.0f, 3.6f, 0.0f, 0.0f, 0.5f, 0.0f}, {-3.0f, 1.6f, 6.4f, 4.5f, 0.6f, -1.0f}};
		static const u32 shadows[] = {4, 3, 2, 1, 0};
		constexpr u32 kViews = sizeof(views) / sizeof(views[0]), kModes = 5, kFrames = 60, kSkipped = 20;
		const u32 view = benchFrame_ / (kModes * kFrames), mode = benchFrame_ / kFrames % kModes, frame = benchFrame_ % kFrames;
		if (view == kViews) {
			quit();
			return;
		}
		const f32 *v = views[view];
		camera_.lookAt(Point3(v[0], v[1], v[2]), Point3(v[3], v[4], v[5]));
		for (u32 i = 0; i < kSquareLamps; ++i)
			scene_.lighting().points[i].castShadows = shadows[mode] == kLampShadows || i < shadows[mode];
		if (frame == kSkipped - 1) {
			benchSum_ = benchMost_ = 0.0f;
			benchLate_ = 0;
		} else if (frame >= kSkipped) {
			const f32 gpu = scene_.stats().gpuGBufferMs + scene_.stats().gpuShadingMs;
			benchSum_ += gpu;
			benchMost_ = fmaxf(benchMost_, gpu);
			benchLate_ += frameTime_ > 1.5f / 60.0f;
		}
		if (frame == kFrames - 1) {
			const SceneStats &st = scene_.stats();
			printf("lamplighter: view %u, %u lamps with shadows (%u drawn): scene %.2f ms, most %.2f (G-buffer %.2f, shadow maps %.2f), waits %.2f, SPUs %.1f; "
				   "CPU %.2f; %u of %u frames late\n",
				   view, shadows[mode], st.spotShadows, benchSum_ / static_cast<f32>(kFrames - kSkipped), benchMost_, st.gpuGBufferMs, st.gpuShadowMs,
				   st.gpuLightsMs, st.spuMs, cpuMs(), benchLate_, kFrames - kSkipped);
			if (mode == 0)
				picture_ = 1;
		}
		++benchFrame_;
	}

	void screenshot()
	{
		Renderer &r = renderer();
		const u32 w = r.width(), h = r.height();
		u8 *pixels = static_cast<u8 *>(malloc(w * h * 3));
		u32 size = 0;
		u8 *file = pixels && r.readFrame(pixels) ? png::encode(pixels, w, h, size) : nullptr;
		free(pixels);
		char path[320];
		snprintf(path, sizeof(path), "%slamplighter-%02u.png", dir_, pictures_++);
		printf("lamplighter: %s %s\n", path, file && png::writeFile(path, file, size) ? "written" : "failed");
		free(file);
	}
#endif

	SpuJobs jobs_, physicsJobs_;	// before what uses them: destroyed after it
	Village village_;
	VillageView view_;
	PhysicsWorld world_;
	PhysicsCharacter player_;
	BodyId crates_[kCrates] = {};
	Scene scene_;
	PostProcess post_;
	Camera camera_;
	FollowCamera follow_;
	Robot robot_, guardRobots_[kGuards];
	Guards guards_;
	Round round_;
	Pilot pilot_;
	Round::Controls controls_;
	ShaderProgram lit_, litPoint_, unlit_, litSkinned_, litPointSkinned_, unlitSkinned_, litSpot_, litSpotSkinned_, unlitSoft_;
	Texture cobbles_, blocks_, plaster_, tiles_, wood_, sky_, fogSky_, sprite_;
	Mesh cube_;
	Model playerModel_, guardModel_;
	Material surfaces_[VillageView::kSurfaces], crateMaterial_, lampOn_, lampOff_, guardGlow_[kGuards], sparkMaterial_, smokeMaterial_;
	SceneNode *panes_[kLamps] = {};
	f32 lampLevel_[kLamps] = {};
	f32 clock_ = 0.0f;
	ParticleSystem sparks_, smoke_;
	Font font_;
	Canvas canvas_;
	bool lampShadows_ = true;
	SceneNode *playerNode_ = nullptr;
	Audio audio_;
	Sound step_, landing_, alarm_, caught_, light_, puff_, won_, lost_;
	f32 frameTime_ = 0.0f;
	u32 seed_ = 1;

	bool demo_ = false, bench_ = false;
	u32 benchFrame_ = 0, benchLate_ = 0;
	f32 benchSum_ = 0.0f, benchMost_ = 0.0f;
	u32 picture_ = 0;			// frames until one is taken; 0: none is
	u32 timed_ = 0;
	const char *dir_ = "/app_home/";
	f32 mostCpuMs_ = 0.0f, mostGpuMs_ = 0.0f, mostSpuMs_ = 0.0f, mostRulesMs_ = 0.0f, sumGpuMs_ = 0.0f;
	u32 frames_ = 0, late_ = 0;
	u32 lastStep_ = 0;			// 0: to the end of the game
	u32 demoSteps_ = 0, overSteps_ = 0, pictures_ = 0;
};

} // namespace

} // namespace lamplighter

int main(int argc, const char **argv)
{
	static lamplighter::Lamplighter game;
	for (int i = 1; i < argc; ++i) {
		if (strcmp(argv[i], "--demo") == 0)
			game.setDemo();
		else if (strcmp(argv[i], "--bench") == 0)
			game.setBench();
		else if (strcmp(argv[i], "--no-lamp-shadows") == 0)
			game.setLampShadows(false);
		else if (argv[i][0] >= '0' && argv[i][0] <= '9')
			game.setSeconds(static_cast<u32>(atoi(argv[i])));
		else
			game.setDir(argv[i]);
	}
	nucleus::AppConfig config;
	config.showStats = false;	// Select shows them
	// Room for DeferredSpu's buffers in main memory.
	config.renderer.hostBufferSize = 48 * 1024 * 1024;
	return game.run(config);
}
