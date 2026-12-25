// lamplighter — a small third-person game: a robot walks through a village at dusk and lights its
// lamps, and keeps away from the three guards.
//
//   Left stick: walk, run    Right stick: turn the camera
//   Cross: jump              Triangle: begin anew           Start: quit
//   Select: times on screen (debug builds, make DEBUG=1)
//
// Arguments:
//   --demo: the robot walks around by itself, prints a "lamplighter:" line every ten seconds, and
//   quits. In debug builds it also writes pictures to <dir>lamplighter-<n>.png.
//   <a number>: seconds after which the demo ends at the latest
//   <dir>: where to, with a trailing slash (default /host_root/tmp/)
//
// village.cpp has the layout, village_view.cpp its meshes, guards.cpp what the guards do and paths.cpp
// how they find their way (both tested on the PC, tests/), robot.cpp the robots' animations,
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
#include "player_nmdl.h"
#include "png.hpp"
#include "robot.hpp"
#include "village.hpp"
#include "village_view.hpp"

SYS_PROCESS_PARAM(1001, 0x100000);

namespace lamplighter {

namespace {

// Groups of bodies.
constexpr u8 kPeople = 1, kCrate = 2;

const Color kLampColor(1.0f, 0.72f, 0.38f);

// What the player wants in a step.
struct Controls {
	Vector3 way = Vector3(0.0f);	// along the ground, up to 1 long
	bool jump = false;
};

// Where the demo walks: around the square, up to the terrace, and down again.
const f32 kDemoWay[][2] = {{-0.25f, 19.0f}, {-0.25f, 8.0f}, {3.5f, 3.5f}, {6.5f, 0.0f}, {14.5f, 0.0f}, {14.5f, 3.5f}, {17.5f, 4.0f}, {17.5f, 10.0f},
						   {10.8f, 10.0f}, {0.0f, 8.6f}, {-3.5f, 4.0f}, {-10.0f, -0.5f}, {-10.0f, -8.0f}, {-8.8f, -20.0f}, {-0.25f, -19.5f}, {-0.2f, -7.0f},
						   {0.0f, -3.0f}, {3.0f, 0.0f}, {0.0f, 3.5f}, {-0.25f, 19.0f}};

class Lamplighter : public Application {
public:
	void setDemo() { demo_ = true; }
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
					   {&unlitSkinned_, BuiltinShaders::Id::UnlitSkinned}};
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
		if (ok(r)) r = scene_.initShadows(renderer());
		if (ok(r)) r = jobs_.init();
		if (ok(r)) r = scene_.initDeferred(renderer(), &jobs_);
		if (ok(r)) r = post_.init(renderer());
		if (ok(r)) r = createMaterials();
		if (ok(r)) r = createLight();
		if (ok(r)) r = createBodies();
		if (!ok(r))
			return r;
		createSounds();
		r = scene_.setLightingMode(scene_.deferredSpuReady() ? LightingMode::DeferredSpu : LightingMode::Deferred);
		if (!ok(r))
			return r;
		camera_.setPerspective(degToRad(62.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		follow_.settings().ignoredGroups = kPeople | kCrate;
		begin();
		return Result::Ok;
	}

	void onFixedUpdate(f32 dt) override
	{
		if (demo_)
			demoStep();
		velocity_ = controls_.way * kRunSpeed;
		if (held_ > 0.0f) {		// caught: nobody moves for a moment, then the player starts over
			velocity_ = Vector3(0.0f);
			controls_.jump = false;
			if ((held_ -= dt) <= 0.0f)
				begin();
		}
		player_.move(velocity_, controls_.jump, dt);
		if (held_ <= 0.0f)
			stepGuards(dt);
		else
			for (u32 i = 0; i < kGuards; ++i)
				guards_.stand(i, dt);
		controls_.jump = false;		// once a press, however many steps the frame has
		if (player_.landed() > 2.0f)
			play(landing_, fminf(0.12f * player_.landed(), 1.0f), player_.feet());
		if (held_ <= 0.0f && guards_.noticed() >= 0) {
			const u32 who = static_cast<u32>(guards_.noticed());
			play(alarm_, 1.0f, guards_.body(who).feet());
			printf("lamplighter: guard %u has seen the player\n", who);
			picture_ = demo_;
		}
		if (held_ <= 0.0f && guards_.caught() >= 0) {
			play(caught_, 1.0f, player_.feet());
			printf("lamplighter: caught by guard %d\n", guards_.caught());
			held_ = 1.5f;
			picture_ = demo_;
		}
		world_.step(dt);
	}

	void onUpdate(f32 dt) override
	{
#ifdef NUCLEUS_DEBUG
		if (picture_) {			// of the frame before: one that is being drawn can't be read
			picture_ = false;
			screenshot();
			timed_ = 0;			// the next frames' times count that too
		} else if (++timed_ > 3 && demo_) {
			// The scene's alone: the whole frame's would include the wait for the screen.
			const f32 gpu = scene_.stats().gpuTotalMs;
			mostGpuMs_ = fmaxf(mostGpuMs_, gpu);
			mostCpuMs_ = fmaxf(mostCpuMs_, cpuMs());
			mostSpuMs_ = fmaxf(mostSpuMs_, scene_.stats().spuMs);
			sumGpuMs_ += gpu;
			++frames_;
		}
#endif
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (in.pressed(BtnTriangle))
			begin();
		if (!demo_) {
			controls_.way = follow_.onGround(in.leftStick());
			controls_.jump |= in.pressed(BtnCross);
		}
		frameTime_ = dt;
		robot_.update(player_, velocity_, dt);
		if (robot_.stepped())
			play(step_, 0.12f + 0.25f * length(controls_.way), player_.feet());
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
		robot_.setVisible(follow_.distance() > 0.55f);
		scene_.render(renderer(), camera_);
		post_.apply(renderer(), &camera_);
	}

	void onShutdown() override
	{
		audio_.release();	// stops the voices: then the sounds may go
		for (Sound *s : {&step_, &landing_, &alarm_, &caught_})
			s->release();
		guards_.release();
		player_.release();
		world_.release();
		physicsJobs_.release();
		scene_.release();
		jobs_.release();
		post_.release();
		view_.release();
		guardModel_.release();
		playerModel_.release();
		cube_.release();
		for (Texture *t : {&sky_, &fogSky_, &wood_, &tiles_, &plaster_, &blocks_, &cobbles_})
			t->release();
		for (ShaderProgram *s : {&unlitSkinned_, &litPointSkinned_, &litSkinned_, &unlit_, &litPoint_, &lit_})
			s->release();
	}

private:
	Result createMaterials()
	{
		const Texture *const maps[VillageView::kSurfaces] = {&cobbles_, &blocks_, &plaster_, &tiles_, &wood_, nullptr, nullptr};
		const f32 shine[VillageView::kSurfaces] = {0.22f, 0.1f, 0.03f, 0.12f, 0.08f, 0.7f, 0.0f};
		const Material *materials[VillageView::kSurfaces];
		for (u32 i = 0; i < VillageView::kSurfaces; ++i) {
			Material &m = surfaces_[i];
			m.shader = &lit_;
			m.lightShader = &litPoint_;
			m.diffuseMap = maps[i];
			m.specular = Color(shine[i], shine[i], shine[i]);
			m.shininess = 24.0f;
			materials[i] = &m;
		}
		surfaces_[static_cast<u32>(Surface::Cobbles)].castShadows = false;
		Material &water = surfaces_[static_cast<u32>(Surface::Water)];
		water.diffuse = Color(0.05f, 0.09f, 0.12f);
		water.shininess = 80.0f;
		Material &window = surfaces_[static_cast<u32>(Surface::Window)];
		window.shader = &unlit_;		// someone is at home
		window.lightShader = nullptr;
		window.diffuse = Color(0.75f, 0.48f, 0.2f);
		window.castShadows = false;
		Result r = view_.create(village_, scene_, materials);
		if (!ok(r))
			return r;

		lampOn_.shader = &unlit_;
		lampOn_.diffuse = Color(2.0f, 0.85f, 0.3f);	// beyond 1: it glows
		lampOn_.castShadows = false;
		for (u32 i = 0; i < kLamps; ++i) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setPosition(Vector3(village_.lamp(i)) + Vector3(0.0f, kLampHeight, 0.0f));
			n->setScale(Vector3(0.22f, 0.32f, 0.22f));
			n->setRenderable(&cube_, &lampOn_);
		}

		ModelOptions options;
		options.shader = &lit_;
		options.lightShader = &litPoint_;
		options.unlitShader = &unlit_;
		options.skinnedShader = &litSkinned_;
		options.skinnedLightShader = &litPointSkinned_;
		options.skinnedUnlitShader = &unlitSkinned_;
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
		for (u32 i = 0; i < kLamps; ++i) {
			PointLight &l = lighting.points[i];
			l.position = village_.lamp(i) + Vector3(0.0f, kLampHeight, 0.0f);
			l.color = kLampColor;
			l.intensity = 1.5f;
			l.range = 7.5f;
			l.enabled = true;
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
			n->setRenderable(&cube_, &surfaces_[static_cast<u32>(Surface::Wood)]);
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

	// The game goes on without sound.
	void createSounds()
	{
		Result r = audio_.init();
		if (ok(r)) r = createStep(step_);
		if (ok(r)) r = createLanding(landing_);
		if (ok(r)) r = createAlarm(alarm_);
		if (ok(r)) r = createCaught(caught_);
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
		player_.place(village_.start());
		for (u32 i = 0; i < kCrates; ++i) {
			world_.setTransform(crates_[i], village_.crate(i), Quat::identity());
			world_.setVelocity(crates_[i], Vector3(0.0f));
			world_.setAngularVelocity(crates_[i], Vector3(0.0f));
		}
		robot_.face(Vector3(0.0f, 0.0f, -1.0f));
		guards_.begin();
		for (u32 i = 0; i < kGuards; ++i)
			guardRobots_[i].face(guards_.looking(i));
		held_ = 0.0f;
		follow_.reset(0.0f);
		controls_ = Controls();
		velocity_ = Vector3(0.0f);
		demoLeg_ = 1;
	}

	f32 random(f32 from, f32 to)
	{
		seed_ = seed_ * 1664525u + 1013904223u;
		return from + (to - from) * static_cast<f32>(seed_ >> 8) / 16777216.0f;
	}

	void stepGuards(f32 dt)
	{
		const u64 before = sysGetSystemTime();
		guards_.step(player_, crates_, kCrates, dt);
		mostGuardsMs_ = fmaxf(mostGuardsMs_, 0.001f * static_cast<f32>(sysGetSystemTime() - before));
	}

	void demoStep()
	{
		constexpr u32 kLegs = sizeof(kDemoWay) / sizeof(kDemoWay[0]);
		const Point3 feet = player_.feet();
		const Vector3 way(kDemoWay[demoLeg_][0] - feet.getX(), 0.0f, kDemoWay[demoLeg_][1] - feet.getZ());
		const f32 far = length(way);
		const bool walks = demoLeg_ % 5 == 3;	// some legs slower
		controls_.way = far > 0.01f ? way * ((walks ? 0.3f : 1.0f) / far) : Vector3(0.0f);
		controls_.jump = demoSteps_ % 420 == 400;
		if (far < 0.4f && ++demoLeg_ == kLegs) {
			demoLeg_ = 1;
			printf("lamplighter: around once, after %u s\n", demoSteps_ / 60);
			quit();
		}
		++demoSteps_;
		if (demoSteps_ % 240 == 60)
			picture_ = true;
		if (demoSteps_ % 600 == 0) {
			const PhysicsStats &p = world_.stats();
			printf("lamplighter: %u s, at %.1f %.1f %.1f, leg %u; a frame at most CPU %.2f ms, the scene on the GPU %.2f, mean %.2f, its lights on the SPUs %.1f; physics: PPU %.2f ms, "
				   "SPUs %.2f, contacts %u; guards at most %.2f ms\n",
				   demoSteps_ / 60, static_cast<f32>(feet.getX()), static_cast<f32>(feet.getY()), static_cast<f32>(feet.getZ()), demoLeg_, mostCpuMs_, mostGpuMs_, frames_ ? sumGpuMs_ / static_cast<f32>(frames_) : 0.0f,
				   mostSpuMs_, p.ppuMs, p.spuMs, p.contacts, mostGuardsMs_);
		}
		if (demoSteps_ == lastStep_)
			quit();
	}

#ifdef NUCLEUS_DEBUG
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
	f32 held_ = 0.0f;		// seconds the player is still held
	Controls controls_;
	Vector3 velocity_ = Vector3(0.0f);
	ShaderProgram lit_, litPoint_, unlit_, litSkinned_, litPointSkinned_, unlitSkinned_;
	Texture cobbles_, blocks_, plaster_, tiles_, wood_, sky_, fogSky_;
	Mesh cube_;
	Model playerModel_, guardModel_;
	Material surfaces_[VillageView::kSurfaces], lampOn_, guardGlow_[kGuards];
	SceneNode *playerNode_ = nullptr;
	Audio audio_;
	Sound step_, landing_, alarm_, caught_;
	f32 frameTime_ = 0.0f;
	u32 seed_ = 1;

	bool demo_ = false;
	bool picture_ = false;
	u32 timed_ = 0;
	const char *dir_ = "/host_root/tmp/";
	f32 mostCpuMs_ = 0.0f, mostGpuMs_ = 0.0f, mostSpuMs_ = 0.0f, mostGuardsMs_ = 0.0f, sumGpuMs_ = 0.0f;
	u32 frames_ = 0;
	u32 lastStep_ = 0;			// 0: once around
	u32 demoSteps_ = 0, demoLeg_ = 1, pictures_ = 0;
};

} // namespace

} // namespace lamplighter

int main(int argc, const char **argv)
{
	static lamplighter::Lamplighter game;
	for (int i = 1; i < argc; ++i) {
		if (strcmp(argv[i], "--demo") == 0)
			game.setDemo();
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
