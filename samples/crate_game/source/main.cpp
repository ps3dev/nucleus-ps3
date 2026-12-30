// crate_game — a small game on a landscape: knock every crate off the six platforms before the balls
// run out. A won round leads to the next, with fewer balls.
//
//   Left stick: walk        Right stick: look around
//   R1 (or R2): throw; the longer it is held, the harder
//   Cross: jump             Triangle: begin anew          Start: quit
//   Select: times on screen (profile builds, make PROFILE=1)
//
// Arguments:
//   --demo: the game plays by itself, for two rounds, prints a "crate_game:" line every ten
//   seconds, and quits. In profile builds it also writes pictures to <dir>crate-game-<n>.png.
//   <a number>: seconds after which the demo ends at the latest
//   <dir>: where to, with a trailing slash (default /app_home/, under ps3run the program's own directory)
//
// round.cpp has the rules and the physics, landscape.cpp the hills, content.cpp the textures and
// sounds. Here are the picture, the sound and the pad.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

#include "autopilot.hpp"
#include "content.hpp"
#include "png.hpp"
#include "round.hpp"

SYS_PROCESS_PARAM(1001, 0x100000);

namespace crates {

namespace {

constexpr u32 kMarks = 24;		// on the ground: the oldest goes for a new one
constexpr u32 kDemoRounds = 2;

class CrateGame : public Application {
public:
	void setDemo() { demo_ = true; }
	void setSeconds(u32 seconds) { lastStep_ = seconds * 60; }
	void setDir(const char *dir) { dir_ = dir; }

protected:
	Result onInit() override
	{
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litGround_, BuiltinShaders::Id::LitGround);
		if (ok(r)) r = BuiltinShaders::load(unlitSoft_, BuiltinShaders::Id::UnlitSoft);
		if (ok(r)) r = createHills(field_);
		if (ok(r)) r = terrain_.create(field_);
		if (ok(r)) r = createGround(grass_, Color(0.16f, 0.3f, 0.08f), Color(0.42f, 0.52f, 0.2f), 0.6f);
		if (ok(r)) r = createGround(rock_, Color(0.3f, 0.29f, 0.28f), Color(0.62f, 0.6f, 0.56f), 0.3f);
		if (ok(r)) r = createGround(sand_, Color(0.62f, 0.52f, 0.34f), Color(0.78f, 0.68f, 0.47f), 0.8f);
		if (ok(r)) r = createGround(earth_, Color(0.26f, 0.18f, 0.1f), Color(0.46f, 0.34f, 0.22f), 0.5f);
		if (ok(r)) r = createWeights(weights_, field_);
		if (ok(r)) r = createCrateSide(crateSide_);
		if (ok(r)) r = createStone(stone_);
		if (ok(r)) r = Textures::createParticle(spot_, 64, 0.2f);
		if (ok(r)) r = Primitives::createCube(cube_, 1.0f);
		if (ok(r)) r = Primitives::createSphere(sphere_, kBallRadius, 20, 12);
		if (ok(r)) r = scene_.init(320, 320);
		if (ok(r)) r = scene_.initShadows(renderer());
		if (ok(r)) r = font_.loadBuiltin();
		if (ok(r)) r = canvas_.init(renderer());
		if (ok(r)) r = jobs_.init();
		if (ok(r)) r = physicsJobs_.init(jobs_, SpuJobsConfig());
		if (ok(r)) r = createMaterials();
		if (ok(r)) r = createParticles();
		if (ok(r)) r = createNodes();
		if (!ok(r))
			return r;
		createSounds();

		Lighting &lighting = scene_.lighting();
		lighting.ambient = Color(0.44f, 0.49f, 0.56f);
		lighting.ambientGround = Color(0.36f, 0.33f, 0.27f);
		DirectionalLight &sun = lighting.directional;
		sun.direction = Vector3(-0.55f, -0.7f, -0.45f);
		sun.color = Color(1.0f, 0.95f, 0.85f);
		sun.castShadows = true;
		sun.shadowDistance = 60.0f;	// farther than most throws
		Textures::SkyDesc sky;
		sky.sunDirection[0] = 0.55f;
		sky.sunDirection[1] = 0.7f;
		sky.sunDirection[2] = 0.45f;
		sky.zenith = Color(0.22f, 0.42f, 0.78f);
		sky.horizon = Color(0.72f, 0.82f, 0.92f);
		sky.halfFloat = false;		// there is no bloom that would need more
		r = Textures::createSky(sky_, 128, sky);
		if (!ok(r))
			return r;
		scene_.setSky(&sky_);

		camera_.setPerspective(degToRad(65.0f), renderer().aspectRatio(), 0.1f, 400.0f);
		const Round::Nodes nodes = {crateNodes_, ballNodes_, playerNode_};
		r = round_.init(field_, &physicsJobs_, nodes);
		if (!ok(r))
			return r;
		return begin() ? Result::Ok : Result::ErrOutOfMemory;
	}

	void onFixedUpdate(f32 dt) override
	{
		if (demo_)
			controls_ = autopilot_.play(round_, dt);
		const u32 thrown = round_.ballsThrown();
		const Phase before = round_.phase();
		round_.step(dt, controls_);
		controls_.jump = false;		// once a press, however many steps the frame has

		if (round_.ballsThrown() != thrown) {
			SceneNode *ball = ballNodes_[thrown];
			ball->setPosition(Vector3(round_.ballPosition(thrown)));
			ball->setVisible(true);
			PlayParams params;
			params.volume = 0.5f + 0.4f * round_.charge();
			play(throw_, params);
		}
		for (u32 i = 0; i < round_.crateCount(); ++i)
			if (round_.crateDown(i))
				crateNodes_[i]->setRenderable(&cube_, &downMaterial_);
		for (u32 i = 0; i < round_.hitCount(); ++i)
			showHit(round_.hits()[i]);
		walkSound();
		if (round_.phase() != before) {
			sincePhase_ = 0.0f;
			play(round_.phase() == Phase::Won ? wonTune_ : lostTune_, PlayParams());
		}
		sincePhase_ += dt;
		if (demo_)
			demoStep();
	}

	void onUpdate(f32 dt) override
	{
#ifdef NUCLEUS_PROFILE
		if (picture_) {			// of the frame before: one that is being drawn can't be read
			picture_ = false;
			screenshot();
			timed_ = false;		// the next frame's times count that too
		} else if (!timed_) {
			timed_ = true;
		} else if (demo_) {
			mostGpuMs_ = fmaxf(mostGpuMs_, renderer().gpuFrameMs());
			mostCpuMs_ = fmaxf(mostCpuMs_, cpuMs());
		}
#endif
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (in.pressed(BtnTriangle) && !begin())
			quit();
		if (!demo_) {
			const Stick walk = in.leftStick(), look = in.rightStick();
			controls_.right = walk.x;
			controls_.forward = walk.y;
			controls_.turn = look.x * fabsf(look.x);	// finer near the middle: to aim
			controls_.tilt = look.y * fabsf(look.y);
			controls_.aim = in.held(BtnR1 | BtnR2);
			controls_.jump |= in.pressed(BtnCross);
		}
		for (ParticleSystem *p : {&earthDust_, &sandDust_, &splinters_})
			p->update(dt);
		if (audio_.ready())
			audio_.update(camera_);
	}

	void onRender(f32 alpha) override
	{
		round_.world().updateNodes(alpha);
		camera_.setPosition(Point3(playerNode_->position()) + Vector3(0.0f, kMiddle + kEyes - round_.playerNodeHeight(), 0.0f));
		camera_.setOrientation(Quat::rotationY(round_.yaw()) * Quat::rotationX(round_.pitch()));
		scene_.render(renderer(), camera_);
		drawDisplay();
	}

	void onShutdown() override
	{
		audio_.release();	// stops the voices: then the sounds may go
		for (Sound *s : {&thud_, &knock_, &throw_, &step_, &wonTune_, &lostTune_})
			s->release();
		round_.release();
		physicsJobs_.release();
		scene_.release();
		for (ParticleSystem *p : {&earthDust_, &sandDust_, &splinters_})
			p->release();
		jobs_.release();
		canvas_.release();
		font_.release();
		terrain_.release();
		field_.release();
		sphere_.release();
		cube_.release();
		for (Texture *t : {&sky_, &spot_, &stone_, &crateSide_, &weights_, &earth_, &sand_, &rock_, &grass_})
			t->release();
		unlitSoft_.release();
		litGround_.release();
		lit_.release();
	}

private:
	Result createMaterials()
	{
		groundMaterial_.shader = &litGround_;	// mixes four textures
		groundMaterial_.diffuseMap = &grass_;
		groundMaterial_.layerMaps[0] = &rock_;
		groundMaterial_.layerMaps[1] = &sand_;
		groundMaterial_.layerMaps[2] = &earth_;
		groundMaterial_.weightMap = &weights_;
		groundMaterial_.uvTransform = Vector4(64.0f, 64.0f, 0.0f, 0.0f);
		groundMaterial_.specular = Color(0.0f, 0.0f, 0.0f);
		groundMaterial_.castShadows = false;
		crateMaterial_.shader = &lit_;
		crateMaterial_.diffuseMap = &crateSide_;
		crateMaterial_.specular = Color(0.08f, 0.08f, 0.08f);
		downMaterial_ = crateMaterial_;
		downMaterial_.diffuse = Color(0.62f, 0.66f, 0.75f);	// these count already
		ballMaterial_.shader = &lit_;
		ballMaterial_.diffuse = Color(0.85f, 0.16f, 0.1f);
		ballMaterial_.specular = Color(0.5f, 0.5f, 0.5f);
		stoneMaterial_.shader = &lit_;
		stoneMaterial_.diffuseMap = &stone_;
		stoneMaterial_.specular = Color(0.05f, 0.05f, 0.05f);
		dustMaterial_.shader = &unlitSoft_;
		dustMaterial_.diffuseMap = &spot_;
		dustMaterial_.blend = BlendMode::AlphaBlend;
		dustMaterial_.doubleSided = true;
		return Result::Ok;
	}

	// All of them come in bursts, where things hit: showHit().
	Result createParticles()
	{
		Result r = earthDust_.init(renderer(), jobs_, 1024, &dustMaterial_);
		if (ok(r)) r = sandDust_.init(renderer(), jobs_, 1024, &dustMaterial_);
		if (ok(r)) r = splinters_.init(renderer(), jobs_, 256, &dustMaterial_);
		if (!ok(r))
			return r;
		const Color earth(0.42f, 0.36f, 0.26f, 0.45f), sand(0.7f, 0.6f, 0.42f, 0.45f);
		for (ParticleSystem *p : {&earthDust_, &sandDust_}) {
			ParticleSystem::Emitter &e = p->emitter();
			e.rate = 0.0f;
			e.gravity = Vector3(0.0f, -0.8f, 0.0f);
			e.drag = 0.85f;
			e.sizeStart = 0.08f;
			e.sizeEnd = 0.45f;
			e.colorStart = e.colorEnd = p == &sandDust_ ? sand : earth;
			e.colorEnd.a = 0.0f;
		}
		splinters_.setSoftness(0.0f);
		ParticleSystem::Emitter &e = splinters_.emitter();
		e.rate = 0.0f;
		e.sizeStart = 0.06f;
		e.sizeEnd = 0.04f;
		e.colorStart = Color(0.62f, 0.44f, 0.24f, 1.0f);
		e.colorEnd = Color(0.45f, 0.3f, 0.16f, 0.6f);
		for (ParticleSystem *p : {&earthDust_, &sandDust_, &splinters_})
			if (!scene_.addParticles(p))
				return Result::ErrOutOfMemory;
		return Result::Ok;
	}

	Result createNodes()
	{
		const Result r = terrain_.addTo(scene_, groundMaterial_);
		if (!ok(r))
			return r;
		playerNode_ = scene_.createNode();	// only a place: the camera sits on it
		if (!playerNode_)
			return Result::ErrOutOfMemory;
		for (const Site &s : kSite) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setPosition(Vector3(s.x, field_.height(s.x, s.z) + 0.5f * kPlatformHeight, s.z));
			n->setScale(Vector3(2.0f * s.halfX, kPlatformHeight, 2.0f * s.halfZ));
			n->setRenderable(&cube_, &stoneMaterial_);
		}
		for (SceneNode *&n : crateNodes_) {
			n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setScale(2.0f * kCrateHalf);
			n->setVisible(false);
		}
		for (SceneNode *&n : ballNodes_) {
			n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setRenderable(&sphere_, &ballMaterial_);
			n->setVisible(false);
		}
		for (Decal &d : marks_) {
			d.texture = &spot_;
			d.visible = false;
			if (!scene_.addDecal(&d))
				return Result::ErrOutOfMemory;
		}
		return Result::Ok;
	}

	// The game goes on without sound.
	void createSounds()
	{
		Result r = audio_.init();
		if (ok(r)) r = createThud(thud_);
		if (ok(r)) r = createKnock(knock_);
		if (ok(r)) r = createThrow(throw_);
		if (ok(r)) r = createStep(step_);
		if (ok(r)) r = createTune(wonTune_, true);
		if (ok(r)) r = createTune(lostTune_, false);
		if (!ok(r)) {
			printf("crate_game: no sound: %s\n", resultString(r));
			audio_.release();
		}
	}

	bool begin()
	{
		if (!round_.start())
			return false;
		for (u32 i = 0; i < kMaxCrates; ++i) {
			crateNodes_[i]->setRenderable(&cube_, &crateMaterial_);
			crateNodes_[i]->setVisible(i < round_.crateCount());
		}
		for (SceneNode *n : ballNodes_)
			n->setVisible(false);
		for (Decal &d : marks_)
			d.visible = false;
		for (ParticleSystem *p : {&earthDust_, &sandDust_, &splinters_})
			p->clear();
		controls_ = Controls();
		sincePhase_ = 0.0f;
		return true;
	}

	void play(const Sound &sound, const PlayParams &params)
	{
		if (audio_.ready())
			audio_.play(sound, params);
	}

	void showHit(const Hit &h)
	{
		if (h.a == Thing::Player || h.b == Thing::Player || h.speed < 1.2f)
			return;
		const bool ground = h.a == Thing::Ground;
		const f32 loud = fminf(h.speed / 12.0f, 1.0f);
		PlayParams params;
		params.volume = loud;
		params.pitch = random(0.85f, 1.15f);
		params.positional = true;
		params.position = Vector3(h.position);
		params.nearDistance = 6.0f;
		params.priority = static_cast<u8>(100.0f + 100.0f * loud);
		play(ground ? thud_ : knock_, params);
		if (h.a == Thing::Crate && h.b == Thing::Ball && h.speed > 4.0f) {
			ParticleSystem::Source s;
			s.position = h.position;
			s.direction = h.normal;		// back to where the ball came from
			s.radius = 0.1f;
			s.spread = 1.0f;
			s.speedMin = 1.0f;
			s.speedMax = 2.0f + 0.2f * h.speed;
			s.lifeMin = 0.4f;
			s.lifeMax = 0.9f;
			splinters_.burst(static_cast<u32>(6.0f + 18.0f * loud), s);
		}
		if (!ground || h.speed < 2.5f)
			return;

		ParticleSystem::Source s;
		s.position = h.position + h.normal * 0.1f;
		s.direction = h.normal;
		s.radius = 0.15f;
		s.spread = 1.2f;
		s.speedMin = 0.5f;
		s.speedMax = 1.0f + 0.25f * h.speed;
		s.lifeMin = 0.5f;
		s.lifeMax = 1.3f;
		const bool sand = levelPlace(h.position.getX(), h.position.getZ()) > 0.5f;
		(sand ? sandDust_ : earthDust_).burst(static_cast<u32>(20.0f + 100.0f * loud), s);
		if (h.b != Thing::Ball || h.speed < 5.0f)
			return;
		Decal &d = marks_[nextMark_];
		nextMark_ = (nextMark_ + 1) % kMarks;
		const f32 size = 0.6f + 0.7f * loud;
		d.position = h.position;
		d.orientation = Quat::rotation(Vector3::yAxis(), h.normal);	// flat on the slope
		d.size = Vector3(size, 0.5f, size);
		d.color = Color(0.2f, 0.15f, 0.1f, 0.5f + 0.35f * loud);
		d.visible = true;
	}

	void walkSound()
	{
		const Vector3 p(round_.playerPosition());
		const Vector3 way = p - lastPlace_;
		lastPlace_ = p;
		const f32 far = length(way);
		if (!round_.onGround() || far > 1.0f)	// in the air, or put back to the start
			return;
		walked_ += far;
		if (walked_ < 2.1f)
			return;
		walked_ = 0.0f;
		PlayParams params;
		params.volume = 0.25f;
		params.pitch = random(0.8f, 1.1f);
		play(step_, params);
	}

	// The score, the crosshair and what there is to say, over the picture.
	void drawDisplay()
	{
		Canvas &c = canvas_;
		const Color shade(0.0f, 0.0f, 0.0f, 0.45f), gold(1.0f, 0.85f, 0.35f);
		const TextStyle left = {Colors::White, TextAlign::Left, 2.0f}, right = {Colors::White, TextAlign::Right, 2.0f};
		const TextStyle middle = {Colors::White, TextAlign::Centre, 2.0f};
		const f32 x = 0.5f * c.width(), y = 0.5f * c.height();

		c.text(font_, c.left(), c.top(), 20.0f, "BALLS", left);
		c.printf(font_, c.left(), c.top() + 18.0f, 52.0f, left, "%u", round_.ballsLeft());
		c.printf(font_, c.right(), c.top(), 20.0f, right, "ROUND %u", round_.number());
		c.printf(font_, c.right(), c.top() + 18.0f, 52.0f, {gold, TextAlign::Right, 2.0f}, "%u", round_.points());
		c.printf(font_, c.right(), c.top() + 80.0f, 20.0f, right, "BEST %u", round_.best());

		// How many crates are down.
		const f32 wide = 320.0f, down = static_cast<f32>(round_.cratesDown()) / static_cast<f32>(round_.crateCount());
		c.printf(font_, x, c.top(), 20.0f, middle, "CRATES %u / %u", round_.cratesDown(), round_.crateCount());
		c.rect(x - 0.5f * wide - 3.0f, c.top() + 29.0f, wide + 6.0f, 18.0f, shade);
		c.rect(x - 0.5f * wide, c.top() + 32.0f, wide * down, 12.0f, gold);

		if (round_.phase() == Phase::Playing) {
			for (const bool dark : {true, false}) {		// the crosshair, on a dark edge
				const f32 e = dark ? 1.5f : 0.0f, near = 5.0f, far = 15.0f, half = 1.25f;
				const Color color = dark ? Color(0.0f, 0.0f, 0.0f, 0.6f) : Colors::White;
				const f32 l = far - near + 2.0f * e, t = 2.0f * (half + e);
				c.rect(x - far - e, y - half - e, l, t, color);
				c.rect(x + near - e, y - half - e, l, t, color);
				c.rect(x - half - e, y - far - e, t, l, color);
				c.rect(x - half - e, y + near - e, t, l, color);
			}
			if (round_.aiming()) {
				const f32 charge = round_.charge();
				c.rect(x - 63.0f, y + 37.0f, 126.0f, 16.0f, shade);
				c.rect(x - 60.0f, y + 40.0f, 120.0f * charge, 10.0f, Color(1.0f, 0.95f - 0.65f * charge, 0.3f));
			}
			if (round_.number() == 1 && round_.ballsThrown() == 0 && !demo_)
				c.text(font_, x, c.bottom() - 110.0f, 26.0f,
					   "Knock every crate off its platform.\n"
					   "R1: throw, hold it for a harder throw     X: jump\n"
					   "TRIANGLE: begin anew     START: quit", middle);
		} else {
			const bool won = round_.phase() == Phase::Won;
			c.rect(0.0f, y - 100.0f, c.width(), 170.0f, shade);
			c.text(font_, x, y - 92.0f, 80.0f, won ? "ALL DOWN!" : "NO BALLS LEFT",
				   {won ? gold : Color(1.0f, 0.5f, 0.35f), TextAlign::Centre, 4.0f});
			c.text(font_, x, y + 16.0f, 30.0f, won ? "TRIANGLE: next round" : "TRIANGLE: try again", middle);
		}
		c.flush();
	}

	f32 random(f32 from, f32 to)
	{
		seed_ = seed_ * 1664525u + 1013904223u;
		return from + (to - from) * static_cast<f32>(seed_ >> 8) / 16777216.0f;
	}

	// --demo: what it reports, and when it goes on or ends.
	void demoStep()
	{
		const PhysicsStats &p = round_.world().stats();
		mostSpuMs_ = fmaxf(mostSpuMs_, p.spuMs);
		mostPpuMs_ = fmaxf(mostPpuMs_, p.ppuMs);
		mostContacts_ = p.contacts > mostContacts_ ? p.contacts : mostContacts_;
		++demoSteps_;
		if (demoSteps_ % 600 == 0)
			printf("crate_game: %u s, round %u: %u balls left, %u of %u crates down, %u points; at most: a "
				   "step SPUs %.2f ms, PPU %.2f, contacts %u, dropped %u; a frame CPU %.2f ms, GPU %.2f\n",
				   demoSteps_ / 60, round_.number(), round_.ballsLeft(), round_.cratesDown(), round_.crateCount(),
				   round_.points(), mostSpuMs_, mostPpuMs_, mostContacts_, p.dropped, mostCpuMs_, mostGpuMs_);
		// Pictures: the start, some moments after a throw, the end of a round.
		const u32 thrown = round_.ballsThrown();
		sinceBall_ = thrown != ballsSeen_ ? 0 : sinceBall_ + 1;
		ballsSeen_ = thrown;
		if (demoSteps_ == 30 || (round_.number() == 1 && thrown % 6 == 3 && (sinceBall_ == 24 || sinceBall_ == 50)))
			picture_ = true;
		if (demoSteps_ == lastStep_)
			quit();
		if (round_.phase() == Phase::Playing)
			return;
		if (sincePhase_ < 0.03f) {
			printf("crate_game: round %u %s: %u of %u crates, %u balls left, %u points\n", round_.number(),
				   round_.phase() == Phase::Won ? "won" : "lost", round_.cratesDown(), round_.crateCount(),
				   round_.ballsLeft(), round_.points());
			++roundsPlayed_;
			picture_ = true;
		}
		if (sincePhase_ > 2.5f && (roundsPlayed_ == kDemoRounds || !begin()))
			quit();
	}

#ifdef NUCLEUS_PROFILE
	void screenshot()
	{
		Renderer &r = renderer();
		const u32 w = r.width(), h = r.height();
		u8 *pixels = static_cast<u8 *>(malloc(w * h * 3));
		u32 size = 0;
		u8 *file = pixels && r.readFrame(pixels) ? png::encode(pixels, w, h, size) : nullptr;
		free(pixels);
		char path[320];
		snprintf(path, sizeof(path), "%scrate-game-%02u.png", dir_, pictures_++);
		printf("crate_game: %s %s\n", path, file && png::writeFile(path, file, size) ? "written" : "failed");
		free(file);
	}
#endif

	SpuJobs jobs_, physicsJobs_;	// before what uses them: destroyed after it
	HeightField field_;
	Round round_;
	Autopilot autopilot_;
	Controls controls_;
	Scene scene_;
	Camera camera_;
	Font font_;
	Canvas canvas_;
	Terrain terrain_;
	ShaderProgram lit_, litGround_, unlitSoft_;
	Mesh cube_, sphere_;
	Texture grass_, rock_, sand_, earth_, weights_, crateSide_, stone_, spot_, sky_;
	Material groundMaterial_, crateMaterial_, downMaterial_, ballMaterial_, stoneMaterial_, dustMaterial_;
	SceneNode *playerNode_ = nullptr;
	SceneNode *crateNodes_[kMaxCrates] = {};
	SceneNode *ballNodes_[kMaxBalls] = {};
	Decal marks_[kMarks];
	ParticleSystem earthDust_, sandDust_, splinters_;
	Audio audio_;
	Sound thud_, knock_, throw_, step_, wonTune_, lostTune_;
	Vector3 lastPlace_ = Vector3(0.0f);
	f32 walked_ = 0.0f;			// since the last step was heard
	f32 sincePhase_ = 0.0f;		// since the round began or ended
	u32 nextMark_ = 0;
	u32 seed_ = 1;

	bool demo_ = false;
	bool picture_ = false, timed_ = false;
	const char *dir_ = "/app_home/";
	f32 mostSpuMs_ = 0.0f, mostPpuMs_ = 0.0f, mostCpuMs_ = 0.0f, mostGpuMs_ = 0.0f;
	u32 mostContacts_ = 0;
	u32 lastStep_ = 0;			// 0: plays its rounds to the end
	u32 demoSteps_ = 0, roundsPlayed_ = 0, ballsSeen_ = 0, sinceBall_ = 0, pictures_ = 0;
};

} // namespace

} // namespace crates

int main(int argc, const char **argv)
{
	static crates::CrateGame game;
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
	return game.run(config);
}
