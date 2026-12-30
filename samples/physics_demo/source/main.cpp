// physics_demo — rigid bodies (PhysicsWorld), stepped by SPU jobs on a queue of their own or by
// the PPU.
//   wall:     120 bricks; throw balls at them
//   pyramid:  15 rows of boxes, 120 in all
//   rain:     512 boxes and balls falling into a pit
//   capsules: 512 capsules, balls and boxes falling into it; some of the capsules stay upright
//   storm:    1000 boxes and balls, into a larger one: about as many bodies as a world takes
//
//   A yellow dot marks what the camera looks at (PhysicsWorld::rayCast).
//
//   Left stick: move   Right stick: look   L1 / R1: roll   L2 / R2: down / up   L3: boost
//   R3: reset camera   D-pad left / right: scene   Cross: throw a ball   Circle: start over
//   Triangle: SPU / PPU   Square: pause   Start: quit
//
// Arguments:
//   --bench: every scene on the SPUs, then on the PPU, kBenchSteps steps each, one a frame
//   (the storm on the SPUs only)
//   (profile builds only, make PROFILE=1). Prints a "physics:" line each: times per step, how far the
//   bodies sank into the floor, how fast they still move, the PPU's places against the SPUs', and
//   what a line through the bodies takes;
//   writes the last frame to <dir>nucleus-physics-<scene>-<spu|ppu>.png, then quits.
//   <dir>: where to, with a trailing slash (default /app_home/, under ps3run the program's own directory)

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

#include "png.hpp"

SYS_PROCESS_PARAM(1001, 0x100000);

namespace {

using namespace nucleus;

constexpr u32 kScenes = 5;
const char *const kSceneNames[kScenes] = {"wall", "pyramid", "rain", "capsules", "storm"};
constexpr u32 kFalling[kScenes] = {0, 0, 512, 512, 1000};
constexpr u32 kCapsules = 3, kStorm = 4;	// scenes
constexpr u32 kBalls = 24;			// thrown: the oldest goes for a new one
constexpr u32 kBodies = PhysicsWorld::kMaxBodies;
constexpr u32 kColors = 6;
const Color kPalette[kColors] = {
	Color(0.85f, 0.35f, 0.25f), Color(0.9f, 0.65f, 0.25f), Color(0.45f, 0.65f, 0.35f),
	Color(0.3f, 0.55f, 0.75f), Color(0.6f, 0.45f, 0.7f), Color(0.8f, 0.78f, 0.7f),
};
constexpr f32 kPit = 7.0f;			// half its width
constexpr f32 kStormPit = 9.5f;
constexpr f32 kThinnest = 0.17f;	// capsule's radius
constexpr f32 kLook = 100.0f;		// how far the camera's line goes
constexpr f32 kPitWall = 1.5f;		// half its walls' height
constexpr u32 kBenchSteps = 480;
constexpr f32 kCapsuleLength = 2.0f;	// half of it without the ends, in radii

class PhysicsDemo : public Application {
public:
	void setBench()
	{
#ifdef NUCLEUS_PROFILE
		bench_ = true;
#else
		printf("bench: needs a profile build (make PROFILE=1); ignored\n");
#endif
	}
	void setDir(const char *dir) { dir_ = dir; }

protected:
	Result onInit() override
	{
		renderer().setClearColor(0.55f, 0.66f, 0.8f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = Primitives::createCube(cube_, 2.0f);		// scaled by the half extents
		if (ok(r)) r = Primitives::createSphere(sphere_, 1.0f, 16, 10);
		if (ok(r)) r = Primitives::createCapsule(capsule_, 1.0f, kCapsuleLength, 12, 8);
		if (ok(r)) r = Primitives::createPlane(plane_, 80.0f, 80.0f);
		if (ok(r))
			r = Textures::createChecker(checker_, 256, 8, Color(0.62f, 0.62f, 0.6f), Color(0.5f, 0.5f, 0.5f));
		if (ok(r)) r = scene_.init(kBodies + 16, kBodies + 16);
		if (ok(r)) r = scene_.initShadows(renderer());
		if (ok(r)) r = jobs_.init();
		if (ok(r)) r = physicsJobs_.init(jobs_, SpuJobsConfig());
		if (!ok(r))
			return r;

		floorMat_.shader = &lit_;
		floorMat_.diffuseMap = &checker_;
		floorMat_.uvTransform = Vector4(10.0f, 10.0f, 0.0f, 0.0f);
		floorMat_.specular = Color(0.05f, 0.05f, 0.05f);
		floorMat_.castShadows = false;
		wallMat_.shader = &lit_;
		wallMat_.diffuse = Color(0.45f, 0.45f, 0.48f);
		for (u32 i = 0; i < kColors; ++i) {
			colorMat_[i].shader = &lit_;
			colorMat_[i].diffuse = kPalette[i];
			colorMat_[i].specular = Color(0.15f, 0.15f, 0.15f);
		}
		markMat_.shader = &lit_;
		markMat_.diffuse = Color(1.0f, 0.95f, 0.1f);
		markMat_.castShadows = false;
		SceneNode *floor = scene_.createNode();
		mark_ = scene_.createNode();
		if (!floor || !mark_)
			return Result::ErrOutOfMemory;
		mark_->setRenderable(&sphere_, &markMat_);
		floor->setRenderable(&plane_, &floorMat_);
		Lighting &l = scene_.lighting();
		l.ambient = Color(0.3f, 0.32f, 0.38f);
		l.ambientGround = Color(0.18f, 0.17f, 0.16f);
		l.directional.castShadows = true;
		l.directional.shadowDistance = 45.0f;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		camera_.lookAt(Point3(3.0f, 6.0f, 17.0f), Point3(0.0f, 2.5f, 0.0f));
		fly_.setHome(camera_.position(), camera_.orientation());
		return start(0, true);
	}

	void onShutdown() override
	{
		world_.release();
		physicsJobs_.release();
		scene_.release();
		jobs_.release();
		checker_.release();
		plane_.release();
		capsule_.release();
		sphere_.release();
		cube_.release();
		lit_.release();
	}

	void onFixedUpdate(f32 dt) override
	{
		if (!bench_ && !paused_)
			world_.step(dt);
	}

	void onUpdate(f32 dt) override
	{
		if (bench_) {
			benchStep();
			return;
		}
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (in.pressed(BtnSquare))
			paused_ = !paused_;
		if (in.pressed(BtnRight))
			restart((shown_ + 1) % kScenes, onSpus_);
		if (in.pressed(BtnLeft))
			restart((shown_ + kScenes - 1) % kScenes, onSpus_);
		if (in.pressed(BtnCircle))
			restart(shown_, onSpus_);
		if (in.pressed(BtnTriangle))
			restart(shown_, !onSpus_);
		if (in.pressed(BtnCross))
			throwBall(camera_.position(), rotate(camera_.orientation(), Vector3(0.0f, 0.0f, -1.0f)) * 22.0f);
		fly_.update(in, dt, camera_);
	}

	void onRender(f32 alpha) override
	{
		const u64 start = Clock::now();
		world_.updateNodes(bench_ || paused_ ? 1.0f : alpha);
		nodesMs_ = static_cast<f32>(Clock::toSeconds(Clock::now() - start) * 1000.0);
		const Vector3 ahead = rotate(camera_.orientation(), Vector3(0.0f, 0.0f, -1.0f));
		PhysicsRayHit hit;
		const bool seen = world_.rayCast(camera_.position(), camera_.position() + ahead * kLook, hit);
		mark_->setVisible(seen);
		if (seen) {
			mark_->setPosition(Vector3(hit.position));
			mark_->setScale(Vector3(0.004f * kLook * hit.fraction + 0.02f));
		}
		scene_.render(renderer(), camera_);

		DebugText &t = debugText();
		const PhysicsStats &p = world_.stats();
		s32 y = 2 * t.lineHeight();
		t.setColor(0.1f, 0.1f, 0.15f);
		y = t.printf(0, y, "nucleus physics_demo - %s on the %s%s", kSceneNames[shown_], onSpus_ ? "SPUs" : "PPU",
					 paused_ ? " (paused)" : "");
		y = t.printf(0, y, "bodies %u, asleep %u  pairs %u  contacts %u  hits %u", p.bodies, p.asleep, p.pairs, p.contacts, world_.hitCount());
		if (seen)
			y = t.printf(0, y, "looking at body %u, %.2f m away", hit.body & 0xffff, kLook * hit.fraction);
#ifdef NUCLEUS_PROFILE
		if (onSpus_)
			y = t.printf(0, y, "a step: SPUs %.2f ms (solver %.2f), PPU %.2f ms, of it waiting %.2f", p.spuMs, p.solveMs,
						 p.ppuMs, p.waitMs);
		else
			y = t.printf(0, y, "a step: PPU %.2f ms", p.ppuMs);
#endif
		t.print(0, y, "LEFT/RIGHT: scene  X: ball  O: start over  TRI: SPUs / PPU  SQ: pause  START: quit");
	}

private:
	struct Body {
		BodyId id = kNoBody;
		SceneNode *node = nullptr;
	};

	// Adds the body with a node to show it.
	bool add(PhysicsBody b, const Material &material)
	{
		if (count_ == kBodies)
			return false;
		Body &slot = shownBodies_[count_];
		slot.node = scene_.createNode();
		if (!slot.node)
			return false;
		const bool sphere = b.shape == PhysicsShape::Sphere, capsule = b.shape == PhysicsShape::Capsule;
		slot.node->setRenderable(sphere ? &sphere_ : capsule ? &capsule_ : &cube_, &material);
		slot.node->setScale(capsule ? Vector3(b.size.getX()) : b.size);
		b.node = slot.node;
		slot.id = world_.add(b);
		if (slot.id == kNoBody) {
			scene_.destroyNode(slot.node);
			slot.node = nullptr;
			return false;
		}
		++count_;
		return true;
	}

	bool addBox(const Point3 &at, const Vector3 &half, u32 color)
	{
		PhysicsBody b = PhysicsBody::box(half, 800.0f * 8.0f * half.getX() * half.getY() * half.getZ());
		b.position = at;
		return add(b, colorMat_[color % kColors]);
	}

	void restart(u32 which, bool spus)
	{
		if (!ok(start(which, spus)))
			quit();
	}

	// Empties the world and fills it with the scene.
	Result start(u32 which, bool spus)
	{
		world_.release();
		for (u32 i = 0; i < count_; ++i)
			scene_.destroyNode(shownBodies_[i].node);
		count_ = balls_ = 0;
		firstBall_ = 0;
		shown_ = which;
		onSpus_ = spus;

		PhysicsConfig config;
		config.maxBodies = kBodies;
		config.maxPairs = 12288;
		config.jobs = spus ? &physicsJobs_ : nullptr;
		const Result r = world_.init(config);
		if (!ok(r))
			return r;
		world_.add(PhysicsBody::plane(Vector3(0.0f, 1.0f, 0.0f), Point3(0.0f)));
		bool all = true;
		if (which == 0) {
			for (u32 row = 0; row < 10; ++row)
				for (u32 i = 0; i < 12; ++i)
					all &= addBox(Point3(-5.5f + static_cast<f32>(i) + (row % 2 ? 0.15f : -0.15f),
										 0.25f + 0.5f * static_cast<f32>(row), 0.0f),
								  Vector3(0.49f, 0.25f, 0.25f), row + i);
		} else if (which == 1) {
			for (u32 row = 0; row < 15; ++row)
				for (u32 i = 0; i < 15 - row; ++i)
					all &= addBox(Point3(0.88f * (static_cast<f32>(i) + 0.5f * static_cast<f32>(row) - 7.0f),
										 0.4f + 0.8f * static_cast<f32>(row), 0.0f),
								  Vector3(0.4f), row);
		} else {
			const u32 many = kFalling[which], row = which == kStorm ? 11 : 8;	// a row's bodies
			const f32 pit = which == kStorm ? kStormPit : kPit, layer = which == kCapsules ? 2.0f : 1.3f;
			for (u32 i = 0; i < 4; ++i) {
				const f32 side = i % 2 ? 1.0f : -1.0f;
				const bool x = i < 2;
				PhysicsBody wall = PhysicsBody::box(x ? Vector3(0.25f, kPitWall, pit + 0.5f) : Vector3(pit + 0.5f, kPitWall, 0.25f),
													0.0f);
				wall.position = Point3(x ? side * (pit + 0.25f) : 0.0f, kPitWall, x ? 0.0f : side * (pit + 0.25f));
				all &= add(wall, wallMat_);
			}
			seed_ = 11;
			for (u32 i = 0; i < many; ++i) {
				Point3 at(1.0f - pit + 1.7f * static_cast<f32>(i % row), 1.0f + layer * static_cast<f32>(i / (row * row)),
								1.0f - pit + 1.7f * static_cast<f32>(i / row % row));
				PhysicsBody b = i % 4 == 0 ? PhysicsBody::sphere(random(0.25f, 0.45f), 200.0f)
										   : PhysicsBody::box(Vector3(random(0.25f, 0.45f), random(0.25f, 0.45f), random(0.25f, 0.45f)), 200.0f);
				if (which == kCapsules && i % 4 != 3) {		// every fourth stays a box, or a ball
					// a person, each layer's elsewhere, and none right above another: they would balance
					const bool upright = i % 4 == 1 && (i / 4 + i / 64) % 4 == 1;
					at += Vector3(random(-0.15f, 0.15f), 0.0f, random(-0.15f, 0.15f));
					const f32 radius = upright ? 0.3f : random(kThinnest, 0.25f);
					b = i % 8 == 0 ? PhysicsBody::sphere(random(0.25f, 0.45f), 200.0f)
								   : PhysicsBody::capsule(radius, kCapsuleLength * radius, upright ? 80.0f : 200.0f);
					b.upright = upright;
				}
				b.position = at;
				if (!b.upright)
					b.rotation = Quat(random(-1.0f, 1.0f), random(-1.0f, 1.0f), random(-1.0f, 1.0f), 1.0f);
				all &= add(b, colorMat_[i % kColors]);
			}
		}
		firstBall_ = count_;
		return all ? Result::Ok : Result::ErrOutOfMemory;
	}

	void throwBall(const Point3 &from, const Vector3 &velocity)
	{
		PhysicsBody b = PhysicsBody::sphere(0.45f, 900.0f);
		b.position = from;
		b.velocity = velocity;
		b.restitution = 0.2f;
		const Material &m = colorMat_[balls_ % kColors];
		if (balls_ < kBalls) {
			if (add(b, m))
				++balls_;
			return;
		}
		Body &oldest = shownBodies_[firstBall_ + balls_ % kBalls];
		world_.remove(oldest.id);
		b.node = oldest.node;
		oldest.id = world_.add(b);
		++balls_;
	}

	f32 random(f32 from, f32 to)
	{
		seed_ = seed_ * 1664525u + 1013904223u;
		return from + (to - from) * static_cast<f32>(seed_ >> 8) / 16777216.0f;
	}

	// --bench: one step a frame, whatever the frame takes.
	void benchStep()
	{
		if (benchStep_ == kBenchSteps) {
			benchReport();
			benchStep_ = 0;
			sums_ = Sums();
			const bool wasSpus = onSpus_;
			if (shown_ + 1 == kScenes) {
				printf("physics: done\n");
				quit();
				return;
			}
			restart(wasSpus ? shown_ : shown_ + 1, !wasSpus);
		}
		if (shown_ == 0 && benchStep_ == kBenchSteps / 3)
			throwBall(Point3(1.0f, 2.5f, 12.0f), Vector3(0.0f, 1.0f, -22.0f));
		world_.step(1.0f / 60.0f);
		++benchStep_;
		const PhysicsStats &p = world_.stats();
		sums_.add(0, p.ppuMs);
		if (onSpus_ && benchStep_ > 1) {	// the first step has no result yet
			sums_.add(1, p.waitMs);
			sums_.add(2, p.spuMs);
			sums_.add(3, p.solveMs);
			sums_.add(4, p.pairsMs);
			sums_.add(5, p.contactsMs);
		}
		if (benchStep_ > 2) {	// the frame before this one
			const RenderStats &r = renderer().lastFrameStats();
			sums_.add(6, cpuMs());
			sums_.add(7, r.bufferWaitMs);
			sums_.add(8, nodesMs_);
			sums_.bufferWaits = r.bufferWaits;
			sums_.draws = r.drawCalls;
		}
		sums_.pairs = p.pairs > sums_.pairs ? p.pairs : sums_.pairs;
		sums_.contacts = p.contacts > sums_.contacts ? p.contacts : sums_.contacts;
		sums_.dropped += p.dropped;
	}

	void benchReport()
	{
		world_.finish();
		f32 sunk = 0.0f, fastest = 0.0f, mean = 0.0f, apart = 0.0f;
		const f32 thin = shown_ == kCapsules ? kThinnest : 0.25f;
		u32 lost = 0;
		for (u32 i = 0; i < count_; ++i) {
			const Body &b = shownBodies_[i];
			const Point3 at = world_.position(b.id);
			const f32 speed = length(world_.velocity(b.id));
			const f32 y = at.getY();
			// Nothing is thinner either way: its centre is at least as high.
			sunk = thin - y > sunk ? thin - y : sunk;
			lost += !(y > 0.0f && y < 30.0f && length(Vector3(at)) < 100.0f);
			fastest = speed > fastest ? speed : fastest;
			mean += speed / static_cast<f32>(count_);
			if (onSpus_)
				places_[i] = Vector3(at);
			else
				apart = length(Vector3(at) - places_[i]) > apart ? static_cast<f32>(length(Vector3(at) - places_[i])) : apart;
		}
		printf("physics: %s %s: bodies %u pairs %u contacts %u dropped %u asleep %u\n", kSceneNames[shown_], onSpus_ ? "spu" : "ppu",
			   count_, sums_.pairs, sums_.contacts, sums_.dropped, world_.stats().asleep);
		printf("physics: %s %s: ppu %.2f ms (most %.2f)", kSceneNames[shown_], onSpus_ ? "spu" : "ppu", sums_.mean(0), sums_.most[0]);
		if (onSpus_)
			printf(" wait %.2f (%.2f) spus %.2f (%.2f) solver %.2f (%.2f) pairs %.2f (%.2f) contacts %.2f (%.2f)",
				   sums_.mean(1), sums_.most[1], sums_.mean(2), sums_.most[2], sums_.mean(3), sums_.most[3], sums_.mean(4),
				   sums_.most[4], sums_.mean(5), sums_.most[5]);
		printf("\nphysics: %s %s: lost %u sunk %.4f m speed %.4f m/s (fastest %.4f)", kSceneNames[shown_], onSpus_ ? "spu" : "ppu",
			   lost, sunk, mean, fastest);
		if (!onSpus_)
			printf(" farthest from the SPUs' %.4f m", apart);
		printf("\n");
		printf("physics: %s %s: frame: cpu %.2f ms (most %.2f), of it nodes %.2f; waiting for the command buffer %.2f (%.2f), parts of it %u; "
			   "draws %u\n", kSceneNames[shown_], onSpus_ ? "spu" : "ppu", sums_.mean(6), sums_.most[6], sums_.mean(8),
			   sums_.mean(7), sums_.most[7], sums_.bufferWaits, sums_.draws);
		if (onSpus_)
			benchRays();
		screenshot();
	}

	// Lines across the scene, from one side to the other.
	void benchRays()
	{
		constexpr u32 kRays = 512;
		static Point3 from[kRays], to[kRays];
		for (u32 i = 0; i < kRays; ++i) {
			from[i] = Point3(random(-12.0f, 12.0f), random(0.5f, 6.0f), 14.0f);
			to[i] = Point3(random(-12.0f, 12.0f), random(-1.0f, 4.0f), -14.0f);
		}
		u32 hits = 0;
		u64 most = 0;
		const u64 start = Clock::now();
		for (u32 i = 0; i < kRays; ++i) {
			PhysicsRayHit hit;
			const u64 before = Clock::now();
			hits += world_.rayCast(from[i], to[i], hit) ? 1 : 0;
			const u64 took = Clock::now() - before;
			most = took > most ? took : most;
		}
		printf("physics: %s: a line takes %.4f ms (most %.4f), %u of %u hit\n", kSceneNames[shown_],
			   Clock::toSeconds(Clock::now() - start) * 1000.0 / kRays, Clock::toSeconds(most) * 1000.0, hits, kRays);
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
		snprintf(path, sizeof(path), "%snucleus-physics-%s-%s.png", dir_, kSceneNames[shown_], onSpus_ ? "spu" : "ppu");
		printf("screenshot: %s %s\n", path, file && png::writeFile(path, file, size) ? "written" : "failed");
		free(file);
	}

	// Times over a run: ppu, wait, spus, solver, pairs, contacts; the frame's cpu, its wait for the
	// command buffer, updateNodes().
	struct Sums {
		f32 sum[9] = {}, most[9] = {};
		u32 n[9] = {};
		u32 pairs = 0, contacts = 0, dropped = 0;
		u32 draws = 0, bufferWaits = 0;	// the last frame's
		void add(u32 k, f32 v)
		{
			sum[k] += v;
			most[k] = v > most[k] ? v : most[k];
			++n[k];
		}
		f32 mean(u32 k) const { return n[k] ? sum[k] / static_cast<f32>(n[k]) : 0.0f; }
	};

	SpuJobs jobs_, physicsJobs_;	// before the world: destroyed after it
	PhysicsWorld world_;
	Scene scene_;
	Camera camera_;
	FlyCameraController fly_;
	ShaderProgram lit_;
	Mesh cube_, sphere_, capsule_, plane_;
	Texture checker_;
	Material floorMat_, wallMat_, markMat_, colorMat_[kColors];
	SceneNode *mark_ = nullptr;	// where the camera's line ends
	Body shownBodies_[kBodies];
	Vector3 places_[kBodies];	// --bench: the SPUs' result
	u32 count_ = 0;				// in shownBodies_
	u32 balls_ = 0;				// thrown so far
	u32 firstBall_ = 0;
	u32 shown_ = 0;
	u32 seed_ = 1;
	bool onSpus_ = true;
	bool paused_ = false;
	bool bench_ = false;
	u32 benchStep_ = 0;
	f32 nodesMs_ = 0.0f;
	Sums sums_;
	const char *dir_ = "/app_home/";
};

} // namespace

int main(int argc, const char **argv)
{
	static PhysicsDemo demo;
	for (int i = 1; i < argc; ++i) {
		if (strcmp(argv[i], "--bench") == 0)
			demo.setBench();
		else
			demo.setDir(argv[i]);
	}
	return demo.run();
}
