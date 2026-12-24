// physics: crates to knock over, and a ray that finds what the camera looks at.
// PhysicsWorld moves bodies in fixed steps; onFixedUpdate() is the place for them. Each body moves
// the scene node it was given. The steps run on the SPUs here; without PhysicsConfig::jobs the PPU
// does them.
//
// Left / right stick: fly   Cross: throw a ball   Circle: start over   Start: quit

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class Physics : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.55f, 0.66f, 0.8f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = Primitives::createCube(cube_);
		if (ok(r)) r = Primitives::createSphere(sphere_, kBallRadius, 16, 10);
		if (ok(r)) r = Primitives::createPlane(floor_, 60.0f, 60.0f);
		if (ok(r)) r = scene_.init(128, 128);
		if (ok(r)) r = scene_.initShadows(renderer());
		if (ok(r)) r = jobs_.init();
		PhysicsConfig config;
		config.jobs = &jobs_;	// a scene with SPU jobs of its own needs a second queue here
		if (ok(r)) r = world_.init(config);
		if (!ok(r))
			return r;

		floorMaterial_.shader = &lit_;
		floorMaterial_.diffuse = Color(0.5f, 0.5f, 0.48f);
		crateMaterial_.shader = &lit_;
		crateMaterial_.diffuse = Color(0.75f, 0.5f, 0.25f);
		ballMaterial_.shader = &lit_;
		ballMaterial_.diffuse = Color(0.8f, 0.15f, 0.1f);

		SceneNode *floor = scene_.createNode();
		if (!floor)
			return Result::ErrOutOfMemory;
		floor->setRenderable(&floor_, &floorMaterial_);
		world_.add(PhysicsBody::plane(Vector3(0.0f, 1.0f, 0.0f), Point3(0.0f)));
		for (u32 i = 0; i < kCrates; ++i) {
			SceneNode *n = scene_.createNode();	// no parent: the body's place is the world's
			if (!n)
				return Result::ErrOutOfMemory;
			n->setRenderable(&cube_, &crateMaterial_);
			PhysicsBody body = PhysicsBody::box(Vector3(0.5f), 10.0f);	// half extents, kg
			body.position = cratePlace(i);
			body.node = n;
			crates_[i] = world_.add(body);
		}
		for (u32 i = 0; i < kBalls; ++i) {
			ballNodes_[i] = scene_.createNode();
			if (!ballNodes_[i])
				return Result::ErrOutOfMemory;
			ballNodes_[i]->setRenderable(&sphere_, &ballMaterial_);
			ballNodes_[i]->setVisible(false);
		}

		scene_.lighting().ambient = Color(0.3f, 0.32f, 0.36f);
		scene_.lighting().directional.castShadows = true;
		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		camera_.lookAt(Point3(2.5f, 3.0f, 12.0f), Point3(0.5f, 2.0f, 0.0f));
		fly_.setHome(camera_.position(), camera_.orientation());
		return Result::Ok;
	}

	void onFixedUpdate(f32 dt) override
	{
		world_.step(dt);
		// What met in the step: for sounds or damage.
		for (u32 i = 0; i < world_.hitCount(); ++i)
			if (world_.hits()[i].speed > hardest_)
				hardest_ = world_.hits()[i].speed;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCross))
			throwBall();
		if (input().pressed(BtnCircle))
			startOver();
		fly_.update(input(), dt, camera_);
	}

	void onRender(f32 alpha) override
	{
		world_.updateNodes(alpha);	// between the last two steps: smooth at any frame rate
		scene_.render(renderer(), camera_);

		DebugText &text = debugText();
		s32 y = 2 * text.lineHeight();
		text.setColor(0.1f, 0.1f, 0.15f);
		y = text.printf(0, y, "%u bodies, %u asleep, hardest hit %.1f m/s", world_.stats().bodies, world_.stats().asleep,
						hardest_);
		const f32 kReach = 50.0f;
		PhysicsRayHit hit;
		if (world_.rayCast(camera_.position(), camera_.position() + camera_.forward() * kReach, hit))
			text.printf(0, y, "looking at %s, %.1f m away", isCrate(hit.body) ? "a crate" : "something else",
						hit.fraction * kReach);
	}

	void onShutdown() override
	{
		world_.release();	// waits for its jobs
		jobs_.release();
		scene_.release();
		floor_.release();
		sphere_.release();
		cube_.release();
		lit_.release();
	}

private:
	static constexpr u32 kColumns = 6, kRows = 5, kCrates = kColumns * kRows;
	static constexpr u32 kBalls = 8;
	static constexpr f32 kBallRadius = 0.4f;

	static Point3 cratePlace(u32 i)
	{
		return Point3((static_cast<f32>(i % kColumns) - 2.5f) * 1.05f, 0.5f + static_cast<f32>(i / kColumns), 0.0f);
	}

	bool isCrate(BodyId id) const
	{
		for (BodyId c : crates_)
			if (c == id)
				return true;
		return false;
	}

	// The oldest ball goes, a new one flies where the camera looks.
	void throwBall()
	{
		BodyId &ball = balls_[nextBall_];
		SceneNode *node = ballNodes_[nextBall_];
		nextBall_ = (nextBall_ + 1) % kBalls;
		if (ball != kNoBody)
			world_.remove(ball);
		PhysicsBody body = PhysicsBody::sphere(kBallRadius, 20.0f);
		body.position = camera_.position() + camera_.forward();
		body.velocity = camera_.forward() * 18.0f;
		body.restitution = 0.3f;
		body.node = node;
		ball = world_.add(body);
		node->setVisible(ball != kNoBody);
	}

	void startOver()
	{
		for (u32 i = 0; i < kCrates; ++i) {
			world_.setTransform(crates_[i], cratePlace(i), Quat::identity());
			world_.setVelocity(crates_[i], Vector3(0.0f));
			world_.setAngularVelocity(crates_[i], Vector3(0.0f));
		}
		for (u32 i = 0; i < kBalls; ++i) {
			if (balls_[i] != kNoBody)
				world_.remove(balls_[i]);
			balls_[i] = kNoBody;
			ballNodes_[i]->setVisible(false);
		}
		hardest_ = 0.0f;
	}

	SpuJobs jobs_;
	PhysicsWorld world_;
	BodyId crates_[kCrates] = {};
	BodyId balls_[kBalls] = {};
	SceneNode *ballNodes_[kBalls] = {};
	u32 nextBall_ = 0;
	f32 hardest_ = 0.0f;

	ShaderProgram lit_;
	Mesh cube_, sphere_, floor_;
	Material floorMaterial_, crateMaterial_, ballMaterial_;
	Scene scene_;
	Camera camera_;
	FlyCameraController fly_;
};

int main(int, const char **)
{
	static Physics example;
	return example.run();
}
