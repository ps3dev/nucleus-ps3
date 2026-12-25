// particles: a fountain of sparks and a column of smoke, simulated on the SPUs.
// A ParticleSystem has one emitter, which may change at any time, and bursts anywhere. The scene runs
// its jobs and draws it, after everything else.
//
// Left stick: move the fountain   Cross (hold): more sparks   Circle: clear   Square: smoke sorted / not
// R1: a burst             Start: quit

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class Particles : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.05f, 0.05f, 0.08f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r)) r = BuiltinShaders::load(unlitSoft_, BuiltinShaders::Id::UnlitSoft);
		if (ok(r)) r = Primitives::createPlane(floor_, 30.0f, 30.0f);
		if (ok(r)) r = Textures::createParticle(sprite_, 64);
		if (ok(r)) r = scene_.init(16, 16);
		if (ok(r)) r = jobs_.init();
		if (!ok(r))
			return r;

		floorMaterial_.shader = &lit_;
		floorMaterial_.diffuse = Color(0.4f, 0.4f, 0.45f);
		SceneNode *floor = scene_.createNode();
		if (!floor)
			return Result::ErrOutOfMemory;
		floor->setRenderable(&floor_, &floorMaterial_);

		// Sparks: additive, so their order does not matter.
		sparkMaterial_.shader = &unlit_;
		sparkMaterial_.diffuseMap = &sprite_;
		sparkMaterial_.blend = BlendMode::Additive;
		sparkMaterial_.doubleSided = true;
		r = sparks_.init(renderer(), jobs_, 4096, &sparkMaterial_);
		if (!ok(r))
			return r;
		ParticleSystem::Emitter &s = sparks_.emitter();
		s.direction = Vector3(0.0f, 1.0f, 0.0f);
		s.speedMin = 4.0f;
		s.speedMax = 6.0f;
		s.lifeMin = 1.0f;
		s.lifeMax = 2.0f;
		s.sizeStart = 0.05f;
		s.sizeEnd = 0.02f;
		s.colorStart = Color(1.0f, 0.8f, 0.4f);
		s.colorEnd = Color(1.0f, 0.2f, 0.05f, 0.0f);
		s.planes[0] = ParticleSystem::plane(Vector3(0.0f, 1.0f, 0.0f), Point3(0.0f));	// bounce off the floor
		s.planeCount = 1;

		// Smoke: blended, and soft where it touches the floor (the UnlitSoft shader). Blended
		// particles are drawn from the farthest to the nearest: with dark puffs among light ones the
		// order shows (Square: without).
		smokeMaterial_ = sparkMaterial_;
		smokeMaterial_.shader = &unlitSoft_;
		smokeMaterial_.blend = BlendMode::AlphaBlend;
		r = smoke_.init(renderer(), jobs_, 512, &smokeMaterial_);
		if (!ok(r))
			return r;
		smoke_.setSoftness(0.4f);
		ParticleSystem::Emitter &m = smoke_.emitter();
		m.position = Point3(3.0f, 0.1f, -1.0f);
		m.radius = 0.2f;
		m.speedMin = 0.4f;
		m.speedMax = 0.8f;
		m.rate = 60.0f;
		m.lifeMin = 3.0f;
		m.lifeMax = 5.0f;
		m.gravity = Vector3(0.1f, 0.2f, 0.0f);	// rises and drifts
		m.sizeStart = 0.2f;
		m.sizeEnd = 0.8f;
		m.colorStart = Color(0.12f, 0.1f, 0.1f, 0.7f);
		m.colorEnd = Color(0.9f, 0.9f, 0.9f, 0.0f);

		if (!scene_.addParticles(&sparks_) || !scene_.addParticles(&smoke_))
			return Result::ErrOutOfMemory;
		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 2.5f, 7.0f), Point3(0.0f, 1.2f, 0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCircle))
			sparks_.clear();
		if (input().pressed(BtnSquare))
			smoke_.setSorted(!smoke_.sorted());
		const Stick stick = input().leftStick();
		ParticleSystem::Emitter &e = sparks_.emitter();
		e.position += Vector3(stick.x, 0.0f, -stick.y) * (4.0f * dt);
		e.rate = input().held(BtnCross) ? 2000.0f : 500.0f;
		if (input().pressed(BtnR1)) {
			ParticleSystem::Source s;	// looks like the other sparks, but starts elsewhere
			s.position = Point3(-3.0f, 2.5f, 0.0f);
			s.spread = 10.0f;			// in all directions
			s.speedMin = 1.0f;
			s.speedMax = 3.0f;
			sparks_.burst(400, s);
		}
		sparks_.update(dt);	// without it they stand still
		smoke_.update(dt);
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
		debugText().printf(0, 2 * debugText().lineHeight(), "%u sparks, %u puffs of smoke, %s", sparks_.alive(),
						   smoke_.alive(), smoke_.sorted() ? "sorted" : "not sorted");
	}

	void onShutdown() override
	{
		scene_.release();	// it no longer names the systems
		smoke_.release();
		sparks_.release();
		jobs_.release();
		sprite_.release();
		floor_.release();
		unlitSoft_.release();
		unlit_.release();
		lit_.release();
	}

private:
	SpuJobs jobs_;
	ShaderProgram lit_, unlit_, unlitSoft_;
	Mesh floor_;
	Texture sprite_;
	Material floorMaterial_, sparkMaterial_, smokeMaterial_;
	ParticleSystem sparks_, smoke_;
	Scene scene_;
	Camera camera_;
};

int main(int, const char **)
{
	static Particles example;
	return example.run();
}
