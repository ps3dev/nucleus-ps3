// camera_demo — milestone 4: scene graph, materials, all primitives, render queue, culling.
//   A row of the six primitives, a parent/child "orrery" (sun -> planet -> moon), a 12x12 field
//   of cubes spread wide so frustum culling has work, all drawn through Scene::render.
//   Shapes use the normal-visualisation shader (colour = view-space normal) until lighting lands.
//
//   Left stick: move the orbit target   Right stick: orbit   L1 / R1: zoom
//   Triangle: cycle cull mode   Square: pause animation   Select: stats   Start: quit

#include <math.h>
#include <stdio.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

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

enum MeshId { MeshCube, MeshPlane, MeshSphere, MeshCylinder, MeshCone, MeshTorus, MeshFloor, MeshCount };

class CameraDemo : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.08f, 0.08f, 0.12f);

		Result r = unlit_.compile("unlit", BuiltinShaders::kUnlitVertex, BuiltinShaders::kUnlitFragment);
		if (ok(r))
			r = normals_.compile("normals", BuiltinShaders::kNormalsVertex, BuiltinShaders::kNormalsFragment);
		if (ok(r))
			r = createMeshes();
		if (ok(r))
			r = scene_.init(512, 512);
		if (!ok(r))
			return r;

		floorMat_.shader = &unlit_;
		floorMat_.diffuse = Color(0.22f, 0.24f, 0.28f);
		shapeMat_.shader = &normals_;
		warmMat_.shader = &normals_;
		warmMat_.diffuse = Color(1.0f, 0.75f, 0.45f);
		coolMat_.shader = &normals_;
		coolMat_.diffuse = Color(0.55f, 0.75f, 1.0f);

		r = buildScene();
		if (!ok(r))
			return r;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		updateCamera();
		return Result::Ok;
	}

	void onShutdown() override
	{
		scene_.release();
		for (Mesh &m : meshes_)
			m.release();
		normals_.release();
		unlit_.release();
	}

	void onUpdate(f32 dt) override
	{
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (in.pressed(BtnSquare))
			paused_ = !paused_;
		if (in.pressed(BtnTriangle)) {
			const CullMode m = renderer().cullMode();
			renderer().setCullMode(m == CullMode::Back ? CullMode::Front
								   : m == CullMode::Front ? CullMode::None : CullMode::Back);
		}

		// Orbit camera around a movable target.
		const Stick l = in.leftStick();
		const Stick r = in.rightStick();
		yaw_ -= r.x * degToRad(90.0f) * dt;
		pitch_ += r.y * degToRad(90.0f) * dt;
		const f32 limit = degToRad(85.0f);
		pitch_ = pitch_ > limit ? limit : pitch_ < -limit ? -limit : pitch_;
		if (in.held(BtnL1)) distance_ += 10.0f * dt;
		if (in.held(BtnR1)) distance_ -= 10.0f * dt;
		distance_ = distance_ < 2.0f ? 2.0f : distance_ > 80.0f ? 80.0f : distance_;

		// Move the target in the camera's ground plane.
		const f32 speed = 12.0f * dt;
		const f32 s = sinf(yaw_), c = cosf(yaw_);
		targetX_ += (l.x * c - l.y * s) * speed;
		targetZ_ += (-l.x * s - l.y * c) * speed;
		updateCamera();

		if (!paused_)
			animate(dt);
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);

		DebugText &t = debugText();
		const s32 line = t.lineHeight();
		s32 y = 2 * line;
		t.setColor(0.6f, 0.9f, 1.0f);
		y = t.print(0, y, "nucleus camera_demo - milestone 4 (scene, materials, culling)");
		t.setColor(1.0f, 1.0f, 1.0f);
		const SceneStats &st = scene_.stats();
		y = t.printf(0, y, "nodes %u  candidates %u  culled %u  drawn %u  dropped %u",
					 st.nodes, st.candidates, st.culled, st.drawn, st.dropped);
		y = t.printf(0, y, "target (%.1f %.1f)  yaw %.0f  pitch %.0f  dist %.1f  cull %s%s",
					 targetX_, targetZ_, radToDeg(yaw_), radToDeg(pitch_), distance_,
					 cullModeName(renderer().cullMode()), paused_ ? "  [paused]" : "");
		t.setColor(0.7f, 0.7f, 0.7f);
		t.print(0, y, "L stick: move  R stick: orbit  L1/R1: zoom  TRI: cull  SQ: pause  START: quit");
	}

private:
	Result createMeshes()
	{
		Result r = Primitives::createCube(meshes_[MeshCube], 1.0f);
		if (ok(r)) r = Primitives::createPlane(meshes_[MeshPlane], 1.2f, 1.2f, 4, 4);
		if (ok(r)) r = Primitives::createSphere(meshes_[MeshSphere], 0.6f, 32, 20);
		if (ok(r)) r = Primitives::createCylinder(meshes_[MeshCylinder], 0.45f, 1.2f, 32);
		if (ok(r)) r = Primitives::createCone(meshes_[MeshCone], 0.55f, 1.2f, 32);
		if (ok(r)) r = Primitives::createTorus(meshes_[MeshTorus], 0.45f, 0.18f, 40, 20);
		if (ok(r)) r = Primitives::createPlane(meshes_[MeshFloor], 160.0f, 160.0f, 16, 16);
		return r;
	}

	Result buildScene()
	{
		SceneNode *floor = scene_.createNode();
		if (!floor)
			return Result::ErrOutOfMemory;
		floor->setPosition(Vector3(0.0f, -1.0f, 0.0f));
		floor->setRenderable(&meshes_[MeshFloor], &floorMat_);

		// Row of the six primitives.
		const MeshId row[6] = { MeshCube, MeshPlane, MeshSphere, MeshCylinder, MeshCone, MeshTorus };
		for (u32 i = 0; i < 6; ++i) {
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			n->setPosition(Vector3((static_cast<f32>(i) - 2.5f) * 2.0f, 0.0f, 0.0f));
			n->setRenderable(&meshes_[row[i]], &shapeMat_);
			spinners_[i] = n;
		}

		// Orrery: the moon inherits the planet's orbit, which inherits the sun's spin.
		sun_ = scene_.createNode();
		planet_ = sun_ ? scene_.createNode(sun_) : nullptr;
		moon_ = planet_ ? scene_.createNode(planet_) : nullptr;
		if (!moon_)
			return Result::ErrOutOfMemory;
		sun_->setPosition(Vector3(0.0f, 1.5f, -8.0f));
		sun_->setScale(2.0f);
		sun_->setRenderable(&meshes_[MeshSphere], &warmMat_);
		planet_->setPosition(Vector3(2.0f, 0.0f, 0.0f));
		planet_->setScale(0.5f);
		planet_->setRenderable(&meshes_[MeshTorus], &coolMat_);
		moon_->setPosition(Vector3(1.2f, 0.0f, 0.0f));
		moon_->setScale(0.5f);
		moon_->setRenderable(&meshes_[MeshCone], &shapeMat_);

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
	}

	void updateCamera()
	{
		const Point3 target(targetX_, 0.0f, targetZ_);
		const Vector3 offset(distance_ * cosf(pitch_) * sinf(yaw_),
							 distance_ * sinf(pitch_),
							 distance_ * cosf(pitch_) * cosf(yaw_));
		camera_.lookAt(target + offset, target);
	}

	ShaderProgram unlit_;
	ShaderProgram normals_;
	Mesh meshes_[MeshCount];
	Material floorMat_;
	Material shapeMat_;
	Material warmMat_;
	Material coolMat_;

	Scene scene_;
	SceneNode *spinners_[6] = {};
	SceneNode *sun_ = nullptr;
	SceneNode *planet_ = nullptr;
	SceneNode *moon_ = nullptr;

	Camera camera_;
	f32 yaw_ = degToRad(25.0f);
	f32 pitch_ = degToRad(25.0f);
	f32 distance_ = 16.0f;
	f32 targetX_ = 0.0f;
	f32 targetZ_ = 0.0f;
	f32 time_ = 0.0f;
	bool paused_ = false;
};

} // namespace

int main(int, const char **)
{
	CameraDemo demo;
	return demo.run();
}
