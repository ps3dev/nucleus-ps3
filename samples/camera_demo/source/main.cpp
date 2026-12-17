// camera_demo — milestone 5: directional and point lights, per-pixel diffuse + specular.
//   A row of the six primitives, a parent/child "orrery" (sun -> planet -> moon) and a wide
//   field of cubes, lit by a directional light and four point lights: three coloured lights
//   circle the row (small unlit spheres show where they are), the fourth sits in the sun.
//
//   Left stick: move the orbit target   Right stick: orbit   L1 / R1: zoom
//   Circle: directional light   Cross: point lights   D-pad up/down: shininess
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

enum MeshId { MeshCube, MeshPlane, MeshSphere, MeshCylinder, MeshCone, MeshTorus, MeshFloor, MeshMarker, MeshCount };

// The three point lights circling the row of shapes.
constexpr u32 kOrbitLights = 3;
const Color kOrbitLightColors[kOrbitLights] = {
	Color(1.0f, 0.25f, 0.2f), Color(0.25f, 1.0f, 0.3f), Color(0.3f, 0.45f, 1.0f),
};
constexpr u32 kSunLight = 3;	// point light index inside the sun

class CameraDemo : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.08f, 0.08f, 0.12f);

		// Built-in shaders are compiled offline and linked into the library: no compile here.
		Result r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r))
			r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r))
			r = createMeshes();
		if (ok(r))
			r = scene_.init(512, 512);
		if (!ok(r))
			return r;

		floorMat_.shader = &lit_;
		floorMat_.diffuse = Color(0.5f, 0.52f, 0.55f);
		floorMat_.specular = Color(0.15f, 0.15f, 0.15f);
		floorMat_.shininess = 16.0f;
		shapeMat_.shader = &lit_;
		shapeMat_.diffuse = Color(0.85f, 0.85f, 0.85f);
		shapeMat_.specular = Color(0.9f, 0.9f, 0.9f);
		shapeMat_.shininess = shininess_;
		warmMat_.shader = &lit_;
		warmMat_.diffuse = Color(1.0f, 0.75f, 0.45f);
		coolMat_.shader = &lit_;
		coolMat_.diffuse = Color(0.55f, 0.75f, 1.0f);
		sunMat_.shader = &unlit_;
		sunMat_.diffuse = Color(1.0f, 0.8f, 0.4f);
		for (u32 i = 0; i < kOrbitLights; ++i) {
			markerMat_[i].shader = &unlit_;
			markerMat_[i].diffuse = kOrbitLightColors[i];
		}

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
		lit_.release();
		unlit_.release();
	}

	void onUpdate(f32 dt) override
	{
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (in.pressed(BtnSquare))
			paused_ = !paused_;
		if (in.pressed(BtnCircle))
			scene_.lighting().directional.enabled = !scene_.lighting().directional.enabled;
		if (in.pressed(BtnCross)) {
			pointLightsOn_ = !pointLightsOn_;
			for (PointLight &p : scene_.lighting().points)
				p.enabled = pointLightsOn_;
			for (SceneNode *m : markers_)
				m->setVisible(pointLightsOn_);
		}
		if (in.held(BtnUp))
			shininess_ *= 1.0f + 1.5f * dt;
		if (in.held(BtnDown))
			shininess_ /= 1.0f + 1.5f * dt;
		shininess_ = shininess_ < 2.0f ? 2.0f : shininess_ > 256.0f ? 256.0f : shininess_;
		shapeMat_.shininess = shininess_;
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
		y = t.print(0, y, "nucleus camera_demo - milestone 5 (directional + point lights)");
		t.setColor(1.0f, 1.0f, 1.0f);
		const SceneStats &st = scene_.stats();
		y = t.printf(0, y, "nodes %u  candidates %u  culled %u  drawn %u  dropped %u",
					 st.nodes, st.candidates, st.culled, st.drawn, st.dropped);
		y = t.printf(0, y, "directional %s  point lights %s  shininess %.0f",
					 scene_.lighting().directional.enabled ? "on" : "off", pointLightsOn_ ? "on" : "off",
					 shininess_);
		y = t.printf(0, y, "target (%.1f %.1f)  yaw %.0f  pitch %.0f  dist %.1f  cull %s%s",
					 targetX_, targetZ_, radToDeg(yaw_), radToDeg(pitch_), distance_,
					 cullModeName(renderer().cullMode()), paused_ ? "  [paused]" : "");
		t.setColor(0.7f, 0.7f, 0.7f);
		y = t.print(0, y, "L stick: move  R stick: orbit  L1/R1: zoom  O: directional  X: point lights");
		t.print(0, y, "UP/DOWN: shininess  TRI: cull  SQ: pause  START: quit");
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
		// Lights are evaluated per pixel, so the floor needs no tessellation for them.
		if (ok(r)) r = Primitives::createPlane(meshes_[MeshFloor], 160.0f, 160.0f, 16, 16);
		if (ok(r)) r = Primitives::createSphere(meshes_[MeshMarker], 0.12f, 12, 8);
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
		sun_->setRenderable(&meshes_[MeshSphere], &sunMat_);	// unlit: it is the light source
		planet_->setPosition(Vector3(2.0f, 0.0f, 0.0f));
		planet_->setScale(0.5f);
		planet_->setRenderable(&meshes_[MeshTorus], &coolMat_);
		moon_->setPosition(Vector3(1.2f, 0.0f, 0.0f));
		moon_->setScale(0.5f);
		moon_->setRenderable(&meshes_[MeshCone], &shapeMat_);

		// Lights. The directional light comes from above, slightly from the front left.
		Lighting &lighting = scene_.lighting();
		lighting.ambient = Color(0.06f, 0.06f, 0.08f);
		lighting.directional.direction = Vector3(0.35f, -1.0f, -0.45f);
		lighting.directional.color = Color(1.0f, 0.95f, 0.85f);
		lighting.directional.intensity = 0.6f;

		// Each orbit light follows a marker node, so moving the node moves the light.
		for (u32 i = 0; i < kOrbitLights; ++i) {
			markers_[i] = scene_.createNode();
			if (!markers_[i])
				return Result::ErrOutOfMemory;
			markers_[i]->setRenderable(&meshes_[MeshMarker], &markerMat_[i]);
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
	ShaderProgram lit_;
	Mesh meshes_[MeshCount];
	Material floorMat_;
	Material shapeMat_;
	Material warmMat_;
	Material coolMat_;
	Material sunMat_;
	Material markerMat_[kOrbitLights];

	Scene scene_;
	SceneNode *spinners_[6] = {};
	SceneNode *sun_ = nullptr;
	SceneNode *planet_ = nullptr;
	SceneNode *moon_ = nullptr;
	SceneNode *markers_[kOrbitLights] = {};

	Camera camera_;
	f32 yaw_ = degToRad(25.0f);
	f32 pitch_ = degToRad(25.0f);
	f32 distance_ = 16.0f;
	f32 targetX_ = 0.0f;
	f32 targetZ_ = 0.0f;
	f32 time_ = 0.0f;
	f32 shininess_ = 32.0f;
	bool pointLightsOn_ = true;
	bool paused_ = false;
};

} // namespace

int main(int, const char **)
{
	CameraDemo demo;
	return demo.run();
}
