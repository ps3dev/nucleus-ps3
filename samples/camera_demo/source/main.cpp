// camera_demo — gamepad fly camera in a lit scene.
//   A row of the six primitives, a parent/child "orrery" (sun -> planet -> moon) and a wide
//   field of cubes, lit by a directional light and twelve point lights (one additive pass
//   each, multi-pass forward): three coloured lights circle the row (small unlit spheres show
//   where they are), one sits in the sun and eight hover over the field of cubes.
//   The floor has a checker and the six primitives a grid texture (D-pad right: off/on), lit
//   in the base pass and every point light pass.
//   Transparency: an alpha-tested, double-sided fence behind the row (lit, point lights
//   included), three overlapping tinted glass panes in front of it (alpha blended, sorted back
//   to front) and an additive halo around each orbiting light.
//   The camera flies freely (FlyCameraController): yaw, pitch and roll about its own axes.
//   D-pad left switches the point lights between forward (a pass per light) and deferred
//   lighting (G-buffer, light buffer); the overlay shows the frame time of both.
//
//   Left stick: move / strafe   Right stick: yaw / pitch   L1 / R1: roll   L2 / R2: down / up
//   L3: boost   R3: reset camera   D-pad left: forward / deferred   D-pad right: textures
//   Circle: directional light   Cross: point lights   D-pad up/down: shininess
//   Triangle: cycle cull mode   Square: pause animation   Select: stats   Start: quit

#include <math.h>
#include <stdio.h>

#include <initializer_list>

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
			r = BuiltinShaders::load(litPoint_, BuiltinShaders::Id::LitPoint);
		if (ok(r))
			r = createMeshes();
		if (ok(r))
			r = Textures::createChecker(floorTex_, 256, 8, Color(1.0f, 1.0f, 1.0f), Color(0.6f, 0.6f, 0.62f));
		if (ok(r))
			r = Textures::createGrid(gridTex_, 256, 256, 32, 4, Color(1.0f, 1.0f, 1.0f), Color(0.2f, 0.3f, 0.55f));
		// Fence: opaque bars around fully transparent cells, cut out by the alpha test.
		if (ok(r))
			r = Textures::createGrid(fenceTex_, 128, 128, 32, 7, Color(0.0f, 0.0f, 0.0f, 0.0f),
									 Color(0.75f, 0.6f, 0.45f, 1.0f));
		if (ok(r))
			r = scene_.init(512, 512);
		if (ok(r))
			r = scene_.initDeferred(renderer());
		if (!ok(r))
			return r;

		floorMat_.shader = &lit_;
		floorMat_.diffuse = Color(0.5f, 0.52f, 0.55f);
		floorMat_.specular = Color(0.15f, 0.15f, 0.15f);
		floorMat_.shininess = 16.0f;
		floorMat_.uvTransform = Vector4(20.0f, 20.0f, 0.0f, 0.0f);	// 160 one-unit squares across
		shapeMat_.shader = &lit_;
		shapeMat_.diffuse = Color(0.85f, 0.85f, 0.85f);
		shapeMat_.specular = Color(0.9f, 0.9f, 0.9f);
		shapeMat_.shininess = shininess_;
		warmMat_.shader = &lit_;
		warmMat_.diffuse = Color(1.0f, 0.75f, 0.45f);
		coolMat_.shader = &lit_;
		coolMat_.diffuse = Color(0.55f, 0.75f, 1.0f);
		// Point lights: each lit material draws one additive pass per light that reaches it.
		for (Material *m : { &floorMat_, &shapeMat_, &warmMat_, &coolMat_ })
			m->lightShader = &litPoint_;
		fenceMat_.shader = &lit_;
		fenceMat_.lightShader = &litPoint_;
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
		for (u32 i = 0; i < kOrbitLights; ++i) {
			markerMat_[i].shader = &unlit_;
			markerMat_[i].diffuse = kOrbitLightColors[i];
			haloMat_[i].shader = &unlit_;
			haloMat_[i].diffuse = Color(kOrbitLightColors[i].r, kOrbitLightColors[i].g, kOrbitLightColors[i].b, 0.35f);
			haloMat_[i].blend = BlendMode::Additive;
		}

		applyTextures();
		r = buildScene();
		if (!ok(r))
			return r;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		// Start above and in front of the row of shapes, looking at it.
		camera_.lookAt(Point3(6.0f, 6.5f, 13.0f), Point3(0.0f, 0.0f, 0.0f));
		fly_.setHome(camera_.position(), camera_.orientation());
		return Result::Ok;
	}

	void onShutdown() override
	{
		scene_.release();
		gridTex_.release();
		fenceTex_.release();
		floorTex_.release();
		for (Mesh &m : meshes_)
			m.release();
		litPoint_.release();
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
		if (in.pressed(BtnLeft))
			scene_.setLightingMode(scene_.lightingMode() == LightingMode::Forward ? LightingMode::Deferred
																			  : LightingMode::Forward);
		if (in.pressed(BtnRight)) {
			texturesOn_ = !texturesOn_;
			applyTextures();
		}
		if (in.pressed(BtnCircle))
			scene_.lighting().directional.enabled = !scene_.lighting().directional.enabled;
		if (in.pressed(BtnCross)) {
			pointLightsOn_ = !pointLightsOn_;
			for (u32 i = 0; i < kFirstFieldLight + kFieldLights; ++i)	// the lights set up in init
				scene_.lighting().points[i].enabled = pointLightsOn_;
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

		fly_.update(in, dt, camera_);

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
		y = t.print(0, y, "nucleus camera_demo - fly camera, forward / deferred lights");
		t.setColor(1.0f, 1.0f, 1.0f);
		const SceneStats &st = scene_.stats();
		y = t.printf(0, y, "nodes %u  candidates %u  culled %u  drawn %u  dropped %u",
					 st.nodes, st.candidates, st.culled, st.drawn, st.dropped);
		y = t.printf(0, y, "directional %s  point lights %s  shininess %.0f  textures %s",
					 scene_.lighting().directional.enabled ? "on" : "off", pointLightsOn_ ? "on" : "off",
					 shininess_, texturesOn_ ? "on" : "off");
		const bool deferred = scene_.lightingMode() == LightingMode::Deferred;
		if (deferred) {
			y = t.printf(0, y, "DEFERRED  g-buffer draws %u  lights %u  forward light passes %u",
						 st.gbufferDraws, st.deferredLights, st.lightPasses);
			y = t.printf(0, y, "gpu scene %5.2f ms = g-buffer %5.2f + lights %5.2f + shading %5.2f", st.gpuTotalMs,
						 st.gpuGBufferMs, st.gpuLightsMs, st.gpuShadingMs);
		} else {
			y = t.printf(0, y, "FORWARD  light passes %u  light draws %u", st.lightPasses, st.lightDraws);
			y = t.printf(0, y, "gpu scene %5.2f ms", st.gpuTotalMs);
		}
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
		t.setColor(0.7f, 0.7f, 0.7f);
		y = t.print(0, y, "L stick: move  R stick: look  L1/R1: roll  L2/R2: down/up  L3: boost  R3: reset");
		y = t.print(0, y, "O: directional  X: point lights  UP/DOWN: shininess  LEFT: fwd/deferred  RIGHT: textures");
		t.print(0, y, "TRI: cull  SQ: pause  START: quit");
	}

private:
	void applyTextures()
	{
		floorMat_.diffuseMap = texturesOn_ ? &floorTex_ : nullptr;
		shapeMat_.diffuseMap = texturesOn_ ? &gridTex_ : nullptr;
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

	ShaderProgram unlit_;
	ShaderProgram lit_;
	ShaderProgram litPoint_;
	Mesh meshes_[MeshCount];
	Texture floorTex_;
	Texture gridTex_;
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
	bool pointLightsOn_ = true;
	bool texturesOn_ = true;
	bool paused_ = false;

};

} // namespace

int main(int, const char **)
{
	CameraDemo demo;
	return demo.run();
}
