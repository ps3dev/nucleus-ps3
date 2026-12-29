// model_demo — glTF 2.0 models converted at build time (tools/nmdlconv.py) and linked in.
//   house:    house.gltf with house.bin and tiles.jpg next to it: textured walls, a flat-shaded
//             roof (no normals in the file), a door placed by a node matrix and alpha-blended
//             glass windows; 4 nodes under "House"
//   tree:     tree.glb with its PNG inside: a trunk and crossed alpha-tested (MASK),
//             double-sided leaf quads with a clamping sampler; seven instances of one model
//   knot:     knot.gltf with its buffer as a data URI: a metallic gold torus knot, split into
//             3 meshes by a low --max-vertices, turning on a pedestal
//   windmill: windmill.glb: a node hierarchy with two glTF animations, played by two
//             AnimationPlayers: "Spin" turns the "Rotor" node (rotation keys, linear), whose four
//             blades share one mesh; "Lamp" bobs the unlit lamp on top (a cubic spline) and
//             makes it blink (scale, step keys)
//   tentacle: tentacle.glb: a skinned mesh (a tapering tube on a chain of 6 joints) drawn with
//             the skinned shaders; "Sway" rotates the joints and the tube bends with them; two
//             instances, each with its own AnimationPlayer
//   All lit by a directional light and three point lights circling the scene.
//
//   Left stick: move   Right stick: look   L1 / R1: roll   L2 / R2: down / up   L3: boost
//   R3: reset camera   Cross: point lights   Circle: normal maps   Triangle: sail speed
//   Square: pause   Start: quit

#include <math.h>
#include <stdio.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

#include "house_nmdl.h"
#include "knot_nmdl.h"
#include "tentacle_nmdl.h"
#include "tree_nmdl.h"
#include "windmill_nmdl.h"

SYS_PROCESS_PARAM(1001, 0x100000);

namespace {

using namespace nucleus;

constexpr u32 kLights = 3;
const Color kLightColors[kLights] = {
	Color(1.0f, 0.45f, 0.25f), Color(0.3f, 1.0f, 0.5f), Color(0.4f, 0.55f, 1.0f),
};
constexpr u32 kMaxWindmillNodes = 16;
constexpr u32 kMaxTentacleNodes = 16;
constexpr u32 kTentacles = 2;
const f32 kTentaclePlaces[kTentacles][5] = {	// x, z, scale, start time, speed
	{-0.8f, 4.0f, 1.0f, 0.0f, 1.0f},
	{1.0f, 5.2f, 0.7f, 1.2f, 1.4f},
};
constexpr u32 kTrees = 7;
const f32 kTreePlaces[kTrees][3] = {	// x, z, scale
	{-8.0f, -5.0f, 1.2f}, {-1.5f, -6.5f, 1.0f}, {7.5f, -4.5f, 1.3f}, {9.0f, 2.5f, 0.9f},
	{-9.5f, 3.0f, 1.1f}, {-4.0f, 6.0f, 0.8f}, {5.5f, 6.5f, 1.0f},
};

class ModelDemo : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.45f, 0.6f, 0.8f);

		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litPoint_, BuiltinShaders::Id::LitPoint);
		if (ok(r)) r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r)) r = BuiltinShaders::load(litSkinned_, BuiltinShaders::Id::LitSkinned);
		if (ok(r)) r = BuiltinShaders::load(litPointSkinned_, BuiltinShaders::Id::LitPointSkinned);
		if (ok(r)) r = BuiltinShaders::load(unlitSkinned_, BuiltinShaders::Id::UnlitSkinned);
		if (ok(r)) r = BuiltinShaders::load(litNormalMap_, BuiltinShaders::Id::LitNormalMap);
		if (ok(r)) r = BuiltinShaders::load(litPointNormalMap_, BuiltinShaders::Id::LitPointNormalMap);
		if (!ok(r))
			return r;

		ModelOptions options;
		options.shader = &lit_;
		options.lightShader = &litPoint_;
		options.unlitShader = &unlit_;
		options.skinnedShader = &litSkinned_;
		options.skinnedLightShader = &litPointSkinned_;
		options.skinnedUnlitShader = &unlitSkinned_;
		options.normalMapShader = &litNormalMap_;		// the house's brick walls
		options.normalMapLightShader = &litPointNormalMap_;
		r = house_.load(house_nmdl, house_nmdl_size, options);
		if (ok(r)) r = tree_.load(tree_nmdl, tree_nmdl_size, options);
		if (ok(r)) r = knot_.load(knot_nmdl, knot_nmdl_size, options);
		if (ok(r)) r = windmill_.load(windmill_nmdl, windmill_nmdl_size, options);
		if (ok(r)) r = tentacle_.load(tentacle_nmdl, tentacle_nmdl_size, options);
		if (ok(r)) r = Primitives::createPlane(floorMesh_, 60.0f, 60.0f);
		if (ok(r)) r = Primitives::createCylinder(pedestalMesh_, 0.6f, 1.0f, 32);
		if (ok(r)) r = Primitives::createSphere(markerMesh_, 0.12f, 12, 8);
		if (ok(r))
			r = Textures::createChecker(floorTex_, 256, 8, Color(0.55f, 0.62f, 0.45f), Color(0.45f, 0.52f, 0.36f));
		if (ok(r)) r = scene_.init(256, 256);
		if (!ok(r))
			return r;

		printModel("house", house_);
		printModel("tree", tree_);
		printModel("knot", knot_);
		printModel("windmill", windmill_);
		printModel("tentacle", tentacle_);

		floorMat_.shader = &lit_;
		floorMat_.lightShader = &litPoint_;
		floorMat_.diffuseMap = &floorTex_;
		floorMat_.uvTransform = Vector4(15.0f, 15.0f, 0.0f, 0.0f);
		floorMat_.specular = Color(0.05f, 0.05f, 0.05f);
		pedestalMat_.shader = &lit_;
		pedestalMat_.lightShader = &litPoint_;
		pedestalMat_.diffuse = Color(0.7f, 0.7f, 0.72f);

		r = buildScene();
		if (!ok(r))
			return r;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		camera_.lookAt(Point3(2.0f, 4.0f, 14.0f), Point3(0.0f, 1.2f, 0.0f));
		fly_.setHome(camera_.position(), camera_.orientation());
		return Result::Ok;
	}

	void onShutdown() override
	{
		scene_.release();
		tentacle_.release();
		windmill_.release();
		knot_.release();
		tree_.release();
		house_.release();
		floorTex_.release();
		markerMesh_.release();
		pedestalMesh_.release();
		floorMesh_.release();
		unlit_.release();
		litPoint_.release();
		lit_.release();
	}

	void onUpdate(f32 dt) override
	{
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (in.pressed(BtnSquare)) {
			paused_ = !paused_;
			spin_.setPaused(paused_);
			lamp_.setPaused(paused_);
			for (AnimationPlayer &p : sway_)
				p.setPaused(paused_);
		}
		if (in.pressed(BtnTriangle))
			spin_.setSpeed(spin_.speed() >= 2.0f ? 0.5f : spin_.speed() * 2.0f);
		if (in.pressed(BtnCircle))
			setNormalMaps(!normalMaps_);
		if (in.pressed(BtnCross)) {
			lightsOn_ = !lightsOn_;
			for (u32 i = 0; i < kLights; ++i) {
				scene_.lighting().points[i].enabled = lightsOn_;
				markers_[i]->setVisible(lightsOn_);
			}
		}
		fly_.update(in, dt, camera_);
		if (!paused_) {
			time_ += dt;
			knotNode_->setRotation(Quat::rotationY(time_ * 0.6f) * Quat::rotationX(0.35f));
			placeLights();
		}
		spin_.update(dt);
		lamp_.update(dt);
		for (AnimationPlayer &p : sway_)
			p.update(dt);
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);

		DebugText &t = debugText();
		s32 y = 2 * t.lineHeight();
		t.setColor(0.6f, 0.9f, 1.0f);
		y = t.print(0, y, "nucleus model_demo - glTF 2.0 models");
		t.setColor(1.0f, 1.0f, 1.0f);
#ifdef NUCLEUS_PROFILE	// the scene's counters: profile builds only
		const SceneStats &st = scene_.stats();
		y = t.printf(0, y, "nodes %u  drawn %u  culled %u  light passes %u  light draws %u  skinned %u (%u joints)",
					 st.nodes, st.drawn, st.culled, st.lightPasses, st.lightDraws, st.skinned, st.joints);
#endif
		y = modelLine(t, y, "house", house_);
		y = modelLine(t, y, "tree x7", tree_);
		y = modelLine(t, y, "knot", knot_);
		y = modelLine(t, y, "windmill", windmill_);
		y = modelLine(t, y, "tentacle", tentacle_);
		y = animationLine(t, y, windmill_, spin_);
		y = animationLine(t, y, windmill_, lamp_);
		y = animationLine(t, y, tentacle_, sway_[0]);
		t.setColor(0.7f, 0.7f, 0.7f);
		y = t.printf(0, y, "normal maps %s", normalMaps_ ? "on" : "off");
		t.print(0, y, "O: normal maps  X: point lights  TRI: sail speed  SQ: pause  START: quit");
	}

	// The model's normal-mapped materials switch between the normal-mapped shaders and the
	// plain ones.
	void setNormalMaps(bool on)
	{
		normalMaps_ = on;
		for (u32 i = 0; i < house_.materialCount(); ++i) {
			Material &m = house_.material(i);
			if (m.normalMap) {
				m.shader = on ? &litNormalMap_ : &lit_;
				m.lightShader = on ? &litPointNormalMap_ : &litPoint_;
			}
		}
	}

private:
	static void printModel(const char *name, const Model &m)
	{
		printf("%s: %u nodes, %u meshes, %u materials, %u textures, %u vertices, %u triangles\n", name,
			   m.nodeCount(), m.meshCount(), m.materialCount(), m.textureCount(), m.vertexCount(), m.triangleCount());
		for (u32 i = 0; i < m.nodeCount(); ++i)
			printf("  node %u '%s' parent %d\n", i, m.nodeName(i), m.nodeParent(i));
		for (u32 i = 0; i < m.animationCount(); ++i)
			printf("  animation %u '%s' %.2f s\n", i, m.animationName(i), m.animationDuration(i));
	}

	static s32 animationLine(DebugText &t, s32 y, const Model &m, const AnimationPlayer &p)
	{
		if (p.animation() < 0)
			return t.print(0, y, "animation missing");
		const u32 a = static_cast<u32>(p.animation());
		return t.printf(0, y, "animation %-6s %4.2f / %4.2f s  speed %3.1f  %s", m.animationName(a), p.time(),
						m.animationDuration(a), p.speed(), p.paused() ? "paused" : "playing");
	}

	static s32 modelLine(DebugText &t, s32 y, const char *name, const Model &m)
	{
		return t.printf(0, y, "%-8s %u nodes  %u meshes  %u materials  %u textures  %u vertices  %u tris", name,
						m.nodeCount(), m.meshCount(), m.materialCount(), m.textureCount(), m.vertexCount(),
						m.triangleCount());
	}

	Result buildScene()
	{
		SceneNode *floor = scene_.createNode();
		if (!floor)
			return Result::ErrOutOfMemory;
		floor->setRenderable(&floorMesh_, &floorMat_);

		SceneNode *house = house_.instantiate(scene_);
		if (!house)
			return Result::ErrOutOfMemory;
		house->setPosition(Vector3(-3.5f, 0.0f, -1.5f));
		house->setRotation(Quat::rotationY(degToRad(20.0f)));

		for (u32 i = 0; i < kTrees; ++i) {
			SceneNode *tree = tree_.instantiate(scene_);
			if (!tree)
				return Result::ErrOutOfMemory;
			tree->setPosition(Vector3(kTreePlaces[i][0], 0.0f, kTreePlaces[i][1]));
			tree->setRotation(Quat::rotationY(static_cast<f32>(i) * 1.3f));
			tree->setScale(kTreePlaces[i][2]);
		}

		SceneNode *pedestal = scene_.createNode();
		if (!pedestal)
			return Result::ErrOutOfMemory;
		pedestal->setPosition(Vector3(3.5f, 0.5f, 0.5f));	// cylinder of height 1, centred
		pedestal->setRenderable(&pedestalMesh_, &pedestalMat_);
		knotNode_ = knot_.instantiate(scene_);
		if (!knotNode_)
			return Result::ErrOutOfMemory;
		knotNode_->setPosition(Vector3(3.5f, 2.0f, 0.5f));
		knotNode_->setScale(1.2f);

		// The scene node of every model node, for the animation players (they keep the array).
		if (windmill_.nodeCount() > kMaxWindmillNodes)
			return Result::ErrInvalidData;
		SceneNode *windmill = windmill_.instantiate(scene_, nullptr, windmillNodes_);
		if (!windmill)
			return Result::ErrOutOfMemory;
		windmill->setPosition(Vector3(2.5f, 0.0f, -9.0f));
		spin_.bind(&windmill_, windmillNodes_);
		lamp_.bind(&windmill_, windmillNodes_);
		const s32 spin = windmill_.findAnimation("Spin");
		const s32 lamp = windmill_.findAnimation("Lamp");
		if (spin >= 0)
			spin_.play(static_cast<u32>(spin));
		if (lamp >= 0)
			lamp_.play(static_cast<u32>(lamp));
		if (spin < 0 || lamp < 0)
			printf("windmill: animation Spin or Lamp missing\n");

		// Skinned: each instance's nodes array is also what its mesh's joints follow.
		if (tentacle_.nodeCount() > kMaxTentacleNodes)
			return Result::ErrInvalidData;
		const s32 sway = tentacle_.findAnimation("Sway");
		for (u32 i = 0; i < kTentacles; ++i) {
			SceneNode *tentacle = tentacle_.instantiate(scene_, nullptr, tentacleNodes_[i]);
			if (!tentacle)
				return Result::ErrOutOfMemory;
			tentacle->setPosition(Vector3(kTentaclePlaces[i][0], 0.0f, kTentaclePlaces[i][1]));
			tentacle->setScale(kTentaclePlaces[i][2]);
			sway_[i].bind(&tentacle_, tentacleNodes_[i]);
			if (sway >= 0) {
				sway_[i].play(static_cast<u32>(sway));
				sway_[i].setTime(kTentaclePlaces[i][3]);
				sway_[i].setSpeed(kTentaclePlaces[i][4]);
			}
		}
		if (sway < 0)
			printf("tentacle: animation Sway missing\n");

		Lighting &lighting = scene_.lighting();
		lighting.ambient = Color(0.12f, 0.13f, 0.16f);
		lighting.directional.direction = Vector3(0.4f, -1.0f, -0.5f);
		lighting.directional.color = Color(1.0f, 0.96f, 0.88f);
		lighting.directional.intensity = 0.75f;
		for (u32 i = 0; i < kLights; ++i) {
			markers_[i] = scene_.createNode();
			if (!markers_[i])
				return Result::ErrOutOfMemory;
			markerMat_[i].shader = &unlit_;
			markerMat_[i].diffuse = kLightColors[i];
			markers_[i]->setRenderable(&markerMesh_, &markerMat_[i]);
			PointLight &p = lighting.points[i];
			p.node = markers_[i];
			p.color = kLightColors[i];
			p.intensity = 1.6f;
			p.range = 7.0f;
			p.enabled = true;
		}
		placeLights();
		return Result::Ok;
	}

	void placeLights()
	{
		for (u32 i = 0; i < kLights; ++i) {
			const f32 a = time_ * 0.4f + static_cast<f32>(i) * (2.0f * kPi / 3.0f);
			markers_[i]->setPosition(Vector3(7.0f * cosf(a), 1.2f + 0.6f * static_cast<f32>(i), 4.5f * sinf(a)));
		}
	}

	ShaderProgram lit_;
	ShaderProgram litPoint_;
	ShaderProgram unlit_;
	ShaderProgram litSkinned_;
	ShaderProgram litPointSkinned_;
	ShaderProgram unlitSkinned_;
	ShaderProgram litNormalMap_;
	ShaderProgram litPointNormalMap_;
	bool normalMaps_ = true;
	Model house_;
	Model tree_;
	Model knot_;
	Model windmill_;
	Model tentacle_;
	Mesh floorMesh_;
	Mesh pedestalMesh_;
	Mesh markerMesh_;
	Texture floorTex_;
	Material floorMat_;
	Material pedestalMat_;
	Material markerMat_[kLights];

	Scene scene_;
	SceneNode *knotNode_ = nullptr;
	SceneNode *windmillNodes_[kMaxWindmillNodes] = {};
	AnimationPlayer spin_;
	AnimationPlayer lamp_;
	SceneNode *tentacleNodes_[kTentacles][kMaxTentacleNodes] = {};
	AnimationPlayer sway_[kTentacles];
	SceneNode *markers_[kLights] = {};
	Camera camera_;
	FlyCameraController fly_;
	f32 time_ = 0.0f;
	bool lightsOn_ = true;
	bool paused_ = false;
};

} // namespace

int main(int, const char **)
{
	ModelDemo demo;
	return demo.run();
}
