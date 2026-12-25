// One of the game's robots as it is seen: an instance of the model whose animation follows what its
// body does.
#pragma once

#include <math.h>

#include <nucleus/animation.hpp>
#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {
class Model;
class PhysicsCharacter;
class Scene;
class ShaderProgram;
class SceneNode;
struct Material;
} // namespace nucleus

namespace lamplighter {

using namespace nucleus;

// What models/make_robot.py made the animations for.
constexpr f32 kWalkSpeed = 1.3f, kWalkTime = 0.96f;
constexpr f32 kRunSpeed = 4.5f, kRunTime = 0.64f;

class Robot {
public:
	// body: the node that follows the character; the robot stands `middle` below it.
	Result init(const Model &model, Scene &scene, SceneNode *body, f32 middle);

	// Each frame. velocity: what the character was told to do, in m/s.
	void update(const PhysicsCharacter &character, const Vector3 &velocity, f32 dt);

	// Looks along a direction at once.
	void face(const Vector3 &direction);
	// Turns towards it, while it stands: call it before update().
	void look(const Vector3 &direction) { look_ = direction; }

	// Its eyes and antenna, which the model draws without light, get a material of their own.
	void setGlow(const ShaderProgram *unlit, Material *glow);

	void setVisible(bool visible);
	bool stepped() const { return stepped_; }	// a foot touched the ground in the last update
	f32 heading() const { return heading_; }	// 0: along +z, to the left as it grows
	Vector3 facing() const { return Vector3(sinf(heading_), 0.0f, cosf(heading_)); }

private:
	enum class State : u8 { Idle, Move, Jump, Fall, Land };
	void change(State state, f32 fade);

	static constexpr u32 kMaxNodes = 32;
	SceneNode *root_ = nullptr;
	SceneNode *nodes_[kMaxNodes] = {};
	AnimationPlayer player_;
	u32 idle_ = 0, walk_ = 0, run_ = 0, jump_ = 0, fall_ = 0, land_ = 0;
	State state_ = State::Idle;
	Vector3 look_ = Vector3(0.0f);
	f32 heading_ = 0.0f;
	f32 speed_ = 0.0f;		// over the ground, smoothed
	f32 inAir_ = 0.0f;		// seconds
	bool stepped_ = false;
};

} // namespace lamplighter
