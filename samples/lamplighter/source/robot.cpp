#include "robot.hpp"

#include <stdio.h>

#include <nucleus/material.hpp>
#include <nucleus/model.hpp>
#include <nucleus/physics/character.hpp>
#include <nucleus/scene.hpp>

namespace lamplighter {

namespace {

constexpr f32 kTurn = 12.0f;		// radians per second at most
constexpr f32 kStanding = 0.25f;	// m/s: slower is no walk

void replace(SceneNode *n, const ShaderProgram *shader, const Material *by)
{
	for (; n; n = n->nextSibling()) {
		if (n->mesh() && n->material()->shader == shader)
			n->setRenderable(n->mesh(), by);
		replace(n->firstChild(), shader, by);
	}
}

} // namespace

Result Robot::init(const Model &model, Scene &scene, SceneNode *body, f32 middle)
{
	const struct {
		const char *name;
		u32 *index;
	} names[] = {{"Idle", &idle_}, {"Walk", &walk_}, {"Run", &run_}, {"Jump", &jump_}, {"Fall", &fall_}, {"Land", &land_}};
	for (const auto &n : names) {
		const s32 found = model.findAnimation(n.name);
		if (found < 0) {
			printf("lamplighter: the robot has no animation %s\n", n.name);
			return Result::ErrInvalidData;
		}
		*n.index = static_cast<u32>(found);
	}
	if (model.nodeCount() > kMaxNodes)
		return Result::ErrInvalidData;
	root_ = model.instantiate(scene, body, nodes_);
	if (!root_)
		return Result::ErrOutOfMemory;
	root_->setPosition(Vector3(0.0f, -middle, 0.0f));
	player_.bind(&model, nodes_);
	player_.play(idle_);
	return Result::Ok;
}

void Robot::setGlow(const ShaderProgram *unlit, Material *glow) { replace(root_->firstChild(), unlit, glow); }

void Robot::setVisible(bool visible) { root_->setVisible(visible); }

void Robot::face(const Vector3 &direction)
{
	heading_ = atan2f(direction.getX(), direction.getZ());
	root_->setRotation(Quat::rotationY(heading_));
}

void Robot::change(State state, f32 fade)
{
	state_ = state;
	switch (state) {
	case State::Idle: player_.play(idle_, true, fade); break;
	case State::Move: player_.playMix(walk_, run_, fade); break;
	case State::Jump: player_.play(jump_, false, fade); break;
	case State::Fall: player_.play(fall_, true, fade); break;
	case State::Land: player_.play(land_, false, fade); break;
	}
}

void Robot::update(const PhysicsCharacter &character, const Vector3 &velocity, f32 dt)
{
	const Vector3 way = length(velocity) > 0.1f ? velocity : look_;
	if (length(way) > 0.1f) {
		const f32 most = kTurn * dt;
		const f32 turn = remainderf(atan2f(way.getX(), way.getZ()) - heading_, 2.0f * kPi);
		heading_ += turn > most ? most : turn < -most ? -most : turn;
		root_->setRotation(Quat::rotationY(heading_));
	}

	const Vector3 v = character.velocity();
	const f32 now = sqrtf(v.getX() * v.getX() + v.getZ() * v.getZ());
	speed_ += (now - speed_) * (1.0f - expf(-dt / 0.06f));
	inAir_ = character.onGround() ? 0.0f : inAir_ + dt;

	if (inAir_ > 0.0f && v.getY() > 2.0f) {
		if (state_ != State::Jump)
			change(State::Jump, 0.06f);
	} else if (inAir_ > 0.12f) {	// not at every step down
		if (state_ != State::Fall)
			change(State::Fall, 0.25f);
	} else if (inAir_ == 0.0f) {
		const bool landed = state_ == State::Jump || state_ == State::Fall;
		if (landed && speed_ < 1.0f)
			change(State::Land, 0.05f);
		else if (speed_ > kStanding && state_ != State::Move)
			change(State::Move, landed ? 0.12f : 0.15f);
		else if (speed_ <= kStanding && state_ != State::Idle && (state_ != State::Land || !player_.playing()))
			change(State::Idle, 0.2f);
	}

	if (state_ == State::Move) {
		const f32 share = fminf(fmaxf((speed_ - kWalkSpeed) / (kRunSpeed - kWalkSpeed), 0.0f), 1.0f);
		player_.setMix(share);
		// The speed at which the feet stand still on the ground.
		const f32 made = (kWalkSpeed * kWalkTime * (1.0f - share) + kRunSpeed * kRunTime * share) / player_.duration();
		player_.setSpeed(speed_ / made);
	} else {
		player_.setSpeed(1.0f);
	}
	player_.update(dt);
	stepped_ = state_ == State::Move && (player_.passed(0.0f) || player_.passed(0.5f));
}

} // namespace lamplighter
