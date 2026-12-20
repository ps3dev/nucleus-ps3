#include <nucleus/animation.hpp>

#include <math.h>

#include <nucleus/model.hpp>

namespace nucleus {

void AnimationPlayer::bind(const Model *model, SceneNode *const *nodes)
{
	model_ = model;
	nodes_ = nodes;
	animation_ = -1;
	time_ = 0.0f;
	playing_ = false;
}

void AnimationPlayer::play(u32 animation, bool loop)
{
	if (!model_ || !nodes_ || animation >= model_->animationCount())
		return;
	animation_ = static_cast<s32>(animation);
	loop_ = loop;
	time_ = 0.0f;
	playing_ = true;
	apply();
}

void AnimationPlayer::stop()
{
	playing_ = false;
}

void AnimationPlayer::update(f32 dt)
{
	if (!playing_ || paused_ || animation_ < 0)
		return;
	const f32 duration = model_->animationDuration(static_cast<u32>(animation_));
	time_ += dt * speed_;
	if (time_ >= duration) {
		if (loop_ && duration > 0.0f) {
			time_ = fmodf(time_, duration);
		} else {
			time_ = duration;
			playing_ = false;	// after this last pose
		}
	}
	apply();
}

void AnimationPlayer::setTime(f32 time)
{
	if (animation_ < 0)
		return;
	const f32 duration = model_->animationDuration(static_cast<u32>(animation_));
	time_ = time < 0.0f ? 0.0f : time > duration ? duration : time;
	apply();
}

void AnimationPlayer::apply() const
{
	if (model_ && nodes_ && animation_ >= 0)
		model_->applyAnimation(static_cast<u32>(animation_), time_, nodes_);
}

} // namespace nucleus
