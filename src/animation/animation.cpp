#include <nucleus/animation.hpp>

#include <math.h>

#include <nucleus/model.hpp>
#include <nucleus/scene.hpp>

namespace nucleus {

void Model::applyAnimation(u32 animation, f32 time, SceneNode *const *nodes) const
{
	blendAnimation(animation, time, 1.0f, nodes);
}

void Model::blendAnimation(u32 animation, f32 time, f32 weight, SceneNode *const *nodes) const
{
	if (animation >= animationCount_ || !nodes || !(weight > 0.0f))
		return;
	const bool whole = weight >= 1.0f;
	const Animation &a = animations_[animation];
	for (u32 i = a.firstChannel; i < a.firstChannel + a.channelCount; ++i) {
		const Channel &c = channels_[i];
		SceneNode *node = nodes[c.node];
		if (!node)
			continue;
		const u32 n = channelComponents(c.path);
		// The keys around time: k0 = the last key at or before it, k1 the one after.
		u32 k0 = 0, k1 = 0;
		f32 f = 0.0f;
		if (time >= c.times[c.keyCount - 1]) {
			k0 = k1 = c.keyCount - 1;
		} else if (time > c.times[0]) {
			u32 lo = 0, hi = c.keyCount - 1;	// times[lo] <= time < times[hi]
			while (hi - lo > 1) {
				const u32 mid = (lo + hi) / 2;
				if (c.times[mid] <= time)
					lo = mid;
				else
					hi = mid;
			}
			k0 = lo;
			k1 = c.interpolation == kInterpolationStep ? lo : hi;
			const f32 span = c.times[hi] - c.times[lo];
			f = span > 0.0f ? (time - c.times[lo]) / span : 0.0f;
		}
		const f32 *v0 = c.values + k0 * n;
		const f32 *v1 = c.values + k1 * n;
		if (c.path == kPathRotation) {
			const Quat q0(v0[0], v0[1], v0[2], v0[3]);
			const Quat q1(v1[0], v1[1], v1[2], v1[3]);
			const Quat value = k0 == k1 ? q0 : slerp(f, q0, q1);
			// setRotation normalizes; slerp wants it done before.
			node->setRotation(whole ? value : slerp(weight, node->rotation(), normalize(value)));
			continue;
		}
		const Vector3 p0(v0[0], v0[1], v0[2]);
		const Vector3 value = k0 == k1 ? p0 : lerp(f, p0, Vector3(v1[0], v1[1], v1[2]));
		if (c.path == kPathTranslation)
			node->setPosition(whole ? value : lerp(weight, node->position(), value));
		else
			node->setScale(whole ? value : lerp(weight, node->scale(), value));
	}
}

void AnimationPlayer::bind(const Model *model, SceneNode *const *nodes)
{
	model_ = model;
	nodes_ = nodes;
	count_ = 0;
	from_ = to_ = 0.0f;
	begun_ = playing_ = false;
}

void AnimationPlayer::play(u32 animation, bool loop, f32 fade)
{
	if (model_ && nodes_ && animation < model_->animationCount())
		start(static_cast<s32>(animation), -1, loop, fade);
}

void AnimationPlayer::playMix(u32 first, u32 second, f32 fade)
{
	if (model_ && nodes_ && first < model_->animationCount() && second < model_->animationCount())
		start(static_cast<s32>(first), static_cast<s32>(second), true, fade);
}

void AnimationPlayer::start(s32 first, s32 second, bool loop, f32 fade)
{
	if (count_) {	// what plays now goes on as it is
		layers_[count_ - 1].mix = mix_;
		layers_[count_ - 1].speed = speed_;
	}
	if (!(fade > 0.0f)) {
		count_ = 0;
	} else if (count_ == kMaxLayers) {
		for (u32 i = 1; i < kMaxLayers; ++i)
			layers_[i - 1] = layers_[i];
		--count_;
	}
	Layer &l = layers_[count_];
	l.first = first;
	l.second = second;
	l.mix = mix_;
	l.speed = speed_;
	l.phase = 0.0f;
	l.weight = count_ ? 0.0f : 1.0f;	// nothing below: there is nothing to fade from
	l.fade = fade;
	l.loop = loop;
	++count_;
	from_ = to_ = 0.0f;
	begun_ = playing_ = true;
	apply();
}

void AnimationPlayer::stop()
{
	if (count_) {	// the pose stays: nothing is mixed any more
		layers_[0] = layers_[count_ - 1];
		layers_[0].weight = 1.0f;
		count_ = 1;
	}
	from_ = to_ = phase();
	begun_ = playing_ = false;
}

f32 AnimationPlayer::duration(const Layer &l) const
{
	const f32 first = model_->animationDuration(static_cast<u32>(l.first));
	return l.second < 0 ? first : first + (model_->animationDuration(static_cast<u32>(l.second)) - first) * l.mix;
}

f32 AnimationPlayer::duration() const
{
	if (!count_)
		return 0.0f;
	Layer l = layers_[count_ - 1];
	l.mix = mix_;
	return duration(l);
}

void AnimationPlayer::update(f32 dt)
{
	from_ = to_ = phase();	// nothing passed yet
	if (paused_ || !count_ || (!playing_ && count_ == 1))
		return;
	if (begun_)
		from_ = -1e-6f;		// the start itself counts too
	begun_ = false;
	Layer &top = layers_[count_ - 1];
	top.mix = mix_;
	top.speed = speed_;
	for (u32 i = 0; i < count_; ++i) {
		Layer &l = layers_[i];
		const f32 length = duration(l);
		f32 to = length > 0.0f ? l.phase + dt * l.speed / length : 1.0f;
		const bool ends = to >= 1.0f && (!l.loop || !(length > 0.0f));
		if (ends)
			to = 1.0f;
		if (i == count_ - 1) {
			to_ = to;
			if (ends)
				playing_ = false;	// after this last pose
		}
		l.phase = ends ? 1.0f : to - floorf(to);
		if (l.weight < 1.0f)
			l.weight += dt / l.fade;
	}
	// What lies below a layer that has taken over is no longer seen.
	for (u32 i = count_ - 1; i > 0; --i) {
		if (layers_[i].weight >= 1.0f) {
			for (u32 k = i; k < count_; ++k)
				layers_[k - i] = layers_[k];
			count_ -= i;
			break;
		}
	}
	apply();
}

bool AnimationPlayer::passed(f32 phase) const
{
	if (!count_)
		return false;
	if (layers_[count_ - 1].loop)
		phase += floorf(to_ - phase);	// the last time round that is not after to_
	return phase > from_ && phase <= to_;
}

void AnimationPlayer::setTime(f32 time)
{
	if (!count_)
		return;
	const f32 length = duration();
	const f32 phase = length > 0.0f ? time / length : 0.0f;
	layers_[count_ - 1].phase = phase > 0.0f ? (phase < 1.0f ? phase : 1.0f) : 0.0f;
	from_ = to_ = layers_[count_ - 1].phase;
	begun_ = false;
	apply();
}

void AnimationPlayer::blend(s32 animation, f32 phase, f32 weight) const
{
	const u32 a = static_cast<u32>(animation);
	model_->blendAnimation(a, phase * model_->animationDuration(a), weight, nodes_);
}

void AnimationPlayer::apply()
{
	layers_[count_ - 1].mix = mix_;
	for (u32 i = 0; i < count_; ++i) {
		const Layer &l = layers_[i];
		const f32 weight = i ? (l.weight < 1.0f ? l.weight : 1.0f) : 1.0f;
		const f32 second = l.second < 0 ? 0.0f : l.mix;
		// One after the other into the nodes, so that the shares become weight * (1 - second) and
		// weight * second, and 1 - weight of what is there.
		const f32 last = weight * second;
		if (last < 1.0f)
			blend(l.first, l.phase, (weight - last) / (1.0f - last));
		if (l.second >= 0)
			blend(l.second, l.phase, last);
	}
}

} // namespace nucleus
