/*! \file nucleus/animation.hpp
\brief Playing a model's animations.
*/

#ifndef NUCLEUS_ANIMATION_HPP
#define NUCLEUS_ANIMATION_HPP

#include <ppu-types.h>

namespace nucleus {

class Model;
class SceneNode;

/*! \brief Plays a model's animations on one instance of the model.

It plays one animation, or a mix of two such as a walk and a run, and fades from what it played before
when asked to.

\code
SceneNode *nodes[32];                   // model.nodeCount() entries
model.instantiate(scene, nullptr, nodes);
player.bind(&model, nodes);
player.play(model.findAnimation("Idle"));
...
if (walking && player.animation() != walk)
	player.playMix(walk, run, 0.2f);    // over 0.2 seconds
player.setMix((speed - kWalkSpeed) / (kRunSpeed - kWalkSpeed));
player.update(dt);                      // every frame, e.g. in onUpdate
if (player.passed(0.0f) || player.passed(0.5f))
	audio.play(step);                   // a foot touches the ground
\endcode

Animations that are faded or mixed should move the same nodes. A node that only one of them moves has
nothing to be mixed with: it goes to that one's values and stays there when it ends.

Several players may run on the same instance when their animations move different nodes (e.g. a walk
and a waving arm); where they overlap, the one updated last wins.
*/
class AnimationPlayer {
public:
	/*! \brief Animations (or mixes) that may fade into each other at once.

	With more, started within a fade's time, the oldest is dropped, which may show as a small jump.
	*/
	static constexpr u32 kMaxLayers = 6;

	/*! \brief Chooses the model and the instance to animate; stops playback.

	\param model The model with the animations; it must outlive its use here.
	\param nodes The instance's scene nodes as Model::instantiate filled them. The pointer is kept:
	the array must stay valid while the player is used.
	*/
	void bind(const Model *model, SceneNode *const *nodes);

	/*! \brief Starts an animation from the beginning.

	\param animation The animation's index in the model; ignored when out of range.
	\param loop True: starts over after the end. False: stops on its last pose.
	\param fade Seconds in which it takes over from what is played now, which goes on meanwhile; 0: at
	once.
	*/
	void play(u32 animation, bool loop = true, f32 fade = 0.0f);

	/*! \brief Starts a loop of two animations mixed together, e.g. a walk and a run.

	They keep in step whatever their lengths: both are always at the same phase(), and the mix is as
	long as its share of each. So a foot should touch the ground at the same phase in both.

	\param first An animation's index in the model.
	\param second Another's; the call is ignored when one is out of range.
	\param fade Seconds in which the mix takes over, as play().
	*/
	void playMix(u32 first, u32 second, f32 fade = 0.0f);

	/*! \brief Sets the shares of the two animations of playMix().

	Kept for later mixes; a mix that is fading out keeps the shares it had.

	\param mix 0 only the first to 1 only the second; clamped.
	*/
	void setMix(f32 mix) { mix_ = mix > 0.0f ? (mix < 1.0f ? mix : 1.0f) : 0.0f; }

	/*! \brief Returns the second animation's share. */
	f32 mix() const { return mix_; }

	/*! \brief Stops; the nodes keep the pose they have. */
	void stop();

	/*! \brief Advances the animation and sets the animated nodes' transforms.

	\param dt Seconds since the last update; they are scaled by speed(), except for a fade.
	*/
	void update(f32 dt);

	/*! \brief Jumps to a time and applies the pose at once.

	\param time Seconds from the animation's start.
	*/
	void setTime(f32 time);

	/*! \brief Returns the time reached in the animation, in seconds. */
	f32 time() const { return phase() * duration(); }

	/*! \brief Returns the length of the animation, or of the mix with its present shares, in seconds. */
	f32 duration() const;

	/*! \brief Returns how far the animation is: 0 at its start, 1 at its end. */
	f32 phase() const { return count_ ? layers_[count_ - 1].phase : 0.0f; }

	/*! \brief Returns whether the last update() reached or went past a moment of the animation.

	True once each time round, also when an update skips the moment; for sounds and effects that
	belong to a movement.

	\param phase The moment: 0 the animation's start (also when it was just started) to 1 its end.
	*/
	bool passed(f32 phase) const;

	/*! \brief Sets the playback rate.

	Kept for the animations started later; one that is fading out keeps the rate it had.

	\param speed 1 normal, 2 twice as fast, 0 holds the pose; negative values count as 0.
	*/
	void setSpeed(f32 speed) { speed_ = speed > 0.0f ? speed : 0.0f; }

	/*! \brief Returns the playback rate. */
	f32 speed() const { return speed_; }

	/*! \brief Pauses or resumes playback, fades included.

	\param paused True: update() no longer advances the animation.
	*/
	void setPaused(bool paused) { paused_ = paused; }

	/*! \brief Returns whether playback is paused. */
	bool paused() const { return paused_; }

	/*! \brief Returns true from play() until stop(), or until a non-looping animation has reached
	its end.
	*/
	bool playing() const { return playing_; }

	/*! \brief Returns whether an earlier animation is still fading out. */
	bool fading() const { return count_ > 1; }

	/*! \brief Returns the animation play() last started, or the first one of playMix(); -1 before that. */
	s32 animation() const { return count_ ? layers_[count_ - 1].first : -1; }

private:
	struct Layer {
		s32 first;
		s32 second;		// -1: not a mix
		f32 mix;
		f32 speed;
		f32 phase;
		f32 weight;		// over the layers below
		f32 fade;		// seconds from 0 to 1
		bool loop;
	};

	void start(s32 first, s32 second, bool loop, f32 fade);
	f32 duration(const Layer &l) const;
	void blend(s32 animation, f32 phase, f32 weight) const;
	void apply();

	const Model *model_ = nullptr;
	SceneNode *const *nodes_ = nullptr;
	Layer layers_[kMaxLayers] = {};	// the last one is what plays, the others fade out below it
	u32 count_ = 0;
	f32 mix_ = 0.0f;
	f32 speed_ = 1.0f;
	f32 from_ = 0.0f;	// the last update's phases; to_ beyond 1 when it went round
	f32 to_ = 0.0f;
	bool begun_ = false;	// started, not yet updated
	bool playing_ = false;
	bool paused_ = false;
};

} // namespace nucleus

#endif
