/*! \file nucleus/animation.hpp
\brief Playing a model's animations.
*/

#ifndef NUCLEUS_ANIMATION_HPP
#define NUCLEUS_ANIMATION_HPP

#include <ppu-types.h>

namespace nucleus {

class Model;
class SceneNode;

/*! \brief Plays one of a model's animations on one instance of the model.

Several players may run on the same instance when their animations move different nodes (e.g. a walk
and a waving arm); where they overlap, the one updated last wins.

\code
SceneNode *nodes[16];                   // model.nodeCount() entries
model.instantiate(scene, nullptr, nodes);
player.bind(&model, nodes);
player.play(model.findAnimation("Walk"));
...
player.update(dt);                      // every frame, e.g. in onUpdate
\endcode
*/
class AnimationPlayer {
public:
	/*! \brief Chooses the model and the instance to animate; stops playback.

	\param model The model with the animations; it must outlive its use here.
	\param nodes The instance's scene nodes as Model::instantiate filled them. The pointer is kept:
	the array must stay valid while the player is used.
	*/
	void bind(const Model *model, SceneNode *const *nodes);

	/*! \brief Starts an animation from the beginning.

	\param animation The animation's index in the model; ignored when out of range.
	\param loop True: starts over after the end. False: stops on its last pose.
	*/
	void play(u32 animation, bool loop = true);

	/*! \brief Stops; the nodes keep the pose they have. */
	void stop();

	/*! \brief Advances the animation and sets the animated nodes' transforms.

	\param dt Seconds since the last update; they are scaled by speed().
	*/
	void update(f32 dt);

	/*! \brief Jumps to a time and applies the pose at once.

	\param time Seconds from the animation's start.
	*/
	void setTime(f32 time);

	/*! \brief Returns the time reached in the animation, in seconds. */
	f32 time() const { return time_; }

	/*! \brief Sets the playback rate.

	\param speed 1 normal, 2 twice as fast, 0 holds the pose; negative values count as 0.
	*/
	void setSpeed(f32 speed) { speed_ = speed > 0.0f ? speed : 0.0f; }

	/*! \brief Returns the playback rate. */
	f32 speed() const { return speed_; }

	/*! \brief Pauses or resumes playback.

	\param paused True: update() no longer advances the animation.
	*/
	void setPaused(bool paused) { paused_ = paused; }

	/*! \brief Returns whether playback is paused. */
	bool paused() const { return paused_; }

	/*! \brief Returns true from play() until stop(), or until a non-looping animation has reached
	its end.
	*/
	bool playing() const { return playing_; }

	/*! \brief Returns the animation play() last started, -1 before that. */
	s32 animation() const { return animation_; }

private:
	void apply() const;

	const Model *model_ = nullptr;
	SceneNode *const *nodes_ = nullptr;
	s32 animation_ = -1;
	f32 time_ = 0.0f;
	f32 speed_ = 1.0f;
	bool loop_ = true;
	bool playing_ = false;
	bool paused_ = false;
};

} // namespace nucleus

#endif
