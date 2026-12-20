#ifndef NUCLEUS_ANIMATION_HPP
#define NUCLEUS_ANIMATION_HPP

#include <ppu-types.h>

namespace nucleus {

class Model;
class SceneNode;

// Plays one of a model's animations on one instance of the model. Several players may run on
// the same instance when their animations move different nodes (e.g. a walk and a waving
// arm); where they overlap, the one updated last wins.
//
//   SceneNode *nodes[16];					// model.nodeCount() entries
//   model.instantiate(scene, nullptr, nodes);
//   player.bind(&model, nodes);
//   player.play(model.findAnimation("Walk"));
//   ...
//   player.update(dt);						// every frame, e.g. in onUpdate
class AnimationPlayer {
public:
	// nodes: the instance's scene nodes as Model::instantiate filled them; the player keeps
	// the pointer, so the array must stay valid while the player is used. Stops playback.
	void bind(const Model *model, SceneNode *const *nodes);

	// Starts animation from the beginning (ignored when the index is out of range). loop:
	// starts over after the end; otherwise it stops on its last pose.
	void play(u32 animation, bool loop = true);
	// Stops; the nodes keep the pose they have.
	void stop();

	// Advances by dt * speed seconds and sets the animated nodes' transforms.
	void update(f32 dt);

	// Jumps to a time (seconds) and applies the pose at once.
	void setTime(f32 time);
	f32 time() const { return time_; }
	// Playback rate: 1 normal, 2 twice as fast, 0 holds the pose. Not negative.
	void setSpeed(f32 speed) { speed_ = speed > 0.0f ? speed : 0.0f; }
	f32 speed() const { return speed_; }
	void setPaused(bool paused) { paused_ = paused; }
	bool paused() const { return paused_; }

	// True from play() until stop(), or until a non-looping animation has reached its end.
	bool playing() const { return playing_; }
	// The animation play() last started, -1 before that.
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
