// Stand-in for the engine's, for the tests on the PC: a node that only keeps its place.
#ifndef NUCLEUS_SCENE_HPP
#define NUCLEUS_SCENE_HPP

#include <nucleus/math.hpp>

namespace nucleus {

class SceneNode {
public:
	void setPosition(const Vector3 &p) { position_ = p; }
	void setRotation(const Quat &q) { rotation_ = normalize(q); }
	const Vector3 &position() const { return position_; }
	const Quat &rotation() const { return rotation_; }

private:
	Vector3 position_;
	Quat rotation_ = Quat::identity();
};

} // namespace nucleus

#endif
