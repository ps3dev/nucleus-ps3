// Stand-in for the engine's, for the tests on the PC: a node that only keeps its transform.
#ifndef NUCLEUS_SCENE_HPP
#define NUCLEUS_SCENE_HPP

#include <nucleus/math.hpp>

namespace nucleus {

class SceneNode {
public:
	void setPosition(const Vector3 &p) { position_ = p; ++changes; }
	void setRotation(const Quat &q) { rotation_ = normalize(q); ++changes; }
	void setScale(const Vector3 &s) { scale_ = s; ++changes; }
	const Vector3 &position() const { return position_; }
	const Quat &rotation() const { return rotation_; }
	const Vector3 &scale() const { return scale_; }
	unsigned changes = 0;

private:
	Vector3 position_ = Vector3(0.0f);
	Quat rotation_ = Quat::identity();
	Vector3 scale_ = Vector3(1.0f);
};

} // namespace nucleus

#endif
