// Stand-in for the engine's, for the tests on the PC: a pool of nodes that only keep their mesh.
#ifndef NUCLEUS_SCENE_HPP
#define NUCLEUS_SCENE_HPP

#include <nucleus/mesh.hpp>

namespace nucleus {

class Material;

class SceneNode {
public:
	void setRenderable(const Mesh *m, const Material *mat) { mesh = m; material = mat; }
	const Mesh *mesh = nullptr;
	const Material *material = nullptr;
	bool used = false;
};

class Scene {
public:
	explicit Scene(u32 room) : room_(room) {}
	SceneNode *createNode()
	{
		for (u32 i = 0; i < room_; ++i) {
			if (!nodes[i].used) {
				nodes[i].used = true;
				return &nodes[i];
			}
		}
		return nullptr;
	}
	void destroyNode(SceneNode *n) { *n = SceneNode(); }
	SceneNode nodes[64];

private:
	u32 room_;
};

} // namespace nucleus

#endif
