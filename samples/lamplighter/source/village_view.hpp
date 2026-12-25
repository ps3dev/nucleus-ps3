// Draws the village: everything of one surface in a quarter of it is one mesh.
#pragma once

#include <nucleus/mesh.hpp>
#include <nucleus/result.hpp>

#include "village.hpp"

namespace nucleus {
class Scene;
struct Material;
} // namespace nucleus

namespace lamplighter {

class VillageView {
public:
	static constexpr u32 kSurfaces = static_cast<u32>(Surface::Count);
	static constexpr u32 kQuarters = 4;

	// materials: one per Surface. They must outlive the scene's use.
	Result create(const Village &village, Scene &scene, const Material *const materials[kSurfaces]);
	void release();

private:
	Mesh meshes_[kSurfaces][kQuarters];
};

} // namespace lamplighter
