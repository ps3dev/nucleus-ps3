#ifndef NUCLEUS_LIGHT_HPP
#define NUCLEUS_LIGHT_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/math.hpp>

namespace nucleus {

class SceneNode;

// Point lights a scene feeds to its shaders (the built-in lit shader handles up to this many).
constexpr u32 kMaxPointLights = 4;

// Light from infinitely far away, e.g. the sun: the same direction everywhere.
struct DirectionalLight {
	Vector3 direction = Vector3(-0.4f, -1.0f, -0.3f);	// world space, the way the light travels
	Color color = Colors::White;
	f32 intensity = 1.0f;		// scales color; may exceed 1
	bool enabled = true;
};

// Light radiating from a point, fading to exactly zero at range.
// Falloff: (1 - (d / range)^2)^2, a smooth window that needs no cut-off test in the shader.
struct PointLight {
	Point3 position = Point3(0.0f);	// world space, or the node's local space when node is set
	Color color = Colors::White;
	f32 intensity = 1.0f;
	f32 range = 10.0f;				// > 0
	bool enabled = false;
	// Optional: the light follows this node (not owned; clear it before destroying the node).
	const SceneNode *node = nullptr;
};

// Everything a scene lights its objects with. Lit shaders get it in view space, uploaded once
// per frame per shader (see Scene and ShaderProgram::StandardParams).
struct Lighting {
	Color ambient = Color(0.08f, 0.08f, 0.1f);
	DirectionalLight directional;
	PointLight points[kMaxPointLights];
};

} // namespace nucleus

#endif
