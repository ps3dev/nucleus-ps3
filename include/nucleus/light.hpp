#ifndef NUCLEUS_LIGHT_HPP
#define NUCLEUS_LIGHT_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/math.hpp>

namespace nucleus {

class SceneNode;

// Point and spot lights a scene holds (a spot light is a PointLight with a cone). What one that reaches the view costs depends on the lighting
// mode (see Scene): Forward, an additive pass over the objects inside its range; Deferred, a
// screen rectangle drawn into the light buffer; DeferredSpu, a place in the light lists of the
// SPU tiles it reaches. Many lights suit the deferred modes.
constexpr u32 kMaxPointLights = 256;

// Light from infinitely far away, e.g. the sun: the same direction everywhere.
struct DirectionalLight {
	Vector3 direction = Vector3(-0.4f, -1.0f, -0.3f);	// world space, the way the light travels
	Color color = Colors::White;
	f32 intensity = 1.0f;		// scales color; may exceed 1
	bool enabled = true;
	// Shadows (after Scene::initShadows): opaque and alpha-tested objects whose material casts
	// shadows darken the light on what lies behind them, up to shadowDistance from the camera
	// (fading out over its last tenth). The distance is split into the cascades: near ones
	// cover less and are sharper. shadowSplit: 0 splits evenly, 1 logarithmically (much
	// sharper near the camera, coarser far away).
	bool castShadows = false;
	f32 shadowDistance = 40.0f;
	f32 shadowSplit = 0.75f;
};

// Light radiating from a point, fading to exactly zero at range.
// Falloff: (1 - (d / range)^2)^2, a smooth window that needs no cut-off test in the shader.
// A spot light (spotAngle > 0) shines only into a cone around direction: full inside
// spotAngle * (1 - spotSoftness) from its axis, fading to nothing at spotAngle (the factor
// saturate((cos - cos outer) / (cos inner - cos outer))^2). It is drawn with spot shaders
// (Material::spotShader) and culled and scissored by a sphere around its cone: a narrow cone
// covers fewer pixels than a point light of the same range.
struct PointLight {
	Point3 position = Point3(0.0f);	// world space, or the node's local space when node is set
	Color color = Colors::White;
	f32 intensity = 1.0f;
	f32 range = 10.0f;				// > 0
	bool enabled = false;
	// The cone's axis, the way the light travels (world space, or the node's local space when
	// node is set); its length does not matter.
	Vector3 direction = Vector3(0.0f, -1.0f, 0.0f);
	f32 spotAngle = 0.0f;			// the cone's half angle in radians, below pi; 0: a point light
	f32 spotSoftness = 0.25f;		// the part of spotAngle over which the light fades (0..1)
	// A spot light's shadow (after Scene::initSpotShadows; spotAngle up to 80 degrees): opaque
	// and alpha-tested casters darken it. Each frame the shadow-casting spots in view that cover
	// the most of the screen get the maps; the others stay unshadowed. Forward and Deferred
	// light a shadowed spot as any spot (Deferred with its own light pass shader); DeferredSpu
	// draws it as a forward pass over every lit object, as Forward does. Point lights cast no
	// shadows.
	bool castShadows = false;
	// Optional: the light follows this node (not owned; clear it before destroying the node).
	const SceneNode *node = nullptr;
};

// Everything a scene lights its objects with, in view space: ambient and directional light go
// into the base pass shader once per frame, each point light gets its own pass (see Scene and
// ShaderProgram::StandardParams).
struct Lighting {
	// Ambient light from above and from below: a surface drawn with an environment shader
	// (Material::envShader, while the scene has an environment) gets a blend by how far its
	// normal faces up (world y), as under a sky; other shaders take ambient alone. The same
	// colour in both: flat ambient light.
	Color ambient = Color(0.08f, 0.08f, 0.1f);
	Color ambientGround = Color(0.08f, 0.08f, 0.1f);
	DirectionalLight directional;
	PointLight points[kMaxPointLights];
};

} // namespace nucleus

#endif
