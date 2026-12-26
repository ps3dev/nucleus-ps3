/*! \file nucleus/light.hpp
\brief The lights of a scene.
*/

#ifndef NUCLEUS_LIGHT_HPP
#define NUCLEUS_LIGHT_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/math.hpp>

namespace nucleus {

class SceneNode;

/*! \brief Point and spot lights a scene holds (a spot light is a PointLight with a cone).

What one that reaches the view costs depends on the LightingMode: Forward, an additive pass over the
objects inside its range; Deferred, a screen rectangle drawn into the light buffer; DeferredSpu, a
place in the light lists of the SPU tiles it reaches. Many lights suit the deferred modes.
*/
constexpr u32 kMaxPointLights = 256;

/*! \brief Light from infinitely far away, e.g. the sun: the same direction everywhere. */
struct DirectionalLight {
	/*! \brief The way the light travels, in world space. */
	Vector3 direction = Vector3(-0.4f, -1.0f, -0.3f);
	Color color = Colors::White;	/*!< \brief The light's colour. */
	f32 intensity = 1.0f;			/*!< \brief Scales the colour; may exceed 1. */
	bool enabled = true;			/*!< \brief Whether it shines. */

	/*! \brief Whether it casts shadows (after Scene::initShadows).

	Opaque and alpha-tested objects whose material casts shadows darken the light on what lies
	behind them, up to shadowDistance from the camera.
	*/
	bool castShadows = false;

	/*! \brief How far from the camera shadows reach; they fade out over the last tenth.

	The distance is split into the cascades: near ones cover less and are sharper.
	*/
	f32 shadowDistance = 40.0f;

	/*! \brief How the distance is split: 0 evenly, 1 logarithmically (much sharper near the camera,
	coarser far away).
	*/
	f32 shadowSplit = 0.75f;

	/*! \brief Whether two cascades' shadows are mixed where one takes over from the other.

	Without, their border can be seen: a line across the shadows that runs along with the camera. It
	costs a second lookup for every lit pixel; off, the Scene draws the built-in Lit shaders and
	their variants with twins that look up one cascade. It does so by itself with a single cascade
	and without shadows. Shaders of a game's own that mix them cost the same either way.
	*/
	bool mixCascades = true;
};

/*! \brief Light radiating from a point, fading to exactly zero at its range; with spotAngle, a spot
light.

Falloff: (1 - (d / range)^2)^2, a smooth window that needs no cut-off test in the shader.

A spot light (spotAngle > 0) shines only into a cone around direction: full inside spotAngle * (1 -
spotSoftness) from its axis, fading to nothing at spotAngle (the factor saturate((cos - cos outer) /
(cos inner - cos outer))^2). It is drawn with spot shaders (Material::spotShader) and culled and
scissored by a sphere around its cone: a narrow cone covers fewer pixels than a point light of the
same range.
*/
struct PointLight {
	Point3 position = Point3(0.0f);	/*!< \brief World space, or the node's local space when node is set. */
	Color color = Colors::White;	/*!< \brief The light's colour. */
	f32 intensity = 1.0f;			/*!< \brief Scales the colour; may exceed 1. */
	f32 range = 10.0f;				/*!< \brief Where the light ends; above 0. */
	bool enabled = false;			/*!< \brief Whether it shines. */

	/*! \brief The cone's axis, the way the light travels.

	In world space, or the node's local space when node is set; its length does not matter.
	*/
	Vector3 direction = Vector3(0.0f, -1.0f, 0.0f);
	f32 spotAngle = 0.0f;		/*!< \brief The cone's half angle in radians, below pi; 0: a point light. */
	f32 spotSoftness = 0.25f;	/*!< \brief The part of spotAngle over which the light fades, 0 to 1. */

	/*! \brief Whether a spot light casts shadows (after Scene::initSpotShadows).

	For a spotAngle up to 80 degrees; opaque and alpha-tested casters darken it. Each frame the
	shadow-casting spots in view that cover the most of the screen get the maps; the others stay
	unshadowed. Forward and Deferred light a shadowed spot as any spot (Deferred with its own light
	pass shader); DeferredSpu draws it as a forward pass over every lit object, as Forward does.
	Point lights cast no shadows.
	*/
	bool castShadows = false;

	/*! \brief Optional: the light follows this node.

	Not owned: clear it before destroying the node.
	*/
	const SceneNode *node = nullptr;
};

/*! \brief Everything a scene lights its objects with (Scene::lighting()).

Ambient and directional light go into the base pass shader once per frame; how point lights are
drawn depends on the LightingMode (see Scene and ShaderProgram::StandardParams).
*/
struct Lighting {
	/*! \brief Ambient light, from above when ambientGround differs.

	A surface drawn with an environment shader (Material::envShader, while the scene has an
	environment) gets a blend of the two by how far its normal faces up (world y), as under a sky;
	other shaders take ambient alone. The same colour in both: flat ambient light.
	*/
	Color ambient = Color(0.08f, 0.08f, 0.1f);

	/*! \brief Ambient light from below, for environment shaders (see ambient). */
	Color ambientGround = Color(0.08f, 0.08f, 0.1f);
	DirectionalLight directional;		/*!< \brief The sun. */
	PointLight points[kMaxPointLights];	/*!< \brief Point and spot lights, off until enabled. */
};

} // namespace nucleus

#endif
