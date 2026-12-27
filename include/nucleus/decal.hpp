/*! \file nucleus/decal.hpp
\brief Marks projected onto a scene's surfaces.
*/

#ifndef NUCLEUS_DECAL_HPP
#define NUCLEUS_DECAL_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/math.hpp>

namespace nucleus {

class Texture;

/*! \brief A mark projected onto the scene's surfaces: scorch marks, dirt, cracks, stains, shadows
(Scene::addDecal).

It is a box in the world; the opaque and alpha-tested surfaces inside it get the texture, projected
along the box's y axis from above (+y) down, whatever their shape. Texture x runs along the box's
+x, texture y (down) along its +z.

The decal multiplies the lit surface: result = lit * lerp(1, texture * color, alpha), with alpha =
texture alpha * color.a. So it takes the surface's lighting and shadows in every lighting mode,
highlights included, but it can only darken and tint, not brighten (white paint on a dark floor does
not show).

\code
Decal scorch;
scorch.position = Point3(0, -1, 0);       // on the floor
scorch.size = Vector3(2, 0.5f, 2);        // height: 0.25 above and below it
scorch.texture = &scorchTexture;          // alpha 0 along its borders
scene.addDecal(&scorch);
\endcode

Relief (normalMap): the decal also bends the surface's normals, so cracks and dents catch the light,
from every light and in the reflections. In the deferred lighting modes only (they store the
normals): Forward draws just the texture. It goes on top of the surface's own normal map; the shape
itself, its outline and its depth stay as they are. Materials with shaders of their own (not
BuiltinShaders Lit and its twins) take it from the light buffer's lights only.
*/
struct Decal {
	Point3 position = Point3(0.0f);	/*!< \brief The box's centre, in the world. */
	/*! \brief The box's rotation, normalized; identity projects straight down. */
	Quat orientation = Quat::identity();
	Vector3 size = Vector3(1.0f);		/*!< \brief The box's full edge lengths, above 0. */
	const Texture *texture = nullptr;	/*!< \brief The mark; not owned. nullptr: no colour, only the relief. */

	/*! \brief Optional relief: tangent-space normals as Material::normalMap
	(Textures::createNormalMap).

	Flat along its borders; read at the texture's coordinates. Its flat parts change nothing,
	whatever the texture's alpha. Not owned; nullptr: no relief.
	*/
	const Texture *normalMap = nullptr;
	f32 relief = 1.0f;	/*!< \brief The normal map's strength; 0: none. */
	/*! \brief Times the texture; its alpha is the opacity, of the relief too. */
	Color color = Colors::White;
	/*! \brief Texture coordinates are uv * xy + zw: a part of an atlas. */
	Vector4 uvTransform = Vector4(1.0f, 1.0f, 0.0f, 0.0f);
	/*! \brief Fades out over this part of the half height towards top and bottom (0: hard). */
	f32 edgeFade = 0.3f;

	/*! \brief The angle up to which the decal is full, in radians (46 degrees).

	It is the angle between a surface's normal and the box's +y, up to pi / 2. Between fadeStart and
	fadeEnd the decal fades out, so the texture does not smear down walls.
	*/
	f32 fadeStart = 0.8f;
	f32 fadeEnd = 1.3f;		/*!< \brief The angle from which on the decal is gone, in radians (74 degrees). */
	bool visible = true;	/*!< \brief Whether it is drawn. */

	/*! \brief Marks the single pixels along edges too, which decals otherwise miss.

	For marks that stand out on surfaces with holes (fences, grates, leaves), whose edges would show as
	bright rims. In the deferred lighting modes only, and where no material with a shader of its own (not
	BuiltinShaders Lit and its twins) reaches into the box. Costs about 90 % more GPU time,
	and the texture's maxAnisotropy has no effect.
	*/
	bool cleanEdges = false;
};

} // namespace nucleus

#endif
