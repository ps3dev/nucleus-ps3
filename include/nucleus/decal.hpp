#ifndef NUCLEUS_DECAL_HPP
#define NUCLEUS_DECAL_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/math.hpp>

namespace nucleus {

class Texture;

// A mark projected onto the scene's surfaces: scorch marks, dirt, cracks, stains, shadows
// (Scene::addDecal). It is a box in the world; the opaque and alpha-tested surfaces inside it
// get the texture, projected along the box's y axis from above (+y) down, whatever their shape.
// Texture x runs along the box's +x, texture y (down) along its +z.
//
// The decal multiplies the lit surface: result = lit * lerp(1, texture * color, alpha), with
// alpha = texture alpha * color.a. So it takes the surface's lighting and shadows in every
// lighting mode, highlights included, but it can only darken and tint, not brighten (white paint
// on a dark floor does not show).
//
//   Decal scorch;
//   scorch.position = Point3(0, -1, 0);       // on the floor
//   scorch.size = Vector3(2, 0.5f, 2);        // height: 0.25 above and below it
//   scorch.texture = &scorchTexture;          // alpha 0 along its borders
//   scene.addDecal(&scorch);
//
// Relief (normalMap): the decal also bends the surface's normals, so cracks and dents catch the
// light, from every light and in the reflections. In the deferred lighting modes only (they
// store the normals): Forward draws just the texture. On top of the surface's own normal map; the
// shape itself, its outline and its depth stay as they are. Materials with shaders of their own
// (not BuiltinShaders Lit and its twins) take it from the light buffer's lights only.
struct Decal {
	Point3 position = Point3(0.0f);			// the box's centre
	Quat orientation = Quat::identity();	// normalized; identity projects straight down
	Vector3 size = Vector3(1.0f);			// the box's full edge lengths, above 0
	const Texture *texture = nullptr;		// not owned; nullptr: no colour, only the relief
	// Tangent-space normals as Material::normalMap (Textures::createNormalMap), flat along its
	// borders; read at the texture's coordinates. Not owned; nullptr: no relief. Its flat parts
	// change nothing, whatever the texture's alpha.
	const Texture *normalMap = nullptr;
	f32 relief = 1.0f;						// the normal map's strength; 0: none
	Color color = Colors::White;			// times the texture; a: the opacity, of the relief too
	Vector4 uvTransform = Vector4(1.0f, 1.0f, 0.0f, 0.0f);	// uv * xy + zw: a part of an atlas
	f32 edgeFade = 0.3f;	// fades out over this part of the half height towards top and bottom (0: hard)
	// The angle between a surface's normal and the box's +y (radians, up to pi / 2): full up to
	// fadeStart, gone from fadeEnd on, so the texture does not smear down walls.
	f32 fadeStart = 0.8f;	// 46 degrees
	f32 fadeEnd = 1.3f;		// 74 degrees
	bool visible = true;
};

} // namespace nucleus

#endif
