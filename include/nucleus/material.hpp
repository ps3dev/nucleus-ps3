/*! \file nucleus/material.hpp
\brief Surface descriptions.
*/

#ifndef NUCLEUS_MATERIAL_HPP
#define NUCLEUS_MATERIAL_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/math.hpp>

namespace nucleus {

class ShaderProgram;
class Texture;

/*! \brief How a material's pixels combine with what is already drawn.

Alpha is the shader's output alpha: vertex colour alpha * materialDiffuse alpha * diffuse map alpha
for the built-in shaders.
*/
enum class BlendMode : u8 {
	Opaque,		/*!< \brief Replaces; writes depth. */
	AlphaTest,	/*!< \brief Opaque, but pixels with alpha below alphaCutoff are dropped (foliage, fences). */
	AlphaBlend,	/*!< \brief src * alpha + dst * (1 - alpha); no depth writes, drawn after the opaque ones. */
	Additive,	/*!< \brief dst + src * alpha (glow, fire); no depth writes, drawn after the opaque ones. */
};

/*! \brief A surface description, drawn with a shader.

The scene renderer uploads the fields to the shader's standard constants
(ShaderProgram::StandardParams) when it declares them: materialDiffuse takes diffuse,
materialSpecular the specular colour with the shininess in w, uvTransform and the maps the fields of
their names.

Blended materials are drawn back to front by bounding sphere centre, after every opaque and
alpha-tested one; overlapping blended objects can still sort wrong.

Each material gets a unique id used to sort draws; a copy shares the id.
*/
class Material {
public:
	/*! \brief A white material without a shader: set one before drawing with it. */
	Material();

	/*! \brief A material drawn with a shader.

	\param shader The shader; not owned.
	\param diffuse The diffuse colour.
	*/
	explicit Material(ShaderProgram *shader, const Color &diffuse = Colors::White);

	ShaderProgram *shader = nullptr;	/*!< \brief Draws the surface; not owned. */

	/*! \brief Point light pass (e.g. BuiltinShaders LitPoint); not owned. nullptr: no point
	lighting.

	Every point light whose range reaches the object draws it once more with this shader, blended
	additively over the shader's result (the same constants, plus lightPosition and lightColor).
	AlphaBlend and Additive materials get no point light passes.
	*/
	ShaderProgram *lightShader = nullptr;

	/*! \brief Spot light pass (e.g. BuiltinShaders LitSpot); not owned.

	Draws spot lights (PointLight::spotAngle > 0) in place of lightShader, with the cone in
	lightSpot. nullptr: they draw with lightShader, which lights them as point lights unless it
	applies lightSpot itself.
	*/
	ShaderProgram *spotShader = nullptr;

	/*! \brief Drawn instead of shader while the scene has an environment (Scene::setEnvironment);
	not owned.

	BuiltinShaders LitEnv and its twins: the same with ambient light from above and below and the
	environment's reflection. nullptr: shader, always (no reflection, flat ambient light).
	*/
	ShaderProgram *envShader = nullptr;

	/*! \brief Colour and alpha, times diffuse; not owned. nullptr: white. */
	const Texture *diffuseMap = nullptr;

	/*! \brief Tangent-space normals, rgb = n * 0.5 + 0.5, as glTF stores them; not owned. nullptr:
	a flat normal.

	Only normal-mapped shaders read it (BuiltinShaders LitNormalMap and its twins), on meshes with
	tangents; the scene's deferred passes follow the shader.
	*/
	const Texture *normalMap = nullptr;

	/*! \brief Three more colour textures for the ground shaders (BuiltinShaders LitGround and its
	twins), mixed with diffuseMap by weightMap; not owned. nullptr: white.

	All four repeat with uvTransform. Other shaders do not read them.
	*/
	const Texture *layerMaps[3] = {};

	/*! \brief How much of each texture the ground shaders mix; not owned. nullptr: diffuseMap alone.

	Its r, g, b and a are the shares of diffuseMap and layerMaps[0] to [2]: they should add up to 1.
	It lies on the mesh's own uvs, without uvTransform: once over a Terrain. Create it with clamped
	wrap modes, or opposite edges mix.
	*/
	const Texture *weightMap = nullptr;
	Color diffuse = Colors::White;	/*!< \brief The surface's colour and alpha. */
	Color specular = Color(0.5f, 0.5f, 0.5f);	/*!< \brief The highlights' colour (its alpha is not used). */
	f32 shininess = 32.0f;	/*!< \brief The highlights' exponent: larger is smaller and sharper. */
	/*! \brief Texture coordinates are the mesh's uv * xy + zw: (8, 8, 0, 0) tiles a texture 8 times. */
	Vector4 uvTransform = Vector4(1.0f, 1.0f, 0.0f, 0.0f);
	BlendMode blend = BlendMode::Opaque;	/*!< \brief How its pixels combine with what is drawn. */
	f32 alphaCutoff = 0.5f;	/*!< \brief AlphaTest: pixels with alpha >= alphaCutoff are kept. */
	bool doubleSided = false;	/*!< \brief Drawn without face culling (the renderer's cull mode is ignored). */
	/*! \brief Whether it casts shadows (DirectionalLight::castShadows); Opaque and AlphaTest only. */
	bool castShadows = true;

	/*! \brief Returns the material's id, which a copy shares. */
	u16 id() const { return id_; }

private:
	u16 id_;
};

} // namespace nucleus

#endif
