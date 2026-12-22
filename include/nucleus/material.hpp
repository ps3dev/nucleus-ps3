#ifndef NUCLEUS_MATERIAL_HPP
#define NUCLEUS_MATERIAL_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>
#include <nucleus/math.hpp>

namespace nucleus {

class ShaderProgram;
class Texture;

// How a material's pixels combine with what is already drawn. Alpha is the shader's output
// alpha: vertex colour alpha * materialDiffuse alpha * diffuse map alpha for the built-ins.
enum class BlendMode : u8 {
	Opaque,		// replaces; writes depth
	AlphaTest,	// opaque, but pixels with alpha below alphaCutoff are dropped (foliage, fences)
	AlphaBlend,	// src * alpha + dst * (1 - alpha); no depth writes, drawn after the opaque ones
	Additive,	// dst + src * alpha (glow, fire); no depth writes, drawn after the opaque ones
};

// Surface description drawn with a shader. The scene renderer uploads the fields to the
// shader's standard material constants (see ShaderProgram::StandardParams), when present:
//   materialDiffuse  = diffuse (rgba)
//   materialSpecular = specular.rgb, shininess in w
//   uvTransform      = uvTransform: mesh uv * xy + zw (e.g. (8, 8, 0, 0) tiles a texture 8 times)
//   diffuseMap       = diffuseMap bound to that sampler; nullptr: a white texture
//   normalMap        = normalMap (tangent-space normals, rgb = n * 0.5 + 0.5, as glTF stores
//                      them); nullptr: a flat normal. Only normal-mapped shaders read it
//                      (BuiltinShaders LitNormalMap and its twins), on meshes with tangents;
//                      the scene's deferred passes follow the shader.
// Point lights: when lightShader is set, every point light whose range reaches the object
// draws it once more with lightShader, blended additively over the shader's result (same
// constants as above, plus lightPosition and lightColor). nullptr: no point lighting.
// Spot lights (PointLight::spotAngle > 0) draw with spotShader instead (also lightSpot, the
// cone: BuiltinShaders LitSpot and its twins); nullptr: with lightShader, which lights them
// as point lights unless it applies lightSpot itself.
// AlphaBlend and Additive materials get no point light passes.
// envShader: drawn instead of shader while the scene has an environment (Scene::setEnvironment):
// BuiltinShaders LitEnv and its twins, the same with ambient light from above and below and the
// environment's reflection. nullptr: shader, always (no reflection, flat ambient light).
// blend: see BlendMode. Blended materials are drawn back to front by bounding sphere centre,
// after every opaque and alpha-tested one; overlapping blended objects can still sort wrong.
// doubleSided: drawn without face culling (the renderer's cull mode is ignored for it).
// Each material gets a unique id used to sort draws; a copy shares the id.
class Material {
public:
	Material();
	explicit Material(ShaderProgram *shader, const Color &diffuse = Colors::White);

	ShaderProgram *shader = nullptr;
	ShaderProgram *lightShader = nullptr;
	ShaderProgram *spotShader = nullptr;
	ShaderProgram *envShader = nullptr;
	const Texture *diffuseMap = nullptr;	// not owned
	const Texture *normalMap = nullptr;		// not owned
	Color diffuse = Colors::White;
	Color specular = Color(0.5f, 0.5f, 0.5f);
	f32 shininess = 32.0f;
	Vector4 uvTransform = Vector4(1.0f, 1.0f, 0.0f, 0.0f);
	BlendMode blend = BlendMode::Opaque;
	f32 alphaCutoff = 0.5f;		// AlphaTest: pixels with alpha >= alphaCutoff are kept
	bool doubleSided = false;
	bool castShadows = true;	// Opaque and AlphaTest only (DirectionalLight::castShadows)

	u16 id() const { return id_; }

private:
	u16 id_;
};

} // namespace nucleus

#endif
