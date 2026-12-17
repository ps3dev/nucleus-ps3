#ifndef NUCLEUS_BUILTIN_SHADERS_HPP
#define NUCLEUS_BUILTIN_SHADERS_HPP

#include <nucleus/result.hpp>

// Shaders shipped with the engine. Their sources are in shaders/ (nucleus_<name>.vcg / .fcg);
// the build compiles them offline with rsx-cgc and links them into libnucleus.a, so loading one
// costs no compile at run time. They use the standard constant names
// (ShaderProgram::StandardParams), so the scene renderer feeds them without extra code.
namespace nucleus {

class ShaderProgram;

namespace BuiltinShaders {

enum class Id {
	// Vertex colour times materialDiffuse.
	//   uses modelViewProj, materialDiffuse
	Unlit,
	// Debug: view-space normal as colour (rgb = n * 0.5 + 0.5) times materialDiffuse.
	// Shows the shape of unlit geometry and verifies normals before lighting.
	//   uses modelViewProj, normalMatrix, materialDiffuse
	Normals,
	// Per-pixel Blinn-Phong in view space: ambient plus diffuse and specular from the
	// directional light and kMaxPointLights point lights. Colour = vertex colour *
	// materialDiffuse * light + materialSpecular.rgb * specular light (shininess in w).
	// For fewer point lights (cheaper, about 18 fragment instructions each), compile
	// shaders/nucleus_lit.fcg at run time with the define POINT_LIGHTS=0..4.
	//   uses modelViewProj, modelView, normalMatrix, materialDiffuse, materialSpecular,
	//   ambientColor, dirLightDirection, dirLightColor, pointLight<i>Position, pointLight<i>Color
	Lit,
};

// Sets up program with the built-in shader (ShaderProgram::load on the linked-in binaries).
Result load(ShaderProgram &program, Id id);

} // namespace BuiltinShaders
} // namespace nucleus

#endif
