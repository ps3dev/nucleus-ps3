#ifndef NUCLEUS_BUILTIN_SHADERS_HPP
#define NUCLEUS_BUILTIN_SHADERS_HPP

// Cg sources shipped with the engine, compiled at run time with ShaderProgram::compile.
// They use the standard constant names (ShaderProgram::StandardParams), so the scene
// renderer feeds them without extra code.
namespace nucleus {
namespace BuiltinShaders {

// Unlit: vertex colour times materialDiffuse.
//   uses modelViewProj, materialDiffuse
extern const char kUnlitVertex[];
extern const char kUnlitFragment[];

// Debug: view-space normal as colour (rgb = n * 0.5 + 0.5) times materialDiffuse.
// Shows the shape of unlit geometry and verifies normals before lighting.
//   uses modelViewProj, normalMatrix, materialDiffuse
extern const char kNormalsVertex[];
extern const char kNormalsFragment[];

} // namespace BuiltinShaders
} // namespace nucleus

#endif
