#ifndef NUCLEUS_BUILTIN_SHADERS_HPP
#define NUCLEUS_BUILTIN_SHADERS_HPP

// Cg sources shipped with the engine, compiled at run time with ShaderProgram::compile.
namespace nucleus {
namespace BuiltinShaders {

// Unlit: vertex colour times a tint.
//   uniform float4x4 modelViewProj   (vertex)  set with ShaderProgram::setVertexConst(Matrix4)
//   uniform float4   tint            (vertex)
extern const char kUnlitVertex[];
extern const char kUnlitFragment[];

} // namespace BuiltinShaders
} // namespace nucleus

#endif
