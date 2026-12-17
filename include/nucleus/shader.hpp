#ifndef NUCLEUS_SHADER_HPP
#define NUCLEUS_SHADER_HPP

#include <ppu-types.h>
#include <rsx/rsx.h>
#include <rsx/rsxcgc.h>

#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

// A vertex + fragment program pair compiled from Cg source at run time (librsxcgc).
// The vertex ucode stays in main memory (it is sent inline through the command buffer);
// the fragment ucode is copied to RSX local memory.
class ShaderProgram {
public:
	// Constants the scene renderer fills when a program declares them (vertex program,
	// matched by name; nullptr when absent). Write shaders against these names.
	struct StandardParams {
		rsxProgramConst *modelViewProj = nullptr;	// float4x4: projection * view * model
		rsxProgramConst *modelView = nullptr;		// float4x4: view * model
		rsxProgramConst *model = nullptr;			// float4x4: model (world)
		rsxProgramConst *normalMatrix = nullptr;	// float4x4: inverse transpose of modelView, upper 3x3
		rsxProgramConst *materialDiffuse = nullptr;	// float4
		rsxProgramConst *materialSpecular = nullptr;	// float4: rgb, shininess in w
	};

	ShaderProgram() = default;
	~ShaderProgram();

	ShaderProgram(const ShaderProgram &) = delete;
	ShaderProgram &operator=(const ShaderProgram &) = delete;

	// Compiles both programs (entry point "main"). defines are passed to both as -D options,
	// e.g. { "MAX_POINT_LIGHTS=4", "USE_SPECULAR" }. name labels the compiler messages.
	// The compiler log is printed to TTY on errors or warnings.
	Result compile(const char *name, const char *vertexSource, const char *fragmentSource,
				   const char *const *defines = nullptr, u32 defineCount = 0);
	// Same, reading the sources from files (e.g. "/dev_hdd0/game/<ID>/USRDIR/lit.vcg").
	Result compileFiles(const char *vertexPath, const char *fragmentPath,
						const char *const *defines = nullptr, u32 defineCount = 0);
	void release();

	bool valid() const { return vp_ != nullptr && fp_ != nullptr; }

	// Loads both programs into RSX state.
	void bind(gcmContextData *context) const;

	// Lookups; -1 / nullptr when the program has no such input (the compiler drops unused ones).
	s32 vertexAttrib(const char *name) const;
	s32 textureUnit(const char *name) const;
	rsxProgramConst *vertexConst(const char *name) const;
	rsxProgramConst *fragmentConst(const char *name) const;

	// Sets a vertex program constant (float, float4 or matrix: the size comes from the program).
	// Ignored when param is nullptr.
	void setVertexConst(gcmContextData *context, const rsxProgramConst *param, const f32 *value) const;
	// Uploads a vectormath matrix for a Cg float4x4 used as mul(M, v): the engine's single
	// place that converts vectormath (column-major) to the row-by-row constant layout.
	void setVertexConst(gcmContextData *context, const rsxProgramConst *param, const Matrix4 &m) const;
	void setVertexConst(gcmContextData *context, const rsxProgramConst *param, const Vector4 &v) const;
	// Patches a fragment program constant in the ucode in RSX memory; executed in command order.
	void setFragmentConst(gcmContextData *context, const rsxProgramConst *param, const f32 *value) const;

	const StandardParams &standardParams() const { return standard_; }
	// Unique per successful compile, non-zero; used to sort draws by program.
	u16 id() const { return id_; }

	rsxVertexProgram *vertexProgram() const { return vp_; }
	rsxFragmentProgram *fragmentProgram() const { return fp_; }

private:
	rsxCgcResult vpResult_ = {};
	rsxCgcResult fpResult_ = {};
	rsxVertexProgram *vp_ = nullptr;
	rsxFragmentProgram *fp_ = nullptr;
	void *vpUcode_ = nullptr;
	void *fpUcode_ = nullptr;	// RSX local copy
	u32 fpOffset_ = 0;
	StandardParams standard_;
	u16 id_ = 0;
};

} // namespace nucleus

#endif
