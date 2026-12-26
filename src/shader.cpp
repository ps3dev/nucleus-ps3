#include <nucleus/shader.hpp>

#include <rsx/rsx_shader_program.h>

#include <nucleus/clock.hpp>
#include <nucleus/renderer.hpp>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace nucleus {

static_assert(ShaderProgram::kFragmentCopies == Renderer::kFramesInFlight, "a fragment ucode copy per frame in flight");

namespace {

constexpr u32 kMaxDefines = 16;
constexpr u32 kMaxDefineLength = 128;
constexpr u32 kUcodeAlignment = 64;

// Reads a whole text file into a NUL-terminated malloc'd buffer.
char *readTextFile(const char *path)
{
	FILE *f = fopen(path, "rb");
	if (!f) {
		printf("nucleus: cannot open %s\n", path);
		return nullptr;
	}
	char *text = nullptr;
	if (fseek(f, 0, SEEK_END) == 0) {
		const long size = ftell(f);
		if (size >= 0 && fseek(f, 0, SEEK_SET) == 0) {
			text = static_cast<char *>(malloc(static_cast<size_t>(size) + 1));
			if (text) {
				if (fread(text, 1, static_cast<size_t>(size), f) == static_cast<size_t>(size)) {
					text[size] = '\0';
				} else {
					free(text);
					text = nullptr;
				}
			}
		}
	}
	fclose(f);
	if (!text)
		printf("nucleus: cannot read %s\n", path);
	return text;
}

// Compiles one program; the result stays owned by res.
Result compileOne(const char *name, const char *source, const char *profile,
				  const char *const *defines, u32 defineCount, rsxCgcResult *res)
{
	char defineArgs[kMaxDefines][kMaxDefineLength];
	const char *args[6 + kMaxDefines];
	u32 n = 0;

	args[n++] = "-profile";
	args[n++] = profile;
	args[n++] = "-entry";
	args[n++] = "main";
	args[n++] = "-quiet";
	for (u32 i = 0; i < defineCount; ++i) {
		snprintf(defineArgs[i], kMaxDefineLength, "-D%s", defines[i]);
		args[n++] = defineArgs[i];
	}

	const u64 start = Clock::now();
	rsxCgcCompile(name, source, args, static_cast<int>(n), res);
	const f64 ms = Clock::toSeconds(Clock::now() - start) * 1000.0;

	const bool failed = res->errors != 0 || !res->program;
	printf("nucleus: %s (%s): %s in %.2f ms\n", name, profile, failed ? "failed" : "compiled", ms);
	if (res->log && res->log[0])
		printf("%s", res->log);
	return failed ? Result::ErrShaderCompile : Result::Ok;
}

bool isProgram(const void *data, u16 profile)
{
	const rsxShaderProgram *p = static_cast<const rsxShaderProgram *>(data);
	return p && p->magic == RSX_SHADER_MAGIC && p->version == RSX_SHADER_VERSION && p->profile == profile;
}

} // namespace

ShaderProgram::~ShaderProgram()
{
	release();
}

Result ShaderProgram::compile(const char *name, const char *vertexSource, const char *fragmentSource,
							  const char *const *defines, u32 defineCount)
{
	if (!vertexSource || !fragmentSource || defineCount > kMaxDefines || (defineCount && !defines))
		return Result::ErrInvalidArgument;

	release();
	if (!name)
		name = "shader";

	Result r = compileOne(name, vertexSource, "rsx_vp", defines, defineCount, &vpResult_);
	if (ok(r))
		r = compileOne(name, fragmentSource, "rsx_fp", defines, defineCount, &fpResult_);
	if (!ok(r)) {
		release();
		return r;
	}

	vp_ = static_cast<rsxVertexProgram *>(vpResult_.program);
	fp_ = static_cast<rsxFragmentProgram *>(fpResult_.program);
	return finishSetup();
}

Result ShaderProgram::load(const char *name, const void *vertexProgram, const void *fragmentProgram)
{
	if (!isProgram(vertexProgram, RSX_SHADER_VERTEX) || !isProgram(fragmentProgram, RSX_SHADER_FRAGMENT)) {
		printf("nucleus: %s: not a precompiled vertex + fragment program\n", name ? name : "shader");
		return Result::ErrInvalidArgument;
	}
	release();
	// librsx only reads the containers; its API takes them non-const.
	vp_ = static_cast<rsxVertexProgram *>(const_cast<void *>(vertexProgram));
	fp_ = static_cast<rsxFragmentProgram *>(const_cast<void *>(fragmentProgram));
	return finishSetup();
}

// Shared by compile() and load(): the fragment ucode copies and the parameter lookups.
Result ShaderProgram::finishSetup()
{
	u32 size = 0;
	rsxVertexProgramGetUCode(vp_, &vpUcode_, &size);

	void *ucode = nullptr;
	rsxFragmentProgramGetUCode(fp_, &ucode, &size);
	for (u32 i = 0; i < kFragmentCopies; ++i) {
		fpUcode_[i] = rsxMemalign(kUcodeAlignment, size);
		if (!fpUcode_[i]) {
			release();
			return Result::ErrRsxAlloc;
		}
		memcpy(fpUcode_[i], ucode, size);
		rsxAddressToOffset(fpUcode_[i], &fpOffset_[i]);
	}
	fpCopy_ = 0;

	standard_.modelViewProj = vertexConst("modelViewProj");
	standard_.modelView = vertexConst("modelView");
	standard_.model = vertexConst("model");
	standard_.normalMatrix = vertexConst("normalMatrix");
	standard_.materialDiffuse = vertexConst("materialDiffuse");
	standard_.materialSpecular = vertexConst("materialSpecular");
	standard_.uvTransform = vertexConst("uvTransform");
	standard_.joints = vertexConst("joints[0]");
	if (standard_.joints && standard_.joints->res != RSX_SHADER_RES_CONST)
		standard_.joints = nullptr;
	standard_.diffuseMap = textureUnit("diffuseMap");
	standard_.normalMap = textureUnit("normalMap");
	standard_.layerMap[0] = textureUnit("layerMap1");
	standard_.layerMap[1] = textureUnit("layerMap2");
	standard_.layerMap[2] = textureUnit("layerMap3");
	standard_.weightMap = textureUnit("weightMap");
	standard_.lightPosition = vertexConst("lightPosition");
	standard_.lightColor = vertexConst("lightColor");
	standard_.lightSpot = vertexConst("lightSpot");
	standard_.viewScale = vertexConst("viewScale");
	standard_.ambientColor = fragmentConst("ambientColor");
	standard_.ambientUp = fragmentConst("ambientUp");
	standard_.dirLightDirection = fragmentConst("dirLightDirection");
	standard_.dirLightColor = fragmentConst("dirLightColor");
	standard_.deferredParams = fragmentConst("deferredParams");
	standard_.lightBuffer = textureUnit("lightBuffer");
	standard_.aoBuffer = textureUnit("aoBuffer");
	standard_.normalBuffer = textureUnit("normalBuffer");
	standard_.shadowX = fragmentConst("shadowX");
	standard_.shadowY = fragmentConst("shadowY");
	standard_.shadowZ = fragmentConst("shadowZ");
	standard_.shadowCascade[0] = fragmentConst("shadowCascade0");
	standard_.shadowCascade[1] = fragmentConst("shadowCascade1");
	standard_.shadowCascade[2] = fragmentConst("shadowCascade2");
	standard_.shadowCascade[3] = fragmentConst("shadowCascade3");
	standard_.shadowSplits = fragmentConst("shadowSplits");
	standard_.shadowStep[0] = fragmentConst("shadowStep1");
	standard_.shadowStep[1] = fragmentConst("shadowStep2");
	standard_.shadowStep[2] = fragmentConst("shadowStep3");
	standard_.shadowDistances = fragmentConst("shadowDistances");
	standard_.shadowFade = fragmentConst("shadowFade");
	standard_.shadowMap = textureUnit("shadowMap");
	standard_.spotShadow[0] = vertexConst("spotShadowX");
	standard_.spotShadow[1] = vertexConst("spotShadowY");
	standard_.spotShadow[2] = vertexConst("spotShadowZ");
	standard_.spotShadow[3] = vertexConst("spotShadowW");
	standard_.spotShadowParams = vertexConst("spotShadowParams");
	standard_.spotShadowMap = textureUnit("spotShadowMap");
	standard_.env[0] = fragmentConst("envX");
	standard_.env[1] = fragmentConst("envY");
	standard_.env[2] = fragmentConst("envZ");
	standard_.envMap = textureUnit("envMap");
	standard_.envLod = vertexConst("envLod");

	findMatrices();

	static u16 nextId = 1;
	id_ = nextId++;
	if (nextId == 0)
		nextId = 1;
	return Result::Ok;
}

// The vertex program's float4x4 constants whose rows can go up in one block. The parameter table has a
// matrix's rows right behind it, named "m[0]", "m[1]", ...; the compiler gives a row the program does
// not read no register (or drops it from the end), and that register can hold something else.
void ShaderProgram::findMatrices()
{
	matrixCount_ = 0;
	const rsxProgramConst *params = rsxVertexProgramGetConsts(vp_);
	const char *strings = reinterpret_cast<const char *>(vp_) + vp_->strings;
	const u32 total = vp_->parameterCount;
	for (u32 i = 0; i < total && matrixCount_ < kMaxMatrices; ++i) {
		const rsxProgramConst &m = params[i];
		if (m.var != RSX_SHADER_UNIFORM || m.type != RSX_SHADER_TYPE_FLOAT || m.rows != 4 || m.cols != 4)
			continue;
		const char *name = strings + m.name;
		const size_t length = strlen(name);
		MatrixRows rows;
		rows.param = &m;
		bool block = true;
		for (u32 r = 0; r < 4 && i + 1 + r < total; ++r) {
			const rsxProgramConst &row = params[i + 1 + r];
			const char *rowName = strings + row.name;
			if (strncmp(rowName, name, length) != 0 || rowName[length] != '[' ||
				static_cast<u32>(atoi(rowName + length + 1)) != r)
				continue;
			if (row.res != RSX_SHADER_RES_CONST)
				continue;
			if (!rows.count) {
				rows.index = row.index;
				rows.first = static_cast<u8>(r);
			} else if (r != static_cast<u32>(rows.first + rows.count) || row.index != rows.index + rows.count) {
				block = false;
			}
			++rows.count;
		}
		if (block)
			matrices_[matrixCount_++] = rows;
	}
}

Result ShaderProgram::compileFiles(const char *vertexPath, const char *fragmentPath,
								   const char *const *defines, u32 defineCount)
{
	if (!vertexPath || !fragmentPath)
		return Result::ErrInvalidArgument;
	char *vs = readTextFile(vertexPath);
	char *fs = vs ? readTextFile(fragmentPath) : nullptr;
	Result r = Result::ErrFileRead;
	if (vs && fs)
		r = compile(vertexPath, vs, fs, defines, defineCount);
	free(vs);
	free(fs);
	return r;
}

void ShaderProgram::release()
{
	for (u32 i = 0; i < kFragmentCopies; ++i) {
		if (fpUcode_[i])
			rsxFree(fpUcode_[i]);
		fpUcode_[i] = nullptr;
		fpOffset_[i] = 0;
	}
	fpCopy_ = 0;
	// rsxCgcFreeResult accepts a zeroed result.
	rsxCgcFreeResult(&vpResult_);
	rsxCgcFreeResult(&fpResult_);
	vpResult_ = rsxCgcResult();
	fpResult_ = rsxCgcResult();
	vp_ = nullptr;
	fp_ = nullptr;
	vpUcode_ = nullptr;
	standard_ = StandardParams();
	matrixCount_ = 0;
	id_ = 0;
}

void ShaderProgram::bind(gcmContextData *context) const
{
	if (!valid())
		return;
	rsxLoadVertexProgram(context, vp_, vpUcode_);
	rsxLoadFragmentProgramLocation(context, fp_, fpOffset_[fpCopy_], GCM_LOCATION_RSX);
	// Pass on only the vertex outputs the fragment program reads (librsx's vertex program load
	// enables all the vertex program writes).
	rsxSetVertexAttribOutputMask(context, fp_->program.fragment.inputMask);
}

s32 ShaderProgram::vertexAttrib(const char *name) const
{
	return vp_ ? rsxVertexProgramGetAttribIndex(vp_, name) : -1;
}

s32 ShaderProgram::textureUnit(const char *name) const
{
	return fp_ ? rsxFragmentProgramGetAttribIndex(fp_, name) : -1;
}

rsxProgramConst *ShaderProgram::vertexConst(const char *name) const
{
	return vp_ ? rsxVertexProgramGetConst(vp_, name) : nullptr;
}

rsxProgramConst *ShaderProgram::fragmentConst(const char *name) const
{
	return fp_ ? rsxFragmentProgramGetConst(fp_, name) : nullptr;
}

void ShaderProgram::setVertexConst(gcmContextData *context, const rsxProgramConst *param, const f32 *value) const
{
	if (vp_ && param)
		rsxSetVertexProgramParameter(context, vp_, param, value);
}

void ShaderProgram::setVertexConst(gcmContextData *context, const rsxProgramConst *param, const Matrix4 &m) const
{
	if (!vp_ || !param)
		return;
	// vectormath stores columns; the constant registers take rows.
	const Matrix4 rows = transpose(m);
	for (u32 i = 0; i < matrixCount_; ++i) {
		const MatrixRows &at = matrices_[i];
		if (at.param != param)
			continue;
		if (at.count)
			rsxLoadVertexProgramParameterBlock(context, at.index, at.count,
											   reinterpret_cast<const f32 *>(&rows) + at.first * 4);
		return;
	}
	rsxSetVertexProgramParameter(context, vp_, param, reinterpret_cast<const f32 *>(&rows));
}

void ShaderProgram::setVertexConst(gcmContextData *context, const rsxProgramConst *param, const Vector4 &v) const
{
	if (vp_ && param)
		rsxSetVertexProgramParameter(context, vp_, param, reinterpret_cast<const f32 *>(&v));
}

void ShaderProgram::setVertexConstArray(gcmContextData *context, const rsxProgramConst *param,
									   const Vector4 *values, u32 count) const
{
	if (vp_ && param && values && count)
		rsxLoadVertexProgramParameterBlock(context, param->index, count, reinterpret_cast<const f32 *>(values));
}

void ShaderProgram::setFragmentConst(gcmContextData *context, const rsxProgramConst *param, const f32 *value) const
{
	if (fp_ && param)
		rsxSetFragmentProgramParameter(context, fp_, param, value, fpOffset_[fpCopy_], GCM_LOCATION_RSX);
}

} // namespace nucleus
