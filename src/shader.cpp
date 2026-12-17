#include <nucleus/shader.hpp>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace nucleus {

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

	rsxCgcCompile(name, source, args, static_cast<int>(n), res);
	if (res->log && res->log[0])
		printf("nucleus: %s (%s):\n%s", name, profile, res->log);
	if (res->errors != 0 || !res->program)
		return Result::ErrShaderCompile;
	return Result::Ok;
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

	u32 size = 0;
	rsxVertexProgramGetUCode(vp_, &vpUcode_, &size);

	void *ucode = nullptr;
	rsxFragmentProgramGetUCode(fp_, &ucode, &size);
	fpUcode_ = rsxMemalign(kUcodeAlignment, size);
	if (!fpUcode_) {
		release();
		return Result::ErrRsxAlloc;
	}
	memcpy(fpUcode_, ucode, size);
	rsxAddressToOffset(fpUcode_, &fpOffset_);

	standard_.modelViewProj = vertexConst("modelViewProj");
	standard_.modelView = vertexConst("modelView");
	standard_.model = vertexConst("model");
	standard_.normalMatrix = vertexConst("normalMatrix");
	standard_.materialDiffuse = vertexConst("materialDiffuse");
	standard_.materialSpecular = vertexConst("materialSpecular");

	static u16 nextId = 1;
	id_ = nextId++;
	if (nextId == 0)
		nextId = 1;
	return Result::Ok;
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
	if (fpUcode_) {
		rsxFree(fpUcode_);
		fpUcode_ = nullptr;
	}
	// rsxCgcFreeResult accepts a zeroed result.
	rsxCgcFreeResult(&vpResult_);
	rsxCgcFreeResult(&fpResult_);
	vpResult_ = rsxCgcResult();
	fpResult_ = rsxCgcResult();
	vp_ = nullptr;
	fp_ = nullptr;
	vpUcode_ = nullptr;
	fpOffset_ = 0;
	standard_ = StandardParams();
	id_ = 0;
}

void ShaderProgram::bind(gcmContextData *context) const
{
	if (!valid())
		return;
	rsxLoadVertexProgram(context, vp_, vpUcode_);
	rsxLoadFragmentProgramLocation(context, fp_, fpOffset_, GCM_LOCATION_RSX);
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
	rsxSetVertexProgramParameter(context, vp_, param, reinterpret_cast<const f32 *>(&rows));
}

void ShaderProgram::setVertexConst(gcmContextData *context, const rsxProgramConst *param, const Vector4 &v) const
{
	if (vp_ && param)
		rsxSetVertexProgramParameter(context, vp_, param, reinterpret_cast<const f32 *>(&v));
}

void ShaderProgram::setFragmentConst(gcmContextData *context, const rsxProgramConst *param, const f32 *value) const
{
	if (fp_ && param)
		rsxSetFragmentProgramParameter(context, fp_, param, value, fpOffset_, GCM_LOCATION_RSX);
}

} // namespace nucleus
