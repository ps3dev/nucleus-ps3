#ifndef NUCLEUS_SHADER_HPP
#define NUCLEUS_SHADER_HPP

#include <ppu-types.h>
#include <rsx/rsx.h>
#include <rsx/rsxcgc.h>

#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

// A vertex + fragment program pair: compiled from Cg source at run time (librsxcgc), or loaded
// from programs compiled offline (rsx-cgc -bin: .vpo / .fpo, e.g. linked in with bin2o).
// The vertex ucode stays in main memory (it is sent inline through the command buffer).
//
// Fragment constants live inside the fragment ucode, so setting one patches the ucode in RSX
// memory. To never patch a copy the GPU may still be drawing the previous frame with, the
// fragment ucode has one copy per frame in flight: setFrame() picks the copy that
// setFragmentConst() patches and bind() loads. Patch per-frame data (lights) once per frame
// before bind(); per-object data goes through vertex constants.
class ShaderProgram {
public:
	static constexpr u32 kFragmentCopies = 3;	// frames in flight (Renderer::kFramesInFlight)
	// Joints a skinned shader takes per draw (its joints array: 3 rows per joint).
	static constexpr u32 kMaxJoints = 128;

	// Constants the scene renderer fills when a program declares them (matched by name;
	// nullptr when absent). Write shaders against these names.
	struct StandardParams {
		// Vertex program, per object.
		rsxProgramConst *modelViewProj = nullptr;	// float4x4: projection * view * model
		rsxProgramConst *modelView = nullptr;		// float4x4: view * model
		rsxProgramConst *model = nullptr;			// float4x4: model (world)
		rsxProgramConst *normalMatrix = nullptr;	// float4x4: inverse transpose of modelView, upper 3x3
		rsxProgramConst *materialDiffuse = nullptr;	// float4
		rsxProgramConst *materialSpecular = nullptr;	// float4: rgb, shininess in w
		rsxProgramConst *uvTransform = nullptr;		// float4: uv * xy + zw (Material::uvTransform)
		// float4 joints[kMaxJoints * 3]: per joint of a skinned mesh, the 3 rows of its 3x4
		// matrix (joint pose relative to the mesh's node). The first element; nullptr: the
		// program doesn't skin.
		rsxProgramConst *joints = nullptr;
		// Fragment texture unit of sampler2D diffuseMap (Material::diffuseMap); -1 when absent.
		s32 diffuseMap = -1;
		// Fragment texture unit of sampler2D normalMap (Material::normalMap, a flat normal
		// without one), bound biased (Texture::bind: it reads -1..1): the program is
		// normal-mapped; -1 when absent.
		s32 normalMap = -1;
		// Vertex program, per point light pass (see Material::lightShader), view space.
		rsxProgramConst *lightPosition = nullptr;		// float4: xyz, w = 1 / range^2
		rsxProgramConst *lightColor = nullptr;			// float4: rgb
		// float4: a spot light's cone, xyz = direction * a, w = b: the factor
		// saturate(w - dot(l, xyz))^2 with l the unit vector to the light; (0, 0, 0, 1) for a
		// point light. Optional: a program without it lights spot lights as point lights.
		rsxProgramConst *lightSpot = nullptr;
		// Vertex program of the deferred light passes: float4 (1 / P00, 1 / P11, 0, 0), the view
		// ray's slope (shaders/nucleus_deferred_light.vcg).
		rsxProgramConst *viewScale = nullptr;

		// Fragment program, per frame, view space (see Lighting). Colours are premultiplied
		// by intensity; a disabled light has colour 0.
		// float4: rgb, the mean of the ambient light from above and from below; ambientUp: half
		// the difference (above minus below), by the normal's world up (envY, below).
		rsxProgramConst *ambientColor = nullptr;
		rsxProgramConst *ambientUp = nullptr;
		rsxProgramConst *dirLightDirection = nullptr;	// float4: xyz unit vector towards the light
		rsxProgramConst *dirLightColor = nullptr;		// float4: rgb
		// Fragment program, per frame: P00, P11 (the projection's x and y scale), (P22 - 1) / 2,
		// P23 / 2. For screen positions and, from the depth buffer, view distances (deferred
		// lighting: distance = w / (depth + z)).
		rsxProgramConst *deferredParams = nullptr;
		// Fragment texture unit of sampler2D lightBuffer: the point light sum of deferred
		// lighting (see Scene::setLightingMode), black in forward lighting; -1 when absent.
		s32 lightBuffer = -1;
		// ... of sampler2D aoBuffer: ambient occlusion (Scene::setAmbientOcclusion), white
		// without it.
		s32 aoBuffer = -1;
		// ... of sampler2D normalBuffer: the G-buffer's normals (the *Relief built-ins); -1 when
		// absent.
		s32 normalBuffer = -1;
		// Shadows of the directional light (Scene::initShadows). Fragment program, per frame,
		// zero without shadows (shaders/nucleus_lit.fcg): the rows from view space into light
		// space, the cascades, their splits and the distance fade. Fragment texture unit of
		// sampler2D shadowMap: the shadow map's depth texture, a white texture without
		// shadows; -1 when absent.
		rsxProgramConst *shadowX = nullptr;
		rsxProgramConst *shadowY = nullptr;
		rsxProgramConst *shadowZ = nullptr;
		rsxProgramConst *shadowCascade[4] = {};
		rsxProgramConst *shadowSplits = nullptr;
		rsxProgramConst *shadowFade = nullptr;
		s32 shadowMap = -1;
		// Spot light shadows (Scene::initSpotShadows), per spot light pass. Vertex program: the
		// rows from view space into the spot shadow map (projective), (0, 0, 0, 1) without a
		// shadow; spotShadowParams.x the normal offset per unit of distance from the light.
		// Fragment texture unit of sampler2D spotShadowMap: the maps' depth texture, a white
		// texture without a shadow; -1 when absent.
		rsxProgramConst *spotShadow[4] = {};
		rsxProgramConst *spotShadowParams = nullptr;
		s32 spotShadowMap = -1;
		// The environment's reflection (Scene::setEnvironment). Fragment program, per frame: the
		// rows from view space into world space (envY.xyz: world up in view space, also for the
		// ambient light), envX.w the strength (0 without an environment). Fragment texture
		// unit of samplerCUBE envMap: the environment, a black cube without one; -1 when absent.
		// Vertex program, per material: envLod.x, the mip level for the material's shininess.
		rsxProgramConst *env[3] = {};
		s32 envMap = -1;
		rsxProgramConst *envLod = nullptr;

		// Takes the ambient and directional light (fragment constants, patched once per frame).
		bool usesLighting() const
		{
			return ambientColor || ambientUp || dirLightDirection || dirLightColor || deferredParams || env[0];
		}
		// Takes deferred point lighting from the light buffer: such a material's opaque and
		// alpha-tested draws go through the G-buffer in deferred lighting.
		bool readsLightBuffer() const { return lightBuffer >= 0; }
		// Can draw a point light pass: takes lightPosition and lightColor.
		bool usesPointLight() const { return lightPosition && lightColor; }
		// Skins: takes joints (and reads BLENDWEIGHT / BLENDINDICES).
		bool skins() const { return joints != nullptr; }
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
	// Uses programs compiled offline (rsxShaderProgram containers, as rsx-cgc -bin writes them).
	// The data is not copied: it must stay valid while the program is in use (linked-in data
	// does). ErrInvalidArgument when the data is not a vertex / fragment program respectively.
	Result load(const char *name, const void *vertexProgram, const void *fragmentProgram);
	void release();

	bool valid() const { return vp_ != nullptr && fp_ != nullptr; }

	// Selects the fragment ucode copy for the frame being built (Renderer::frameIndex()).
	// The scene renderer calls it; call it yourself when drawing outside a Scene.
	void setFrame(u64 frameIndex) { fpCopy_ = static_cast<u32>(frameIndex % kFragmentCopies); }

	// Loads both programs into RSX state (the current frame's fragment ucode copy).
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
	// Sets count elements of a float4 array, in one block from its first element (param, e.g.
	// vertexConst("joints[0]")): the compiler keeps an indexed array in consecutive registers.
	void setVertexConstArray(gcmContextData *context, const rsxProgramConst *param, const Vector4 *values,
							 u32 count) const;
	// Patches a fragment program constant into the current frame's ucode copy, in command order.
	// Only that copy changes: set the value every frame, before bind(). Ignored when param is nullptr.
	void setFragmentConst(gcmContextData *context, const rsxProgramConst *param, const f32 *value) const;

	const StandardParams &standardParams() const { return standard_; }
	// Unique per successful compile, non-zero; used to sort draws by program.
	u16 id() const { return id_; }

	rsxVertexProgram *vertexProgram() const { return vp_; }
	rsxFragmentProgram *fragmentProgram() const { return fp_; }

private:
	// Where a float4x4's rows are: librsx looks each one up by its name at every upload, which was
	// half of what a draw cost the PPU.
	struct MatrixRows {
		const rsxProgramConst *param = nullptr;
		u16 index = 0;	// constant register of the first row the program reads
		u8 first = 0;	// that row
		u8 count = 0;	// rows from there, in consecutive registers (0: the program reads none)
	};
	static constexpr u32 kMaxMatrices = 8;	// further ones are looked up at each upload

	Result finishSetup();
	void findMatrices();

	rsxCgcResult vpResult_ = {};
	rsxCgcResult fpResult_ = {};
	rsxVertexProgram *vp_ = nullptr;
	rsxFragmentProgram *fp_ = nullptr;
	void *vpUcode_ = nullptr;
	void *fpUcode_[kFragmentCopies] = {};	// RSX local copies
	u32 fpOffset_[kFragmentCopies] = {};
	u32 fpCopy_ = 0;
	StandardParams standard_;
	MatrixRows matrices_[kMaxMatrices];
	u32 matrixCount_ = 0;
	u16 id_ = 0;
};

} // namespace nucleus

#endif
