/*! \file nucleus/shader.hpp
\brief Vertex and fragment programs.
*/

#ifndef NUCLEUS_SHADER_HPP
#define NUCLEUS_SHADER_HPP

#include <ppu-types.h>
#include <rsx/rsx.h>
#include <rsx/rsxcgc.h>

#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

/*! \brief A vertex and fragment program pair.

It is compiled from Cg source at run time (librsxcgc, compile()), or loaded from programs compiled
offline (rsx-cgc -bin: .vpo / .fpo, e.g. linked in with bin2o, load()). The vertex ucode stays in
main memory (it is sent inline through the command buffer).

Fragment constants live inside the fragment ucode, so setting one patches the ucode in RSX memory.
To never patch a copy the GPU may still be drawing the previous frame with, the fragment ucode has
one copy per frame in flight: setFrame() picks the copy that setFragmentConst() patches and bind()
loads. Patch per-frame data (lights) once per frame before bind(); per-object data goes through
vertex constants.
*/
class ShaderProgram {
public:
	/*! \brief Copies of the fragment ucode: the frames in flight (Renderer::kFramesInFlight). */
	static constexpr u32 kFragmentCopies = 3;
	/*! \brief Joints a skinned shader takes per draw (its joints array: 3 rows per joint). */
	static constexpr u32 kMaxJoints = 128;

	/*! \brief Constants the scene renderer fills when a program declares them.

	They are matched by name; nullptr (a texture unit: -1) when the program has none. Write shaders
	against these names. The ones of the light passes, shadows and reflections are in view space,
	colours are multiplied by the light's intensity, and a disabled light has colour 0.
	*/
	struct StandardParams {
		/*! \brief Vertex program, per object. float4x4: projection * view * model. */
		rsxProgramConst *modelViewProj = nullptr;
		/*! \brief Vertex program, per object. float4x4: view * model. */
		rsxProgramConst *modelView = nullptr;
		/*! \brief Vertex program, per object. float4x4: model (to world space). */
		rsxProgramConst *model = nullptr;
		/*! \brief Vertex program, per object. float4x4: inverse transpose of modelView, upper 3x3. */
		rsxProgramConst *normalMatrix = nullptr;
		/*! \brief Vertex program, per object. float4: Material::diffuse. */
		rsxProgramConst *materialDiffuse = nullptr;
		/*! \brief Vertex program, per object. float4: Material::specular in rgb, the shininess in w. */
		rsxProgramConst *materialSpecular = nullptr;
		/*! \brief Vertex program, per object. float4: uv * xy + zw (Material::uvTransform). */
		rsxProgramConst *uvTransform = nullptr;

		/*! \brief Vertex program, per object. float4 joints[kMaxJoints * 3]: a skinned mesh's joint
		matrices.

		Per joint the 3 rows of its 3x4 matrix (joint pose relative to the mesh's node). This is the
		first element; nullptr: the program does not skin.
		*/
		rsxProgramConst *joints = nullptr;
		s32 diffuseMap = -1;	/*!< \brief Texture unit of sampler2D diffuseMap (Material::diffuseMap). */

		/*! \brief Texture unit of sampler2D normalMap (Material::normalMap, a flat normal without
		one).

		Bound biased (Texture::bind: it reads -1..1). A program that has it is normal-mapped.
		*/
		s32 normalMap = -1;

		/*! \brief Texture units of sampler2D layerMap1, layerMap2 and layerMap3
		(Material::layerMaps, white without them).
		*/
		s32 layerMap[3] = { -1, -1, -1 };

		/*! \brief Texture unit of sampler2D weightMap (Material::weightMap; (1, 0, 0, 0) without
		one).
		*/
		s32 weightMap = -1;

		/*! \brief Vertex program, per point light pass (Material::lightShader). float4: xyz, w = 1
		/ range^2.
		*/
		rsxProgramConst *lightPosition = nullptr;

		/*! \brief Vertex program, per point light pass. float4: rgb. */
		rsxProgramConst *lightColor = nullptr;

		/*! \brief Vertex program, per light pass. float4: a spot light's cone.

		xyz = direction * a, w = b: the factor is saturate(w - dot(l, xyz))^2 with l the unit vector
		to the light; (0, 0, 0, 1) for a point light. Optional: a program without it lights spot
		lights as point lights.
		*/
		rsxProgramConst *lightSpot = nullptr;

		/*! \brief Vertex program of the deferred light passes. float4 (1 / P00, 1 / P11, 0, 0): the
		view ray's slope (<tt>shaders/nucleus_deferred_light.vcg</tt>).
		*/
		rsxProgramConst *viewScale = nullptr;

		/*! \brief Fragment program, per frame. float4: rgb, the mean of the ambient light from
		above and from below; without ambientUp Lighting::ambient alone.
		*/
		rsxProgramConst *ambientColor = nullptr;

		/*! \brief Fragment program, per frame. float4: half the difference of the ambient light
		from above and from below, applied by the normal's world up (env[1]).
		*/
		rsxProgramConst *ambientUp = nullptr;

		/*! \brief Fragment program, per frame. float4: xyz, the unit vector towards the directional
		light.
		*/
		rsxProgramConst *dirLightDirection = nullptr;

		/*! \brief Fragment program, per frame. float4: rgb, the directional light's colour. */
		rsxProgramConst *dirLightColor = nullptr;

		/*! \brief Fragment program, per frame. float4: P00, P11 (the projection's x and y scale),
		(P22 - 1) / 2, P23 / 2.

		For screen positions and, from the depth buffer, view distances (deferred lighting: distance
		= w / (depth + z)).
		*/
		rsxProgramConst *deferredParams = nullptr;

		/*! \brief Texture unit of sampler2D lightBuffer: the point light sum of deferred lighting
		(Scene::setLightingMode), black in forward lighting.
		*/
		s32 lightBuffer = -1;

		/*! \brief Texture unit of sampler2D aoBuffer: ambient occlusion
		(Scene::setAmbientOcclusion), white without it.
		*/
		s32 aoBuffer = -1;

		/*! \brief Texture unit of sampler2D normalBuffer: the G-buffer's normals (the *Relief
		built-ins).
		*/
		s32 normalBuffer = -1;

		/*! \brief Fragment program, per frame: the row from view space to light space x
		(Scene::initShadows).

		This and the shadow constants below are zero without shadows
		(<tt>shaders/nucleus_lit.fcg</tt>).
		*/
		rsxProgramConst *shadowX = nullptr;
		rsxProgramConst *shadowY = nullptr;	/*!< \brief As shadowX: the row for light space y. */
		rsxProgramConst *shadowZ = nullptr;	/*!< \brief As shadowX: the row for the light's depth. */
		/*! \brief Fragment program, per frame: the shadow cascades' scales and places in the map. */
		rsxProgramConst *shadowCascade[4] = {};
		/*! \brief Fragment program, per frame: from the view distance to how far into cascades 1-3 it is. */
		rsxProgramConst *shadowSplits = nullptr;
		/*! \brief Fragment program, per frame: for shaders that read one cascade a pixel, each cascade's
		change from the one before (shadowStep1 to shadowStep3).
		*/
		rsxProgramConst *shadowStep[3] = {};
		/*! \brief Fragment program, per frame: likewise, the view distances where cascades 1-3 begin. */
		rsxProgramConst *shadowDistances = nullptr;
		/*! \brief Fragment program, per frame: how the shadows fade out with the distance. */
		rsxProgramConst *shadowFade = nullptr;

		/*! \brief Texture unit of sampler2D shadowMap: the shadow map's depth texture, a white
		texture without shadows.
		*/
		s32 shadowMap = -1;

		/*! \brief Vertex program, per spot light pass: the rows from view space into the spot
		shadow map (Scene::initSpotShadows).

		Projective; (0, 0, 0, 1) without a shadow. In the shader spotShadowX, spotShadowY,
		spotShadowZ and spotShadowW.
		*/
		rsxProgramConst *spotShadow[4] = {};

		/*! \brief Vertex program, per spot light pass. x: the normal offset per unit of distance
		from the light.
		*/
		rsxProgramConst *spotShadowParams = nullptr;

		/*! \brief Texture unit of sampler2D spotShadowMap: the spot shadow maps' depth texture, a
		white texture without a shadow.
		*/
		s32 spotShadowMap = -1;

		/*! \brief Fragment program, per frame: the rows from view space into world space
		(Scene::setEnvironment).

		In the shader envX, envY and envZ. envY.xyz is the world's up in view space, also for the
		ambient light; envX.w the reflection's strength (0 without an environment).
		*/
		rsxProgramConst *env[3] = {};

		/*! \brief Texture unit of samplerCUBE envMap: the environment, a black cube without one. */
		s32 envMap = -1;

		/*! \brief Vertex program, per material. x: the environment's mip level for the material's
		shininess.
		*/
		rsxProgramConst *envLod = nullptr;

		/*! \brief Returns whether the program takes the ambient or directional light (fragment
		constants, patched once per frame).
		*/
		bool usesLighting() const
		{
			return ambientColor || ambientUp || dirLightDirection || dirLightColor || deferredParams || env[0];
		}

		/*! \brief Returns whether the program takes deferred point lighting from the light buffer.

		Such a material's opaque and alpha-tested draws go through the G-buffer in deferred
		lighting.
		*/
		bool readsLightBuffer() const { return lightBuffer >= 0; }

		/*! \brief Returns whether the program can draw a point light pass: it takes lightPosition
		and lightColor.
		*/
		bool usesPointLight() const { return lightPosition && lightColor; }

		/*! \brief Returns whether the program skins: it takes joints (and reads BLENDWEIGHT and
		BLENDINDICES).
		*/
		bool skins() const { return joints != nullptr; }
	};

	/*! \brief Creates an empty object. */
	ShaderProgram() = default;
	/*! \brief Frees the programs, as release(). */
	~ShaderProgram();

	ShaderProgram(const ShaderProgram &) = delete;				/*!< \brief Not copyable. */
	ShaderProgram &operator=(const ShaderProgram &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Compiles both programs from Cg source (entry point "main").

	The compiler log is printed to TTY on errors or warnings.

	\param name Labels the compiler messages.
	\param vertexSource The vertex program's source.
	\param fragmentSource The fragment program's source.
	\param defines Passed to both as -D options, e.g. { "MAX_POINT_LIGHTS=4", "USE_SPECULAR" }.
	\param defineCount Their number.
	\return Result::Ok, ErrInvalidArgument, ErrShaderCompile or ErrRsxAlloc.
	*/
	Result compile(const char *name, const char *vertexSource, const char *fragmentSource,
				   const char *const *defines = nullptr, u32 defineCount = 0);

	/*! \brief Compiles both programs from files.

	\param vertexPath The vertex program's source, e.g. "/dev_hdd0/game/\<ID\>/USRDIR/lit.vcg".
	\param fragmentPath The fragment program's source.
	\param defines As for compile().
	\param defineCount Their number.
	\return As compile(), or ErrFileRead.
	*/
	Result compileFiles(const char *vertexPath, const char *fragmentPath,
						const char *const *defines = nullptr, u32 defineCount = 0);

	/*! \brief Uses programs compiled offline (rsxShaderProgram containers, as rsx-cgc -bin writes
	them).

	The data is not copied: it must stay valid while the program is in use (linked-in data does).

	\param name Labels messages.
	\param vertexProgram The vertex program's container.
	\param fragmentProgram The fragment program's container.
	\return Result::Ok; ErrInvalidArgument when the data is not a vertex and a fragment program
	respectively; ErrRsxAlloc.
	*/
	Result load(const char *name, const void *vertexProgram, const void *fragmentProgram);

	/*! \brief Frees the programs. The GPU must no longer use them. */
	void release();

	/*! \brief Returns whether programs are loaded. */
	bool valid() const { return vp_ != nullptr && fp_ != nullptr; }

	/*! \brief Selects the fragment ucode copy for the frame being built.

	The scene renderer calls it; call it yourself when drawing outside a Scene.

	\param frameIndex Renderer::frameIndex().
	*/
	void setFrame(u64 frameIndex) { fpCopy_ = static_cast<u32>(frameIndex % kFragmentCopies); }

	/*! \brief Loads both programs into RSX state (the current frame's fragment ucode copy).

	\param context The command buffer (Renderer::context()).
	*/
	void bind(gcmContextData *context) const;

	/*! \brief Finds a vertex attribute.

	\param name Its name in the program.
	\return Its slot; -1 when the program has no such input (the compiler drops unused ones).
	*/
	s32 vertexAttrib(const char *name) const;

	/*! \brief Finds a sampler.

	\param name Its name in the fragment program.
	\return Its texture unit; -1 when the program has no such sampler (the compiler drops unused
	ones).
	*/
	s32 textureUnit(const char *name) const;

	/*! \brief Finds a constant of the vertex program.

	\param name Its name.
	\return The constant; nullptr when the program has none of that name (the compiler drops unused
	ones).
	*/
	rsxProgramConst *vertexConst(const char *name) const;

	/*! \brief Finds a constant of the fragment program.

	\param name Its name.
	\return The constant; nullptr when the program has none of that name (the compiler drops unused
	ones).
	*/
	rsxProgramConst *fragmentConst(const char *name) const;

	/*! \brief Sets a vertex program constant.

	\param context The command buffer.
	\param param The constant; ignored when nullptr.
	\param value Its values (float, float4 or matrix: the size comes from the program).
	*/
	void setVertexConst(gcmContextData *context, const rsxProgramConst *param, const f32 *value) const;

	/*! \brief Sets a Cg float4x4 used as mul(M, v) to a vectormath matrix.

	The engine's single place that converts vectormath (column-major) to the row-by-row constant
	layout.

	\param context The command buffer.
	\param param The constant; ignored when nullptr.
	\param m The matrix.
	*/
	void setVertexConst(gcmContextData *context, const rsxProgramConst *param, const Matrix4 &m) const;

	/*! \brief Sets a float4 constant of the vertex program.

	\param context The command buffer.
	\param param The constant; ignored when nullptr.
	\param v The vector.
	*/
	void setVertexConst(gcmContextData *context, const rsxProgramConst *param, const Vector4 &v) const;

	/*! \brief Sets elements of a float4 array, in one block from its first element.

	The compiler keeps an indexed array in consecutive registers.

	\param context The command buffer.
	\param param The array's first element, e.g. vertexConst("joints[0]"); ignored when nullptr.
	\param values The elements.
	\param count Their number.
	*/
	void setVertexConstArray(gcmContextData *context, const rsxProgramConst *param, const Vector4 *values,
							 u32 count) const;

	/*! \brief Patches a fragment program constant into the current frame's ucode copy, in command
	order.

	Only that copy changes: set the value every frame, before bind().

	\param context The command buffer.
	\param param The constant; ignored when nullptr.
	\param value Its values (the size comes from the program).
	*/
	void setFragmentConst(gcmContextData *context, const rsxProgramConst *param, const f32 *value) const;

	/*! \brief Returns the standard constants the program declares. */
	const StandardParams &standardParams() const { return standard_; }

	/*! \brief Returns a number unique per successful compile or load, non-zero; used to sort draws
	by program.
	*/
	u16 id() const { return id_; }

	/*! \brief Returns the vertex program, for librsx. */
	rsxVertexProgram *vertexProgram() const { return vp_; }
	/*! \brief Returns the fragment program, for librsx. */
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
