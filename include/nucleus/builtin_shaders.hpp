/*! \file nucleus/builtin_shaders.hpp
\brief Shaders shipped with the engine.
*/

#ifndef NUCLEUS_BUILTIN_SHADERS_HPP
#define NUCLEUS_BUILTIN_SHADERS_HPP

#include <nucleus/result.hpp>

namespace nucleus {

class ShaderProgram;

/*! \brief Shaders shipped with the engine.

Their sources are in <tt>shaders/</tt> (nucleus_\<name\>.vcg / .fcg); the build compiles them
offline with rsx-cgc and links them into libnucleus.a, so loading one costs no compile at run time.
They use the standard constant names (ShaderProgram::StandardParams), so the scene renderer feeds
them without extra code.
*/
namespace BuiltinShaders {

/*! \brief The built-in shaders.

"Uses" lists the constants and samplers each one declares (ShaderProgram::StandardParams).
*/
enum class Id {
	/*! \brief Vertex colour times materialDiffuse times the diffuse map.

	Uses modelViewProj, materialDiffuse, uvTransform, diffuseMap.
	*/
	Unlit,

	/*! \brief Debug: the view-space normal as colour (rgb = n * 0.5 + 0.5) times materialDiffuse.

	Shows the shape of unlit geometry and verifies normals before lighting. Uses modelViewProj,
	normalMatrix, materialDiffuse.
	*/
	Normals,

	/*! \brief Lit base pass: per-pixel Blinn-Phong in view space, with ambient and directional
	light.

	Colour = vertex colour * materialDiffuse * diffuse map * light + materialSpecular.rgb * specular
	light (shininess in w). In deferred lighting it also adds the point lights from the light
	buffer. Uses modelViewProj, modelView, normalMatrix, materialDiffuse, materialSpecular,
	uvTransform, diffuseMap, ambientColor, dirLightDirection, dirLightColor, deferredParams,
	lightBuffer.
	*/
	Lit,

	/*! \brief Point light pass for Lit (Material::lightShader): one point light's diffuse and
	specular, drawn additively over the base pass.

	The same vertex program as Lit. Uses modelViewProj, modelView, normalMatrix, materialDiffuse,
	materialSpecular, uvTransform, diffuseMap, lightPosition, lightColor.
	*/
	LitPoint,

	/*! \brief Lit for meshes whose vertices follow joints (Mesh::skinned).

	Each vertex first blends up to four joint matrices (the joints constant, filled by the scene
	renderer; up to ShaderProgram::kMaxJoints per mesh).
	*/
	LitSkinned,
	LitPointSkinned,	/*!< \brief The point light pass for LitSkinned. */
	UnlitSkinned,		/*!< \brief Unlit for skinned meshes. */

	/*! \brief Lit with the normal from Material::normalMap, for meshes with tangents
	(Mesh::hasTangents).

	The map is in tangent space, as glTF stores it; a flat one without a map. About 10 more fragment
	instructions. Uses what Lit does, and normalMap.
	*/
	LitNormalMap,
	LitPointNormalMap,			/*!< \brief The point light pass for LitNormalMap. */
	LitNormalMapSkinned,		/*!< \brief LitNormalMap for skinned meshes. */
	LitPointNormalMapSkinned,	/*!< \brief The point light pass for LitNormalMapSkinned. */

	/*! \brief Spot light pass (Material::spotShader) for Lit: the point light pass times the cone
	and the spot's shadow.

	The cone is PointLight::spotAngle, the shadow PointLight::castShadows (Scene::initSpotShadows).
	These four have vertex programs of their own, with the same depth as the base pass. Uses what
	LitPoint does, and lightSpot, spotShadowX to spotShadowW, spotShadowParams, spotShadowMap.
	*/
	LitSpot,
	LitSpotSkinned,				/*!< \brief The spot light pass for LitSkinned. */
	LitSpotNormalMap,			/*!< \brief The spot light pass for LitNormalMap. */
	LitSpotNormalMapSkinned,	/*!< \brief The spot light pass for LitNormalMapSkinned. */

	/*! \brief Lit with an environment (Material::envShader), drawn instead of it while the scene
	has one (Scene::setEnvironment).

	Ambient light from above and from below (Lighting::ambientGround) and the environment's
	reflection. 4 more fragment cycles (5 with a normal map). Uses what Lit does, and envLod,
	ambientUp, envX to envZ, envMap.
	*/
	LitEnv,
	LitEnvSkinned,			/*!< \brief LitEnv for skinned meshes. */
	LitEnvNormalMap,		/*!< \brief LitEnv with a normal map. */
	LitEnvNormalMapSkinned,	/*!< \brief LitEnv with a normal map, for skinned meshes. */

	/*! \brief Lit with its colour from four repeating textures (Material::diffuseMap and layerMaps),
	mixed by Material::weightMap: the ground of a Terrain.

	5 more fragment cycles than Lit. A decal's relief shows on it only in the light of point and
	spot lights, in the deferred modes. Uses what Lit does, and layerMap1 to layerMap3, weightMap.
	*/
	LitGround,
	LitEnvGround,	/*!< \brief LitEnv with LitGround's colour (Material::envShader). */
	LitPointGround,	/*!< \brief The point light pass for LitGround. */
	LitSpotGround,	/*!< \brief The spot light pass for LitGround. */

	/*! \brief Deferred lighting's G-buffer pass; used by the scene renderer itself
	(Scene::initDeferred loads it).

	The Lit vertex programs with a fragment program writing normal and shininess (depth goes to the
	depth buffer). Uses modelViewProj, modelView, normalMatrix, materialSpecular.
	*/
	GBuffer,

	/*! \brief GBuffer that also writes the surface alpha for the alpha test.

	Uses also materialDiffuse, uvTransform, diffuseMap.
	*/
	GBufferAlpha,
	GBufferSkinned,			/*!< \brief GBuffer for skinned meshes; uses also joints. */
	GBufferAlphaSkinned,	/*!< \brief GBufferAlpha for skinned meshes. */

	/*! \brief The G-buffer pass of LightingMode::DeferredSpu, into one Half4 target: view depth,
	normal and shininess (nucleus_gbuffer_packed.cgh).

	Uses what GBuffer does, and deferredParams.
	*/
	GBufferPacked,

	/*! \brief GBufferPacked for alpha-tested surfaces: discards pixels, since the target's alpha
	holds shininess.
	*/
	GBufferPackedAlpha,
	GBufferPackedSkinned,		/*!< \brief GBufferPacked for skinned meshes. */
	GBufferPackedAlphaSkinned,	/*!< \brief GBufferPackedAlpha for skinned meshes. */

	/*! \brief Clears the packed target to "no surface" on a full-screen quad (vertex positions in
	clip space).

	A float target cannot be cleared with a clear command.
	*/
	GBufferPackedClear,

	/*! \brief GBuffer for normal-mapped materials (whose shader has a normalMap sampler).

	This one and the seven below use what their plain twins do, and normalMap.
	*/
	GBufferNormalMap,
	GBufferAlphaNormalMap,				/*!< \brief GBufferAlpha for normal-mapped materials. */
	GBufferSkinnedNormalMap,			/*!< \brief GBufferSkinned for normal-mapped materials. */
	GBufferAlphaSkinnedNormalMap,		/*!< \brief GBufferAlphaSkinned for normal-mapped materials. */
	GBufferPackedNormalMap,				/*!< \brief GBufferPacked for normal-mapped materials. */
	GBufferPackedAlphaNormalMap,		/*!< \brief GBufferPackedAlpha for normal-mapped materials. */
	GBufferPackedSkinnedNormalMap,		/*!< \brief GBufferPackedSkinned for normal-mapped materials. */
	GBufferPackedAlphaSkinnedNormalMap,	/*!< \brief GBufferPackedAlphaSkinned for normal-mapped materials. */

	/*! \brief Deferred light pass: one point light from the G-buffer and the depth buffer into the
	light buffer, on a full-screen quad (vertex positions in clip space).

	Uses lightPosition, lightColor, deferredParams, normalBuffer, depthBuffer.
	*/
	DeferredLight,

	/*! \brief DeferredLight from the packed G-buffer (DeferredSpu lit by the GPU,
	Scene::setSpuLightsOnGpu).

	NUCLEUS_PROFILE builds only: otherwise load() returns ErrNotInBuild. Uses lightPosition,
	lightColor, deferredParams, packedBuffer.
	*/
	DeferredLightPacked,
	DeferredSpot,		/*!< \brief DeferredLight for spot lights: times the cone. Uses also lightSpot. */
	DeferredSpotPacked,	/*!< \brief DeferredLightPacked for spot lights, in NUCLEUS_PROFILE builds only. */

	/*! \brief DeferredSpot with the spot light's shadow (Scene::initSpotShadows).

	Uses what DeferredSpot does, and spotShadowX to spotShadowW, spotShadowParams, spotShadowMap.
	*/
	DeferredSpotShadow,

	/*! \brief Post-processing (PostProcess): sceneBuffer times the exposure through the tone curve,
	luma in alpha.

	These six are full-screen quads (vertex positions in clip space) with nucleus_post.vcg, which
	passes texelSize and postParams on as interpolants. They use texelSize, postParams, postParams2,
	and sceneBuffer, ldrBuffer or bloomBuffer.
	*/
	PostToneMap,
	PostFxaa,			/*!< \brief Post-processing: FXAA on ldrBuffer (luma in alpha). */
	PostFill,			/*!< \brief Post-processing: postParams as the colour. */
	PostToneMapBloom,	/*!< \brief Post-processing: PostToneMap with bloomBuffer added. */

	/*! \brief Post-processing: sceneBuffer's light above a threshold, at half the width and a
	quarter of the height.
	*/
	PostBloomDown,
	PostBloomBlur,	/*!< \brief Post-processing: one direction of a Gaussian on bloomBuffer. */

	/*! \brief PostToneMap with distance fog (nucleus_post_fog.vcg).

	The view distance comes from depthBuffer (Renderer::bindDepthTexture), the fog's colour is times
	envMap along each pixel's view ray. Uses what PostToneMap does, and fogRay, fogParams, fogColor,
	depthBuffer, envMap.
	*/
	PostToneMapFog,
	PostToneMapBloomFog,	/*!< \brief PostToneMapBloom with distance fog. */

	/*! \brief The sky, used by Scene::setSky: a full-screen quad at the far plane.

	skyMap (a cube map) along each pixel's direction times skyParams.x. Uses skyMatrix (inverse
	projection x view without the camera's position), skyParams, skyMap.
	*/
	Sky,

	/*! \brief Unlit for soft particles (ParticleSystem::setSoftness).

	Alpha fades out where the scene behind comes closer than the fade distance. Scene binds
	depthBuffer (Renderer::bindDepthTexture) and softParams for a particle system's material. Uses
	what Unlit does, and softParams, depthBuffer.
	*/
	UnlitSoft,

	/*! \brief Decals, used by Scene::addDecal.

	Drawn on the back faces of the decal's box (a unit cube): the surface behind them from
	depthBuffer (Renderer::bindDepthTexture), multiplied by diffuseMap. Uses modelViewProj,
	materialDiffuse, uvTransform, decalSize, decalCamera, decalScale, decalFade, diffuseMap,
	depthBuffer.
	*/
	Decal,

	/*! \brief A decal's normal map (Decal::normalMap), drawn into the G-buffer it reads
	(normalBuffer): tilts the normals stored there.

	Uses what Decal does, but normalMap for diffuseMap, and decalAxisX, decalAxisZ, normalBuffer.
	*/
	DecalRelief,
	DecalReliefPacked,	/*!< \brief DecalRelief for DeferredSpu's packed G-buffer. */

	/*! \brief Decal for Decal::cleanEdges, in the deferred lighting modes: the surface's normal from
	the G-buffer (normalBuffer) too, so that the pixels along its edges get the decal.

	Uses what Decal does, and decalAxisX, decalAxisY, decalAxisZ, normalBuffer.
	*/
	DecalNormals,
	DecalNormalsPacked,	/*!< \brief DecalNormals for DeferredSpu's packed G-buffer. */

	/*! \brief Lit with the normal from the G-buffer (normalBuffer), for the deferred objects under
	a decal with relief.

	For normal-mapped materials too: their normals are in the stored ones. This one and those below
	use what their plain twins do, and normalBuffer.
	*/
	LitRelief,
	LitReliefSkinned,			/*!< \brief LitRelief for skinned meshes. */
	LitEnvRelief,				/*!< \brief LitEnv with the normal from the G-buffer. */
	LitEnvReliefSkinned,		/*!< \brief LitEnvRelief for skinned meshes. */
	LitReliefPacked,			/*!< \brief LitRelief from DeferredSpu's packed G-buffer. */
	LitReliefPackedSkinned,		/*!< \brief LitReliefPacked for skinned meshes. */
	LitEnvReliefPacked,			/*!< \brief LitEnvRelief from DeferredSpu's packed G-buffer. */
	LitEnvReliefPackedSkinned,	/*!< \brief LitEnvReliefPacked for skinned meshes. */
	LitSpotRelief,				/*!< \brief LitSpot with the normal from DeferredSpu's packed G-buffer. */
	LitSpotReliefSkinned,		/*!< \brief LitSpotRelief for skinned meshes. */
};

/*! \brief Which relief shader stands in for a program under a decal with relief. */
enum class ReliefTwin {
	None,		/*!< \brief No relief shader: the program draws as it is. */
	Lit,		/*!< \brief BuiltinShaders::Id::LitRelief and its variants. */
	LitEnv,		/*!< \brief BuiltinShaders::Id::LitEnvRelief and its variants. */
	LitSpot		/*!< \brief BuiltinShaders::Id::LitSpotRelief and its skinned variant. */
};

/*! \brief Finds the relief shader that stands in for a program.

It goes by the fragment program, so it covers Lit, LitEnv and LitSpot with their normal-mapped and
skinned twins.

\param program A program.
\return The relief shader's family; ReliefTwin::None for every other program.
*/
ReliefTwin reliefTwin(const ShaderProgram &program);

/*! \brief Finds the fragment program that lights as a program does, but reads one shadow cascade a
pixel (DirectionalLight::mixCascades off).

\param program A program.
\return The fragment program, for ShaderProgram::load() with program's own vertex program; nullptr
for every program but Lit, LitEnv, LitGround and their variants.
*/
const void *oneCascadeTwin(const ShaderProgram &program);

/*! \brief Sets a program up with a built-in shader (ShaderProgram::load on the linked-in binaries).

\param program Receives the shader.
\param id Which one.
\return Result::Ok, ErrInvalidArgument, ErrNotInBuild for a shader only NUCLEUS_PROFILE builds have,
or ErrRsxAlloc.
*/
Result load(ShaderProgram &program, Id id);

} // namespace BuiltinShaders
} // namespace nucleus

#endif
