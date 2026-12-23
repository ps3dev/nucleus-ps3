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
	// Vertex colour times materialDiffuse times the diffuse map.
	//   uses modelViewProj, materialDiffuse, uvTransform, diffuseMap
	Unlit,
	// Debug: view-space normal as colour (rgb = n * 0.5 + 0.5) times materialDiffuse.
	// Shows the shape of unlit geometry and verifies normals before lighting.
	//   uses modelViewProj, normalMatrix, materialDiffuse
	Normals,
	// Lit base pass: per-pixel Blinn-Phong in view space, ambient plus diffuse and specular
	// from the directional light. Colour = vertex colour * materialDiffuse * diffuse map *
	// light + materialSpecular.rgb * specular light (shininess in w). In deferred lighting it
	// also adds the point lights from the light buffer.
	//   uses modelViewProj, modelView, normalMatrix, materialDiffuse, materialSpecular,
	//   uvTransform, diffuseMap, ambientColor, dirLightDirection, dirLightColor,
	//   deferredParams, lightBuffer
	Lit,
	// Point light pass for Lit: one point light's diffuse and specular, drawn additively over
	// the base pass (set it as Material::lightShader). Same vertex program as Lit.
	//   uses modelViewProj, modelView, normalMatrix, materialDiffuse, materialSpecular,
	//   uvTransform, diffuseMap, lightPosition, lightColor
	LitPoint,
	// Skinned variants for meshes whose vertices follow joints (Mesh::skinned): the same
	// colour, but each vertex first blends up to four joint matrices (the joints constant,
	// filled by the scene renderer; up to ShaderProgram::kMaxJoints per mesh). LitPointSkinned
	// is the point light pass for LitSkinned.
	LitSkinned,
	LitPointSkinned,
	UnlitSkinned,
	// Normal-mapped variants of Lit, LitPoint, LitSkinned and LitPointSkinned: the normal comes
	// from Material::normalMap (tangent space, as glTF stores it; a flat one without a map),
	// for meshes with tangents (Mesh::hasTangents). About 10 more fragment instructions.
	//   uses as their plain twins, and normalMap
	LitNormalMap,
	LitPointNormalMap,
	LitNormalMapSkinned,
	LitPointNormalMapSkinned,
	// Spot light passes (Material::spotShader) for Lit, LitSkinned, LitNormalMap and
	// LitNormalMapSkinned: the point light pass times the cone (PointLight::spotAngle) and the
	// spot's shadow (PointLight::castShadows, Scene::initSpotShadows). Their own vertex programs:
	// the same depth as the base pass.
	//   uses as LitPoint and its twins, and lightSpot, spotShadowX-W, spotShadowParams,
	//   spotShadowMap
	LitSpot,
	LitSpotSkinned,
	LitSpotNormalMap,
	LitSpotNormalMapSkinned,
	// Environment variants (Material::envShader) of Lit, LitSkinned, LitNormalMap and
	// LitNormalMapSkinned, drawn instead of them while the scene has an environment
	// (Scene::setEnvironment): ambient light from above and from below (Lighting::ambientGround)
	// and the environment's reflection. 4 more fragment cycles (5 with a normal map).
	//   uses as their twins, and envLod, ambientUp, envX-Z, envMap
	LitEnv,
	LitEnvSkinned,
	LitEnvNormalMap,
	LitEnvNormalMapSkinned,
	// Deferred lighting, used by the scene renderer itself (Scene::initDeferred loads them).
	// G-buffer pass: the Lit vertex programs with a fragment program writing normal and
	// shininess (depth goes to the depth buffer); the Alpha variants also write the surface
	// alpha for the alpha test.
	//   uses modelViewProj, modelView, normalMatrix, materialSpecular (Alpha: also
	//   materialDiffuse, uvTransform, diffuseMap; Skinned: also joints)
	GBuffer,
	GBufferAlpha,
	GBufferSkinned,
	GBufferAlphaSkinned,
	// Deferred lighting on the SPUs (LightingMode::DeferredSpu): the G-buffer pass into one
	// Half4 target, view depth, normal and shininess (nucleus_gbuffer_packed.cgh). Alpha discards
	// pixels: the target's alpha holds shininess.
	//   uses as the GBuffer variants, and deferredParams
	GBufferPacked,
	GBufferPackedAlpha,
	GBufferPackedSkinned,
	GBufferPackedAlphaSkinned,
	// Clears the packed target to "no surface" on a full-screen quad (vertex positions in clip
	// space): a float target cannot be cleared with a clear command.
	GBufferPackedClear,
	// The G-buffer passes for normal-mapped materials (whose shader has a normalMap sampler),
	// in the same order as above.
	//   uses as their plain twins, and normalMap
	GBufferNormalMap,
	GBufferAlphaNormalMap,
	GBufferSkinnedNormalMap,
	GBufferAlphaSkinnedNormalMap,
	GBufferPackedNormalMap,
	GBufferPackedAlphaNormalMap,
	GBufferPackedSkinnedNormalMap,
	GBufferPackedAlphaSkinnedNormalMap,
	// Light pass: one point light from the G-buffer and the depth buffer into the light
	// buffer, on a full-screen quad (vertex positions in clip space).
	//   uses lightPosition, lightColor, deferredParams, normalBuffer, depthBuffer
	DeferredLight,
	// DeferredLight from the packed G-buffer (DeferredSpu lit by the GPU, Scene::setSpuLightsOnGpu).
	// NUCLEUS_DEBUG builds only: otherwise load() returns ErrNotInBuild.
	//   uses lightPosition, lightColor, deferredParams, packedBuffer
	DeferredLightPacked,
	// DeferredLight and DeferredLightPacked for spot lights: times the cone. DeferredSpotPacked:
	// NUCLEUS_DEBUG builds only, as DeferredLightPacked.
	//   uses as those, and lightSpot
	DeferredSpot,
	DeferredSpotPacked,
	// DeferredSpot with the spot light's shadow (Scene::initSpotShadows).
	//   uses as DeferredSpot, and spotShadowX-W, spotShadowParams, spotShadowMap
	DeferredSpotShadow,
	// Post-processing, used by PostProcess: full-screen quads (vertex positions in clip space)
	// with nucleus_post.vcg, which passes texelSize and postParams on as interpolants.
	// PostToneMap: sceneBuffer times the exposure through the tone curve, luma in alpha.
	// PostFxaa: FXAA on ldrBuffer (luma in alpha). PostFill: postParams as the colour.
	// PostToneMapBloom: PostToneMap with bloomBuffer added. PostBloomDown: sceneBuffer's light
	// above a threshold at a quarter of the size; PostBloomBlur: one direction of a Gaussian on
	// bloomBuffer.
	//   uses texelSize, postParams, postParams2, and sceneBuffer, ldrBuffer or bloomBuffer
	PostToneMap,
	PostFxaa,
	PostFill,
	PostToneMapBloom,
	PostBloomDown,
	PostBloomBlur,
	// PostToneMap and PostToneMapBloom with distance fog (nucleus_post_fog.vcg): the view
	// distance from depthBuffer (Renderer::bindDepthTexture), the fog's colour times envMap
	// along each pixel's view ray.
	//   uses as their twins, and fogRay, fogParams, fogColor, depthBuffer, envMap
	PostToneMapFog,
	PostToneMapBloomFog,
	// The sky, used by Scene::setSky: a full-screen quad at the far plane, skyMap (a cube map)
	// along each pixel's direction times skyParams.x.
	//   uses skyMatrix (inverse projection x view without the camera's position), skyParams, skyMap
	Sky,
	// Unlit for soft particles (ParticleSystem::setSoftness): alpha fades out where the scene
	// behind comes closer than the fade distance. Scene binds depthBuffer
	// (Renderer::bindDepthTexture) and softParams for a particle system's material.
	//   uses as Unlit, and softParams, depthBuffer
	UnlitSoft,
	// Decals, used by Scene::addDecal: on the back faces of the decal's box (a unit cube), the
	// surface behind them from depthBuffer (Renderer::bindDepthTexture), multiplied by diffuseMap.
	//   uses modelViewProj, materialDiffuse, uvTransform, decalSize, decalCamera, decalScale,
	//   decalFade, diffuseMap, depthBuffer
	Decal,
	// ... with a normal map (Decal::normalMap), drawn into the G-buffer it reads (normalBuffer):
	// tilts the normals stored there. Packed: DeferredSpu's.
	//   uses as Decal, but normalMap for diffuseMap, and decalAxisX, decalAxisZ, normalBuffer
	DecalRelief,
	DecalReliefPacked,
	// Lit, LitEnv and LitSpot with the normal from the G-buffer (normalBuffer), for the deferred
	// objects under such a decal; normal-mapped materials too (it is in the stored normal).
	// Packed and LitSpotRelief: DeferredSpu's G-buffer.
	//   uses as their plain twins, and normalBuffer
	LitRelief,
	LitReliefSkinned,
	LitEnvRelief,
	LitEnvReliefSkinned,
	LitReliefPacked,
	LitReliefPackedSkinned,
	LitEnvReliefPacked,
	LitEnvReliefPackedSkinned,
	LitSpotRelief,
	LitSpotReliefSkinned,
};

// Which relief shader stands in for a program: by its fragment program, so for Lit, LitEnv and
// LitSpot with their normal-mapped and skinned twins; None for every other one.
enum class ReliefTwin { None, Lit, LitEnv, LitSpot };
ReliefTwin reliefTwin(const ShaderProgram &program);

// Sets up program with the built-in shader (ShaderProgram::load on the linked-in binaries).
Result load(ShaderProgram &program, Id id);

} // namespace BuiltinShaders
} // namespace nucleus

#endif
