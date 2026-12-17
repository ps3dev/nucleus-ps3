#include <nucleus/builtin_shaders.hpp>

namespace nucleus {
namespace BuiltinShaders {

const char kUnlitVertex[] = R"(
void main(float3 position : POSITION,
		  float4 color : COLOR0,
		  uniform float4x4 modelViewProj,
		  uniform float4 materialDiffuse,
		  out float4 oPosition : POSITION,
		  out float4 oColor : COLOR0)
{
	oPosition = mul(modelViewProj, float4(position, 1.0f));
	oColor = color * materialDiffuse;
}
)";

const char kUnlitFragment[] = R"(
void main(float4 color : COLOR0,
		  out float4 oColor : COLOR0)
{
	oColor = color;
}
)";

const char kNormalsVertex[] = R"(
void main(float3 position : POSITION,
		  float3 normal : NORMAL,
		  float4 color : COLOR0,
		  uniform float4x4 modelViewProj,
		  uniform float4x4 normalMatrix,
		  uniform float4 materialDiffuse,
		  out float4 oPosition : POSITION,
		  out float3 oNormal : TEXCOORD0,
		  out float4 oColor : COLOR0)
{
	oPosition = mul(modelViewProj, float4(position, 1.0f));
	oNormal = mul((float3x3)normalMatrix, normal);
	oColor = color * materialDiffuse;
}
)";

const char kNormalsFragment[] = R"(
void main(float3 normal : TEXCOORD0,
		  float4 color : COLOR0,
		  out float4 oColor : COLOR0)
{
	float3 n = normalize(normal);
	oColor = float4((n * 0.5f + 0.5f) * color.rgb, color.a);
}
)";

} // namespace BuiltinShaders
} // namespace nucleus
