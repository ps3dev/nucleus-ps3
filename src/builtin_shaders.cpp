#include <nucleus/builtin_shaders.hpp>

namespace nucleus {
namespace BuiltinShaders {

const char kUnlitVertex[] = R"(
void main(float3 position : POSITION,
		  float4 color : COLOR0,
		  uniform float4x4 modelViewProj,
		  uniform float4 tint,
		  out float4 oPosition : POSITION,
		  out float4 oColor : COLOR0)
{
	oPosition = mul(modelViewProj, float4(position, 1.0f));
	oColor = color * tint;
}
)";

const char kUnlitFragment[] = R"(
void main(float4 color : COLOR0,
		  out float4 oColor : COLOR0)
{
	oColor = color;
}
)";

} // namespace BuiltinShaders
} // namespace nucleus
