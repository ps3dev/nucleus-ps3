#include <nucleus/material.hpp>

namespace nucleus {

namespace {

u16 nextMaterialId()
{
	static u16 next = 1;
	return next++;
}

} // namespace

Material::Material() : id_(nextMaterialId())
{
}

Material::Material(ShaderProgram *s, const Color &d) : shader(s), diffuse(d), id_(nextMaterialId())
{
}

} // namespace nucleus
