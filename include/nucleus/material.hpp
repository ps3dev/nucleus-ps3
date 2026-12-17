#ifndef NUCLEUS_MATERIAL_HPP
#define NUCLEUS_MATERIAL_HPP

#include <ppu-types.h>

#include <nucleus/color.hpp>

namespace nucleus {

class ShaderProgram;

// Surface description drawn with a shader. The scene renderer uploads the fields to the
// shader's standard material constants (see ShaderProgram::StandardParams), when present:
//   materialDiffuse  = diffuse (rgba)
//   materialSpecular = specular.rgb, shininess in w
// Each material gets a unique id used to sort draws; a copy shares the id.
class Material {
public:
	Material();
	explicit Material(ShaderProgram *shader, const Color &diffuse = Colors::White);

	ShaderProgram *shader = nullptr;
	Color diffuse = Colors::White;
	Color specular = Color(0.5f, 0.5f, 0.5f);
	f32 shininess = 32.0f;

	u16 id() const { return id_; }

private:
	u16 id_;
};

} // namespace nucleus

#endif
