#ifndef NUCLEUS_PRIMITIVES_HPP
#define NUCLEUS_PRIMITIVES_HPP

#include <nucleus/color.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

// Generators for basic shapes, centred on the origin, counter-clockwise front faces,
// per-face normals and UVs.
namespace Primitives {

// Axis-aligned cube with edge length size. faceColors: optional 6 colours in the order
// +X, -X, +Y, -Y, +Z, -Z; otherwise every vertex uses color.
Result createCube(Mesh &mesh, f32 size = 1.0f, const Color &color = Colors::White,
				  const Color *faceColors = nullptr);

} // namespace Primitives
} // namespace nucleus

#endif
