#ifndef NUCLEUS_PRIMITIVES_HPP
#define NUCLEUS_PRIMITIVES_HPP

#include <nucleus/color.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

// Generators for basic shapes: centred on the origin, +Y up, counter-clockwise front faces,
// outward normals, UVs in [0, 1] with the origin top-left, tangents (computeTangents: normal
// maps work on them). Every vertex gets color.
// They allocate temporary CPU memory: call at load time, not per frame.
namespace Primitives {

// Axis-aligned cube with edge length size. faceColors: optional 6 colours in the order
// +X, -X, +Y, -Y, +Z, -Z; otherwise every vertex uses color.
Result createCube(Mesh &mesh, f32 size = 1.0f, const Color &color = Colors::White,
				  const Color *faceColors = nullptr);

// Plane in XZ facing +Y, width along X, depth along Z, split into segmentsX x segmentsZ quads.
Result createPlane(Mesh &mesh, f32 width = 1.0f, f32 depth = 1.0f, u32 segmentsX = 1, u32 segmentsZ = 1,
				   const Color &color = Colors::White);

// UV sphere: slices around Y (>= 3), stacks from pole to pole (>= 2).
Result createSphere(Mesh &mesh, f32 radius = 0.5f, u32 slices = 24, u32 stacks = 16,
					const Color &color = Colors::White);

// Cylinder along Y with caps.
Result createCylinder(Mesh &mesh, f32 radius = 0.5f, f32 height = 1.0f, u32 slices = 24,
					  const Color &color = Colors::White);

// Capsule along Y: a cylinder of 2 * halfHeight between two half spheres. slices around Y (>= 3),
// stacks over both half spheres (>= 2, even).
Result createCapsule(Mesh &mesh, f32 radius = 0.25f, f32 halfHeight = 0.5f, u32 slices = 24, u32 stacks = 12,
					 const Color &color = Colors::White);

// Cone along Y: apex at +height/2, capped base at -height/2.
Result createCone(Mesh &mesh, f32 radius = 0.5f, f32 height = 1.0f, u32 slices = 24,
				  const Color &color = Colors::White);

// Torus in the XZ plane: majorRadius to the tube centre, minorRadius of the tube.
Result createTorus(Mesh &mesh, f32 majorRadius = 0.5f, f32 minorRadius = 0.2f, u32 majorSegments = 32,
				   u32 minorSegments = 16, const Color &color = Colors::White);

} // namespace Primitives
} // namespace nucleus

#endif
