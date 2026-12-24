/*! \file nucleus/primitives.hpp
\brief Generators for basic shapes.
*/

#ifndef NUCLEUS_PRIMITIVES_HPP
#define NUCLEUS_PRIMITIVES_HPP

#include <nucleus/color.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

/*! \brief Generators for basic shapes.

The shapes are centred on the origin, +Y up, with counter-clockwise front faces, outward normals,
UVs in [0, 1] with the origin at the top left, and tangents (computeTangents(): normal maps work on
them).

They allocate temporary main memory: call them at load time, not per frame. All of them return
Result::Ok, ErrInvalidArgument for sizes or segment counts out of range, ErrOutOfMemory or
ErrRsxAlloc.
*/
namespace Primitives {

/*! \brief Creates an axis-aligned cube.

\param mesh Receives the shape.
\param size The edge length.
\param color The colour of every vertex, without faceColors.
\param faceColors Optional: 6 colours in the order +X, -X, +Y, -Y, +Z, -Z.
\return Result::Ok or an error, as above.
*/
Result createCube(Mesh &mesh, f32 size = 1.0f, const Color &color = Colors::White,
				  const Color *faceColors = nullptr);

/*! \brief Creates a plane in XZ facing +Y.

\param mesh Receives the shape.
\param width The size along X.
\param depth The size along Z.
\param segmentsX Quads along X.
\param segmentsZ Quads along Z.
\param color The colour of every vertex.
\return Result::Ok or an error, as above.
*/
Result createPlane(Mesh &mesh, f32 width = 1.0f, f32 depth = 1.0f, u32 segmentsX = 1, u32 segmentsZ = 1,
				   const Color &color = Colors::White);

/*! \brief Creates a UV sphere.

\param mesh Receives the shape.
\param radius The radius.
\param slices Segments around Y, at least 3.
\param stacks Segments from pole to pole, at least 2.
\param color The colour of every vertex.
\return Result::Ok or an error, as above.
*/
Result createSphere(Mesh &mesh, f32 radius = 0.5f, u32 slices = 24, u32 stacks = 16,
					const Color &color = Colors::White);

/*! \brief Creates a cylinder along Y, with caps.

\param mesh Receives the shape.
\param radius The radius.
\param height The height along Y.
\param slices Segments around Y, at least 3.
\param color The colour of every vertex.
\return Result::Ok or an error, as above.
*/
Result createCylinder(Mesh &mesh, f32 radius = 0.5f, f32 height = 1.0f, u32 slices = 24,
					  const Color &color = Colors::White);

/*! \brief Creates a capsule along Y: a cylinder between two half spheres.

\param mesh Receives the shape.
\param radius The radius of the cylinder and the half spheres.
\param halfHeight Half the cylinder's height, without the half spheres.
\param slices Segments around Y, at least 3.
\param stacks Segments over both half spheres, at least 2 and even.
\param color The colour of every vertex.
\return Result::Ok or an error, as above.
*/
Result createCapsule(Mesh &mesh, f32 radius = 0.25f, f32 halfHeight = 0.5f, u32 slices = 24, u32 stacks = 12,
					 const Color &color = Colors::White);

/*! \brief Creates a cone along Y, with a capped base.

\param mesh Receives the shape.
\param radius The base's radius.
\param height The height: the apex is at +height / 2, the base at -height / 2.
\param slices Segments around Y, at least 3.
\param color The colour of every vertex.
\return Result::Ok or an error, as above.
*/
Result createCone(Mesh &mesh, f32 radius = 0.5f, f32 height = 1.0f, u32 slices = 24,
				  const Color &color = Colors::White);

/*! \brief Creates a torus in the XZ plane.

\param mesh Receives the shape.
\param majorRadius From the centre to the middle of the tube.
\param minorRadius The tube's radius.
\param majorSegments Segments around Y.
\param minorSegments Segments around the tube.
\param color The colour of every vertex.
\return Result::Ok or an error, as above.
*/
Result createTorus(Mesh &mesh, f32 majorRadius = 0.5f, f32 minorRadius = 0.2f, u32 majorSegments = 32,
				   u32 minorSegments = 16, const Color &color = Colors::White);

} // namespace Primitives
} // namespace nucleus

#endif
