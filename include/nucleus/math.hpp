/*! \file nucleus/math.hpp
\brief The math types of the engine: vectormath's, and angle conversions.

All engine math is vectormath (AoS, C++), in the SIMD (AltiVec) build PSL1GHT ships; its types are
used here under the nucleus namespace.

Conventions: column vectors, column-major storage, right-handed; matrices compose as P * V * M * v.
Matrix4::perspective maps z to [-1, 1]; the RSX viewport maps that to [0, 1].
*/

#ifndef NUCLEUS_MATH_HPP
#define NUCLEUS_MATH_HPP

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-copy"
#include <vectormath/cpp/vectormath_aos.h>
#pragma GCC diagnostic pop

namespace nucleus {

using Vectormath::Aos::Matrix3;		/*!< \brief A 3x3 matrix, column-major. */
using Vectormath::Aos::Matrix4;		/*!< \brief A 4x4 matrix, column-major. */
using Vectormath::Aos::Point3;		/*!< \brief A position: three components, with an implied w of 1. */
using Vectormath::Aos::Quat;		/*!< \brief A quaternion; unit quaternions are rotations. */
using Vectormath::Aos::Transform3;	/*!< \brief A 3x4 matrix: a rotation (and scale) with a translation. */
using Vectormath::Aos::Vector3;		/*!< \brief A direction or offset: three components, with an implied w of 0. */
using Vectormath::Aos::Vector4;		/*!< \brief Four components. */

/*! \brief The ratio of a circle's circumference to its diameter. */
constexpr float kPi = 3.14159265358979323846f;

/*! \brief Converts degrees to radians.

\param deg An angle in degrees.
\return The angle in radians.
*/
constexpr float degToRad(float deg) { return deg * (kPi / 180.0f); }

/*! \brief Converts radians to degrees.

\param rad An angle in radians.
\return The angle in degrees.
*/
constexpr float radToDeg(float rad) { return rad * (180.0f / kPi); }

} // namespace nucleus

#endif
