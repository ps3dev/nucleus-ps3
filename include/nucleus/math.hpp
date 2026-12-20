#ifndef NUCLEUS_MATH_HPP
#define NUCLEUS_MATH_HPP

// All engine math is vectormath (AoS, C++), the SIMD (AltiVec) build PSL1GHT ships.
// Conventions: column vectors, column-major storage, right-handed, matrices compose as
// P * V * M * v. Matrix4::perspective maps z to [-1, 1]; the RSX viewport maps that to [0, 1].
// The vectormath headers trip -Wdeprecated-copy (implicit copy next to a user operator=); silence
// only that, only for them.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-copy"
#include <vectormath/cpp/vectormath_aos.h>
#pragma GCC diagnostic pop

namespace nucleus {

using Vectormath::Aos::Matrix3;
using Vectormath::Aos::Matrix4;
using Vectormath::Aos::Point3;
using Vectormath::Aos::Quat;
using Vectormath::Aos::Transform3;
using Vectormath::Aos::Vector3;
using Vectormath::Aos::Vector4;

constexpr float kPi = 3.14159265358979323846f;

constexpr float degToRad(float deg) { return deg * (kPi / 180.0f); }
constexpr float radToDeg(float rad) { return rad * (180.0f / kPi); }

} // namespace nucleus

#endif
