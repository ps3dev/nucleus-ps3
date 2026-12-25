// Stand-in for the engine's, for the tests on the PC: keeps where it is and what it looks at.
#ifndef NUCLEUS_CAMERA_HPP
#define NUCLEUS_CAMERA_HPP

#include <nucleus/math.hpp>

namespace nucleus {

class Camera {
public:
	void lookAt(const Point3 &e, const Point3 &t) { eye = e; target = t; }
	Point3 eye, target;
};

} // namespace nucleus

#endif
