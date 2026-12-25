// Stand-in for the engine's, for the tests on the PC: what the physics uses of vectormath.
#ifndef NUCLEUS_MATH_HPP
#define NUCLEUS_MATH_HPP

#include <math.h>

namespace nucleus {

constexpr float kPi = 3.14159265358979323846f;
constexpr float degToRad(float deg) { return deg * (kPi / 180.0f); }

class Point3;

class Vector3 {
public:
	Vector3() = default;
	explicit Vector3(float s) : x(s), y(s), z(s) {}
	Vector3(float px, float py, float pz) : x(px), y(py), z(pz) {}
	explicit Vector3(const Point3 &p);
	float getX() const { return x; }
	float getY() const { return y; }
	float getZ() const { return z; }
	Vector3 &setY(float v) { y = v; return *this; }

private:
	float x = 0, y = 0, z = 0;
};

class Point3 {
public:
	Point3() = default;
	explicit Point3(float s) : v(s) {}
	Point3(float x, float y, float z) : v(x, y, z) {}
	explicit Point3(const Vector3 &p) : v(p) {}
	float getX() const { return v.getX(); }
	float getY() const { return v.getY(); }
	float getZ() const { return v.getZ(); }

private:
	Vector3 v;
};

inline Vector3::Vector3(const Point3 &p) : x(p.getX()), y(p.getY()), z(p.getZ()) {}

class Quat {
public:
	Quat() = default;
	Quat(float px, float py, float pz, float pw) : x(px), y(py), z(pz), w(pw) {}
	static Quat identity() { return Quat(0, 0, 0, 1); }
	float getX() const { return x; }
	float getY() const { return y; }
	float getZ() const { return z; }
	float getW() const { return w; }

private:
	float x = 0, y = 0, z = 0, w = 0;
};

// Only so that mesh.hpp compiles (src/terrain/tests).
class Matrix4 {
public:
	static Matrix4 identity() { return Matrix4(); }
};

// Only so that material.hpp compiles (src/animation/tests).
class Vector4 {
public:
	Vector4(float px, float py, float pz, float pw) : v(px, py, pz, pw) {}

private:
	Quat v;
};

inline Vector3 operator+(const Vector3 &a, const Vector3 &b) { return Vector3(a.getX() + b.getX(), a.getY() + b.getY(), a.getZ() + b.getZ()); }
inline Vector3 operator*(const Vector3 &a, float s) { return Vector3(a.getX() * s, a.getY() * s, a.getZ() * s); }
inline Vector3 operator-(const Vector3 &a) { return a * -1.0f; }
inline Vector3 operator-(const Vector3 &a, const Vector3 &b) { return a + -b; }
inline Vector3 &operator+=(Vector3 &a, const Vector3 &b) { return a = a + b; }
inline Vector3 &operator*=(Vector3 &a, float s) { return a = a * s; }
inline Point3 operator+(const Point3 &a, const Vector3 &b) { return Point3(Vector3(a) + b); }
inline Point3 operator-(const Point3 &a, const Vector3 &b) { return Point3(Vector3(a) - b); }
inline Vector3 operator-(const Point3 &a, const Point3 &b) { return Vector3(a) - Vector3(b); }
inline Point3 &operator+=(Point3 &a, const Vector3 &b) { return a = a + b; }
inline float dot(const Vector3 &a, const Vector3 &b) { return a.getX() * b.getX() + a.getY() * b.getY() + a.getZ() * b.getZ(); }
inline float length(const Vector3 &a) { return sqrtf(dot(a, a)); }
inline Vector3 cross(const Vector3 &a, const Vector3 &b)
{
	return Vector3(a.getY() * b.getZ() - a.getZ() * b.getY(), a.getZ() * b.getX() - a.getX() * b.getZ(),
				   a.getX() * b.getY() - a.getY() * b.getX());
}

inline Vector3 normalize(const Vector3 &v)
{
	const float s = 1.0f / sqrtf(v.getX() * v.getX() + v.getY() * v.getY() + v.getZ() * v.getZ());
	return Vector3(v.getX() * s, v.getY() * s, v.getZ() * s);
}

inline Quat normalize(const Quat &q)
{
	const float s = 1.0f / sqrtf(q.getX() * q.getX() + q.getY() * q.getY() + q.getZ() * q.getZ() + q.getW() * q.getW());
	return Quat(q.getX() * s, q.getY() * s, q.getZ() * s, q.getW() * s);
}

// For src/animation/tests; as vectormath's, the shorter way round.
inline Vector3 lerp(float t, const Vector3 &a, const Vector3 &b) { return a + (b - a) * t; }
inline Quat slerp(float t, const Quat &a, const Quat &b)
{
	float cosine = a.getX() * b.getX() + a.getY() * b.getY() + a.getZ() * b.getZ() + a.getW() * b.getW();
	const float sign = cosine < 0.0f ? -1.0f : 1.0f;
	cosine *= sign;
	float s = 1.0f - t, e = t;
	if (cosine < 0.999f) {
		const float angle = acosf(cosine);
		s = sinf(s * angle) / sinf(angle);
		e = sinf(e * angle) / sinf(angle);
	}
	s *= sign;
	return Quat(a.getX() * s + b.getX() * e, a.getY() * s + b.getY() * e, a.getZ() * s + b.getZ() * e, a.getW() * s + b.getW() * e);
}

} // namespace nucleus

#endif
