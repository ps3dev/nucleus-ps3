#include <nucleus/follow_camera.hpp>

#include <math.h>

#include <nucleus/camera.hpp>
#include <nucleus/physics/physics_world.hpp>

namespace nucleus {
namespace {

constexpr f32 kSkin = 0.01f;	// so far the ball stays from what it hit

// How much of a change is made in dt when about 63% are in `seconds`.
f32 share(f32 dt, f32 seconds) { return seconds > 0.0f ? 1.0f - expf(-dt / seconds) : 1.0f; }

// Where a ball gets to on the way between two points.
f32 reach(const PhysicsWorld *world, const Point3 &from, const Vector3 &way, f32 length, const FollowCamera::Settings &s)
{
	PhysicsRayHit hit;
	if (!world || !(length > 1e-4f) || !world->ballCast(from, from + way * length, s.radius, hit, kNoBody, s.ignoredGroups))
		return length;
	const f32 most = hit.fraction * length - kSkin;
	return most > 0.0f ? most : 0.0f;
}

} // namespace

void FollowCamera::reset(f32 yaw, f32 pitch)
{
	yaw_ = yaw;
	pitch_ = pitch;
	placed_ = false;
	turn(0.0f, 0.0f);
}

void FollowCamera::turn(f32 yaw, f32 pitch)
{
	yaw_ = remainderf(yaw_ + yaw, 2.0f * kPi);
	pitch_ += pitch;
	pitch_ = pitch_ > settings_.highest ? settings_.highest : pitch_ < settings_.lowest ? settings_.lowest : pitch_;
}

Vector3 FollowCamera::onGround(const Stick &stick) const
{
	const f32 s = sinf(yaw_), c = cosf(yaw_);
	const Vector3 way(stick.x * c - stick.y * s, 0.0f, -stick.x * s - stick.y * c);
	const f32 l = length(way);
	return l > 1.0f ? way * (1.0f / l) : way;
}

void FollowCamera::update(const Input &input, const PhysicsWorld *world, const Point3 &feet, f32 dt, Camera &camera)
{
	const Stick look = input.rightStick(settings_.pad);
	const f32 most = settings_.turnSpeed * dt;
	turn(-look.x * most, (settings_.invertY ? look.y : -look.y) * most);
	update(world, feet, dt, camera);
}

void FollowCamera::update(const PhysicsWorld *world, const Point3 &feet, f32 dt, Camera &camera)
{
	const Settings &s = settings_;
	const Point3 head = feet + Vector3(0.0f, s.height, 0.0f);
	if (!placed_) {
		centre_ = head;
		distance_ = s.distance;
		placed_ = true;
	}
	const Vector3 behind = head - centre_;
	const f32 across = share(dt, s.follow);
	centre_ += Vector3(behind.getX() * across, behind.getY() * share(dt, s.climb), behind.getZ() * across);

	// The centre lags behind the head, perhaps around a corner: it stays where the head can see it.
	const Vector3 lag = centre_ - head;
	const f32 late = length(lag);
	if (late > 1e-4f) {
		const f32 free = reach(world, head, lag * (1.0f / late), late, s);
		if (free < late)
			centre_ = head + lag * (free / late);
	}

	const Vector3 forward(-sinf(yaw_) * cosf(pitch_), -sinf(pitch_), -cosf(yaw_) * cosf(pitch_));
	const f32 free = reach(world, centre_, -forward, s.distance, s);
	distance_ += (s.distance - distance_) * share(dt, s.back);
	if (distance_ > free)
		distance_ = free;	// at once: it must not be seen from within the wall
	const Point3 eye = centre_ - forward * distance_;
	camera.lookAt(eye, eye + forward);
}

} // namespace nucleus
