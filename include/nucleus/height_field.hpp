/*! \file nucleus/height_field.hpp
\brief A landscape's heights.
*/

#ifndef NUCLEUS_HEIGHT_FIELD_HPP
#define NUCLEUS_HEIGHT_FIELD_HPP

#include <ppu-types.h>

#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

/*! \brief A grid of heights: the shape of a landscape, in main memory.

Its points lie in rows along +X, one row after the other along +Z, at equal distances. A square of
the grid is two triangles, divided from its corner at +X to its corner at +Z; Terrain draws exactly
these, and height() answers for them.

\code
HeightField field;
field.create(heights, 257, 257, 1.0f);              // 256 x 256 units around the origin
const f32 ground = field.height(x, z);
\endcode
*/
class HeightField {
public:
	/*! \brief Points along a side at most. */
	static constexpr u32 kMaxPoints = 1025;

	/*! \brief Creates an empty object. */
	HeightField() = default;
	/*! \brief Frees the memory, as release(). */
	~HeightField();

	HeightField(const HeightField &) = delete;				/*!< \brief Not copyable. */
	HeightField &operator=(const HeightField &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Creates the field from an array, which is copied.

	\param heights pointsX * pointsZ heights, the row at the lowest z first, each from the lowest x
	on.
	\param pointsX Points along X, 2 to kMaxPoints.
	\param pointsZ Points along Z, 2 to kMaxPoints.
	\param spacing The distance between neighbouring points.
	\param centre The middle of the field in the world; the heights count from its y.
	\return Result::Ok, ErrInvalidArgument (also for heights that are not finite) or
	ErrOutOfMemory.
	*/
	Result create(const f32 *heights, u32 pointsX, u32 pointsZ, f32 spacing = 1.0f, const Point3 &centre = Point3(0.0f));

	/*! \brief Creates the field from a raw file: 16-bit unsigned heights, little-endian, in the
	order of create(), and nothing else, as landscape editors export them (.r16, .raw).

	\param path The file.
	\param pointsX Points along X, 2 to kMaxPoints.
	\param pointsZ Points along Z, 2 to kMaxPoints.
	\param spacing The distance between neighbouring points.
	\param lowest The height that the file's 0 stands for.
	\param highest The height that the file's 65535 stands for.
	\param centre As for create().
	\return As create(), ErrFileRead, or ErrInvalidData when the file has another size.
	*/
	Result loadRaw16(const char *path, u32 pointsX, u32 pointsZ, f32 spacing, f32 lowest, f32 highest,
					 const Point3 &centre = Point3(0.0f));

	/*! \brief Frees the memory. Nothing may use the field any more. */
	void release();

	/*! \brief Returns whether the field was created. */
	bool valid() const { return heights_ != nullptr; }
	/*! \brief Returns the number of points along X. */
	u32 pointsX() const { return pointsX_; }
	/*! \brief Returns the number of points along Z. */
	u32 pointsZ() const { return pointsZ_; }
	/*! \brief Returns the distance between neighbouring points. */
	f32 spacing() const { return spacing_; }
	/*! \brief Returns the first point's place in the world, at the lowest x and z, with the y that
	the heights count from.
	*/
	const Point3 &origin() const { return origin_; }
	/*! \brief Returns the heights, in the order of create(). */
	const f32 *heights() const { return heights_; }
	/*! \brief Returns the lowest height. */
	f32 lowest() const { return lowest_; }
	/*! \brief Returns the highest height. */
	f32 highest() const { return highest_; }

	/*! \brief Returns whether a place lies on the field, seen from above.

	\param x The place's x in the world.
	\param z The place's z in the world.
	*/
	bool contains(f32 x, f32 z) const;

	/*! \brief Returns the y of the ground in the world, as it is drawn.

	\param x The place's x in the world. Outside the field: the nearest place on its edge counts.
	\param z The place's z in the world; as x.
	\return The y; 0 without a field.
	*/
	f32 height(f32 x, f32 z) const;

	/*! \brief Returns the ground's direction, smooth over the triangles' edges, as it is lit.

	\param x The place's x in the world. Outside the field: the nearest place on its edge counts.
	\param z The place's z in the world; as x.
	\return A unit vector, pointing up from the ground; straight up without a field.
	*/
	Vector3 normal(f32 x, f32 z) const;

	/*! \brief Returns the ground's direction at a point of the grid, from the points around it.

	\param ix The point's column, below pointsX().
	\param iz The point's row, below pointsZ().
	\return A unit vector.
	*/
	Vector3 pointNormal(u32 ix, u32 iz) const;

private:
	// The square a place lies in and the place in it, 0 to 1.
	void locate(f32 x, f32 z, u32 &ix, u32 &iz, f32 &fx, f32 &fz) const;
	Result allocate(u32 pointsX, u32 pointsZ, f32 spacing, const Point3 &centre);
	Result finish();

	f32 *heights_ = nullptr;
	u32 pointsX_ = 0;
	u32 pointsZ_ = 0;
	f32 spacing_ = 0.0f;
	f32 lowest_ = 0.0f;
	f32 highest_ = 0.0f;
	Point3 origin_ = Point3(0.0f);
};

} // namespace nucleus

#endif
