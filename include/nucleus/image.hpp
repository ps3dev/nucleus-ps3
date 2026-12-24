/*! \file nucleus/image.hpp
\brief Images decoded from PNG and JPEG data.
*/

#ifndef NUCLEUS_IMAGE_HPP
#define NUCLEUS_IMAGE_HPP

#include <ppu-types.h>

#include <nucleus/result.hpp>

namespace nucleus {

/*! \brief What encoded image data is. */
enum class ImageFormat : u8 {
	Unknown,	/*!< \brief Neither PNG nor JPEG. */
	Png,		/*!< \brief A PNG file. */
	Jpeg,		/*!< \brief A JPEG file. */
};

/*! \brief A decoded image in main memory.

It holds width x height pixels 0xAARRGGBB, rows top to bottom, without padding: the format
Texture::create takes. PNG and JPEG are decoded by the system decoders (pngdec, jpgdec), loaded for
the time of the call. Every PNG colour type comes out as ARGB; images without alpha, and JPEGs, get
alpha 0xff.

\note Link with <tt>-lpngdec -ljpgdec -lsysmodule</tt>.
*/
class Image {
public:
	static constexpr u32 kMaxSize = 4096;	/*!< \brief Pixels per side at most, as Texture::kMaxSize. */

	/*! \brief Creates an empty object. */
	Image() = default;
	/*! \brief Frees the pixels, as release(). */
	~Image();

	Image(const Image &) = delete;				/*!< \brief Not copyable. */
	Image &operator=(const Image &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Decodes PNG or JPEG data in memory, told apart by its signature.

	\param data The file's contents (e.g. linked in with bin2o); read during the call only.
	\param size Its size in bytes.
	\return Result::Ok, ErrInvalidArgument, ErrOutOfMemory, or ErrDecode when the data is damaged or
	of another format.
	*/
	Result load(const void *data, u32 size);

	/*! \brief Reads and decodes a whole PNG or JPEG file.

	\param path The file, e.g. "/app_home/data/stone.jpg" or "/dev_hdd0/...".
	\return As load(), or ErrFileRead.
	*/
	Result loadFile(const char *path);

	/*! \brief Frees the pixels. */
	void release();

	/*! \brief Returns whether the image holds pixels. */
	bool valid() const { return pixels_ != nullptr; }
	/*! \brief Returns the width in pixels. */
	u32 width() const { return width_; }
	/*! \brief Returns the height in pixels. */
	u32 height() const { return height_; }
	/*! \brief Returns the format the image was decoded from. */
	ImageFormat format() const { return format_; }

	/*! \brief Returns whether it came from a PNG that carries alpha (an alpha channel or tRNS);
	false for opaque ones and JPEGs.
	*/
	bool hasAlpha() const { return hasAlpha_; }

	/*! \brief Returns the pixels 0xAARRGGBB, row by row from the top; nullptr without an image. */
	const u32 *pixels() const { return pixels_; }
	/*! \brief Returns the pixels, to be changed in place. */
	u32 *pixels() { return pixels_; }

	/*! \brief Tells the format of encoded data by its signature.

	\param data The encoded data.
	\param size Its size in bytes.
	\return The format, or ImageFormat::Unknown.
	*/
	static ImageFormat detect(const void *data, u32 size);

private:
	Result decodePng(const void *data, u32 size);
	Result decodeJpeg(const void *data, u32 size);

	u32 *pixels_ = nullptr;
	u32 width_ = 0;
	u32 height_ = 0;
	ImageFormat format_ = ImageFormat::Unknown;
	bool hasAlpha_ = false;
};

} // namespace nucleus

#endif
