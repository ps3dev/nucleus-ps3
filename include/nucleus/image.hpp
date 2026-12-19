#ifndef NUCLEUS_IMAGE_HPP
#define NUCLEUS_IMAGE_HPP

#include <ppu-types.h>

#include <nucleus/result.hpp>

namespace nucleus {

enum class ImageFormat : u8 {
	Unknown,
	Png,
	Jpeg,
};

// A decoded image in main memory: width x height pixels 0xAARRGGBB, rows top to bottom,
// no padding (the format Texture::create takes). PNG and JPEG are decoded by the system
// decoders (pngdec, jpgdec), loaded for the time of the call. Every PNG colour type comes
// out as ARGB; images without alpha, and JPEGs, get alpha 0xff.
// Link -lpngdec -ljpgdec -lsysmodule.
class Image {
public:
	static constexpr u32 kMaxSize = 4096;	// per side, as Texture::kMaxSize

	Image() = default;
	~Image();

	Image(const Image &) = delete;
	Image &operator=(const Image &) = delete;

	// PNG or JPEG data in memory (e.g. linked in with bin2o), told apart by its signature.
	// The data is only read during the call.
	Result load(const void *data, u32 size);
	// Reads a whole PNG or JPEG file, e.g. "/app_home/data/stone.jpg" or "/dev_hdd0/...".
	Result loadFile(const char *path);
	void release();

	bool valid() const { return pixels_ != nullptr; }
	u32 width() const { return width_; }
	u32 height() const { return height_; }
	ImageFormat format() const { return format_; }
	// True for PNGs that carry alpha (an alpha channel or tRNS); false for opaque ones and JPEGs.
	bool hasAlpha() const { return hasAlpha_; }
	const u32 *pixels() const { return pixels_; }
	u32 *pixels() { return pixels_; }

	// The format of encoded data, by its signature.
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
