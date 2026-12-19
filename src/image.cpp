#include <nucleus/image.hpp>

#include <jpgdec/jpgdec.h>
#include <pngdec/pngdec.h>
#include <ppu-asm.h>
#include <sysmodule/sysmodule.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace nucleus {

namespace {

constexpr u32 kPngChunkTrns = 0x10;	// pngDecInfo::chunk_info: tRNS present
constexpr u32 kMaxFileSize = 64u << 20;

// The decoders allocate their work memory through these.
void *decoderMalloc(u32 size, void * /*arg*/) { return malloc(size); }
void decoderFree(void *ptr, void * /*arg*/) { free(ptr); }

// Loads a system module for the lifetime of the object, unless something else already had it
// loaded (then leaves it loaded).
class ScopedModule {
public:
	explicit ScopedModule(sysModuleId id) : id_(id)
	{
		if (sysModuleIsLoaded(id) == 0) {
			ok_ = true;
		} else if (sysModuleLoad(id) == 0) {
			ok_ = true;
			loaded_ = true;
		}
	}
	~ScopedModule()
	{
		if (loaded_)
			sysModuleUnload(id_);
	}
	bool ok() const { return ok_; }

private:
	sysModuleId id_;
	bool ok_ = false;
	bool loaded_ = false;
};

bool sizeOk(u32 width, u32 height)
{
	return width > 0 && height > 0 && width <= Image::kMaxSize && height <= Image::kMaxSize;
}

} // namespace

Image::~Image()
{
	release();
}

void Image::release()
{
	free(pixels_);
	pixels_ = nullptr;
	width_ = height_ = 0;
	format_ = ImageFormat::Unknown;
	hasAlpha_ = false;
}

ImageFormat Image::detect(const void *data, u32 size)
{
	static const u8 kPng[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
	const u8 *p = static_cast<const u8 *>(data);
	if (!p)
		return ImageFormat::Unknown;
	if (size >= sizeof(kPng) && memcmp(p, kPng, sizeof(kPng)) == 0)
		return ImageFormat::Png;
	if (size >= 3 && p[0] == 0xff && p[1] == 0xd8 && p[2] == 0xff)
		return ImageFormat::Jpeg;
	return ImageFormat::Unknown;
}

Result Image::load(const void *data, u32 size)
{
	release();
	switch (detect(data, size)) {
	case ImageFormat::Png:
		return decodePng(data, size);
	case ImageFormat::Jpeg:
		return decodeJpeg(data, size);
	default:
		printf("nucleus: Image::load: neither PNG nor JPEG data\n");
		return Result::ErrInvalidArgument;
	}
}

Result Image::loadFile(const char *path)
{
	release();
	if (!path)
		return Result::ErrInvalidArgument;
	FILE *f = fopen(path, "rb");
	if (!f) {
		printf("nucleus: cannot open %s\n", path);
		return Result::ErrFileRead;
	}
	Result r = Result::ErrFileRead;
	void *data = nullptr;
	long size = -1;
	if (fseek(f, 0, SEEK_END) == 0)
		size = ftell(f);
	if (size > 0 && static_cast<unsigned long>(size) <= kMaxFileSize && fseek(f, 0, SEEK_SET) == 0) {
		data = malloc(static_cast<size_t>(size));
		if (!data)
			r = Result::ErrOutOfMemory;
		else if (fread(data, 1, static_cast<size_t>(size), f) == static_cast<size_t>(size))
			r = Result::Ok;
	}
	fclose(f);
	if (ok(r))
		r = load(data, static_cast<u32>(size));
	else
		printf("nucleus: cannot read %s\n", path);
	free(data);
	return r;
}

Result Image::decodePng(const void *data, u32 size)
{
	ScopedModule module(SYSMODULE_PNGDEC);
	if (!module.ok()) {
		printf("nucleus: cannot load the PNG decoder module\n");
		return Result::ErrDecode;
	}

	pngDecThreadInParam threadIn;
	pngDecThreadOutParam threadOut;
	memset(&threadIn, 0, sizeof(threadIn));
	threadIn.spu_enable = PNGDEC_SPU_THREAD_DISABLE;
	threadIn.ppu_prio = 512;
	threadIn.spu_prio = 200;
	threadIn.malloc_func = reinterpret_cast<pngCbCtrlMalloc>(__get_opd32(decoderMalloc));
	threadIn.free_func = reinterpret_cast<pngCbCtrlFree>(__get_opd32(decoderFree));

	s32 handle;
	s32 ret = pngDecCreate(&handle, &threadIn, &threadOut);
	if (ret != 0) {
		printf("nucleus: pngDecCreate: 0x%08x\n", static_cast<u32>(ret));
		return Result::ErrDecode;
	}

	pngDecSource src;
	memset(&src, 0, sizeof(src));
	src.stream_sel = PNGDEC_BUFFER;
	src.stream_ptr = const_cast<void *>(data);
	src.stream_size = size;
	src.spu_enable = PNGDEC_SPU_THREAD_DISABLE;

	Result r = Result::ErrDecode;
	s32 sub;
	pngDecOpnInfo openInfo;
	ret = pngDecOpen(handle, &sub, &src, &openInfo);
	if (ret == 0) {
		pngDecInfo info;
		ret = pngDecReadHeader(handle, sub, &info);
		if (ret == 0 && !sizeOk(info.width, info.height)) {
			printf("nucleus: PNG %ux%u: size not supported (1..%u)\n", info.width, info.height, kMaxSize);
			r = Result::ErrInvalidArgument;
			ret = -1;
		}
		bool alpha = false;
		pngDecOutParam out;
		if (ret == 0) {
			alpha = info.color_space == PNGDEC_GRAYSCALE_ALPHA || info.color_space == PNGDEC_RGBA ||
					(info.chunk_info & kPngChunkTrns) != 0;
			pngDecInParam in;
			memset(&in, 0, sizeof(in));
			in.output_mode = PNGDEC_TOP_TO_BOTTOM;
			in.color_space = PNGDEC_ARGB;
			in.bit_depth = 8;
			in.pack_flag = PNGDEC_1BYTE_PER_1PIXEL;
			in.alpha_select = alpha ? PNGDEC_STREAM_ALPHA : PNGDEC_FIX_ALPHA;
			in.alpha = 0xff;
			ret = pngDecSetParameter(handle, sub, &in, &out);
		}
		if (ret == 0 && (out.width != info.width || out.height != info.height)) {
			ret = -1;
		}
		if (ret == 0) {
			pixels_ = static_cast<u32 *>(malloc(out.width * out.height * 4));
			if (!pixels_) {
				r = Result::ErrOutOfMemory;
			} else {
				pngDecDataCtrlParam ctrl;
				ctrl.output_bytes_per_line = out.width * 4;
				pngDecDataInfo dataInfo;
				ret = pngDecDecodeData(handle, sub, reinterpret_cast<u8 *>(pixels_), &ctrl, &dataInfo);
				if (ret == 0 && dataInfo.decode_status == PNGDEC_STATUS_FINISH) {
					width_ = out.width;
					height_ = out.height;
					format_ = ImageFormat::Png;
					hasAlpha_ = alpha;
					r = Result::Ok;
				}
			}
		}
		pngDecClose(handle, sub);
	}
	pngDecDestroy(handle);

	if (!ok(r)) {
		if (r == Result::ErrDecode)
			printf("nucleus: PNG decoding failed: 0x%08x\n", static_cast<u32>(ret));
		release();
	}
	return r;
}

Result Image::decodeJpeg(const void *data, u32 size)
{
	ScopedModule module(SYSMODULE_JPGDEC);
	if (!module.ok()) {
		printf("nucleus: cannot load the JPEG decoder module\n");
		return Result::ErrDecode;
	}

	jpgDecThreadInParam threadIn;
	jpgDecThreadOutParam threadOut;
	memset(&threadIn, 0, sizeof(threadIn));
	threadIn.spu_enable = JPGDEC_SPU_THREAD_DISABLE;
	threadIn.ppu_prio = 512;
	threadIn.spu_prio = 200;
	threadIn.malloc_func = reinterpret_cast<jpgCbCtrlMalloc>(__get_opd32(decoderMalloc));
	threadIn.free_func = reinterpret_cast<jpgCbCtrlFree>(__get_opd32(decoderFree));

	s32 handle;
	s32 ret = jpgDecCreate(&handle, &threadIn, &threadOut);
	if (ret != 0) {
		printf("nucleus: jpgDecCreate: 0x%08x\n", static_cast<u32>(ret));
		return Result::ErrDecode;
	}

	jpgDecSource src;
	memset(&src, 0, sizeof(src));
	src.stream_sel = JPGDEC_BUFFER;
	src.stream_ptr = const_cast<void *>(data);
	src.stream_size = size;
	src.spu_enable = JPGDEC_SPU_THREAD_DISABLE;

	Result r = Result::ErrDecode;
	s32 sub;
	jpgDecOpnInfo openInfo;
	ret = jpgDecOpen(handle, &sub, &src, &openInfo);
	if (ret == 0) {
		jpgDecInfo info;
		ret = jpgDecReadHeader(handle, sub, &info);
		if (ret == 0 && info.color_space == 0) {
			printf("nucleus: JPEG colour space not supported\n");
			ret = -1;
		}
		if (ret == 0 && !sizeOk(info.width, info.height)) {
			printf("nucleus: JPEG %ux%u: size not supported (1..%u)\n", info.width, info.height, kMaxSize);
			r = Result::ErrInvalidArgument;
			ret = -1;
		}
		jpgDecOutParam out;
		if (ret == 0) {
			jpgDecInParam in;
			memset(&in, 0, sizeof(in));
			in.down_scale = 1;
			in.quality_mode = JPGDEC_QUALITY;
			in.output_mode = JPGDEC_TOP_TO_BOTTOM;
			in.color_space = JPGDEC_ARGB;
			in.alpha = 0xff;
			ret = jpgDecSetParameter(handle, sub, &in, &out);
		}
		if (ret == 0 && (out.width != info.width || out.height != info.height)) {
			ret = -1;
		}
		if (ret == 0) {
			pixels_ = static_cast<u32 *>(malloc(out.width * out.height * 4));
			if (!pixels_) {
				r = Result::ErrOutOfMemory;
			} else {
				jpgDecDataCtrlParam ctrl;
				ctrl.output_bytes_per_line = out.width * 4;
				jpgDecDataInfo dataInfo;
				ret = jpgDecDecodeData(handle, sub, reinterpret_cast<u8 *>(pixels_), &ctrl, &dataInfo);
				if (ret == 0 && dataInfo.decode_status == JPGDEC_STATUS_FINISH) {
					width_ = out.width;
					height_ = out.height;
					format_ = ImageFormat::Jpeg;
					hasAlpha_ = false;
					r = Result::Ok;
				}
			}
		}
		jpgDecClose(handle, sub);
	}
	jpgDecDestroy(handle);

	if (!ok(r)) {
		if (r == Result::ErrDecode)
			printf("nucleus: JPEG decoding failed: 0x%08x\n", static_cast<u32>(ret));
		release();
	}
	return r;
}

} // namespace nucleus
