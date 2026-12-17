#include <nucleus/renderer.hpp>

#include <malloc.h>
#include <stdio.h>
#include <unistd.h>

#include <sysutil/video.h>

namespace nucleus {

namespace {

constexpr u32 kHostAlignment = 1024 * 1024;	// RSX IO mappings are 1 MiB granular
constexpr u32 kSurfaceAlignment = 64;
constexpr u32 kLabelIndex = 255;
constexpr u32 kBytesPerPixel = 4;				// X8R8G8B8 colour, Z24S8 depth

// Preferred first; 960x1080 is the 1080 mode RSX fill rate copes with.
const u32 kResolutionIds[] = {
	VIDEO_RESOLUTION_960x1080,
	VIDEO_RESOLUTION_720,
	VIDEO_RESOLUTION_480,
	VIDEO_RESOLUTION_576,
};

} // namespace

Renderer::~Renderer()
{
	shutdown();
}

Result Renderer::init(const RendererConfig &config)
{
	if (context_)
		return Result::ErrAlreadyInitialized;

	if (config.hostBufferSize < config.commandBufferSize || config.hostBufferSize % kHostAlignment != 0)
		return Result::ErrInvalidArgument;

	// The host buffer stays mapped to RSX for the life of the process: PSL1GHT has no
	// rsx teardown that unmaps it, so it is never freed (also not by shutdown()).
	if (!hostBuffer_) {
		hostBuffer_ = memalign(kHostAlignment, config.hostBufferSize);
		if (!hostBuffer_)
			return Result::ErrHostAlloc;
	}

	if (rsxInit(&context_, config.commandBufferSize, config.hostBufferSize, hostBuffer_) != 0 || !context_) {
		context_ = nullptr;
		return Result::ErrRsxInit;
	}

	Result r = initVideo();
	if (ok(r)) {
		waitIdle();
		gcmSetFlipMode(GCM_FLIP_VSYNC);
		r = allocSurfaces();
	}
	if (!ok(r)) {
		shutdown();
		return r;
	}

	backBuffer_ = 0;
	firstFlip_ = true;
	frameIndex_ = 0;
	printf("nucleus: renderer %ux%u, aspect %.3f\n", width_, height_, aspect_);
	return Result::Ok;
}

Result Renderer::initVideo()
{
	videoResolution res;
	s32 resId = -1;
	for (u32 id : kResolutionIds) {
		if (videoGetResolutionAvailability(VIDEO_PRIMARY, id, VIDEO_ASPECT_AUTO, 0) != 1)
			continue;
		if (videoGetResolution(id, &res) == 0) {
			resId = static_cast<s32>(id);
			break;
		}
	}
	if (resId < 0)
		return Result::ErrNoResolution;

	videoConfiguration vconfig = {};
	vconfig.resolution = static_cast<u8>(resId);
	vconfig.format = VIDEO_BUFFER_FORMAT_XRGB;
	vconfig.aspect = VIDEO_ASPECT_AUTO;
	vconfig.pitch = static_cast<u32>(res.width) * kBytesPerPixel;
	if (videoConfigure(VIDEO_PRIMARY, &vconfig, nullptr, 0) != 0)
		return Result::ErrVideoConfigure;

	videoState state;
	if (videoGetState(VIDEO_PRIMARY, 0, &state) != 0)
		return Result::ErrVideoConfigure;

	aspect_ = (state.displayMode.aspect == VIDEO_ASPECT_4_3) ? 4.0f / 3.0f : 16.0f / 9.0f;
	width_ = res.width;
	height_ = res.height;
	return Result::Ok;
}

Result Renderer::allocSurfaces()
{
	colorPitch_ = width_ * kBytesPerPixel;
	depthPitch_ = width_ * kBytesPerPixel;

	for (u32 i = 0; i < kFrameBufferCount; ++i) {
		colorBuffer_[i] = static_cast<u32 *>(rsxMemalign(kSurfaceAlignment, height_ * colorPitch_));
		if (!colorBuffer_[i])
			return Result::ErrRsxAlloc;
		rsxAddressToOffset(colorBuffer_[i], &colorOffset_[i]);
		gcmSetDisplayBuffer(i, colorOffset_[i], colorPitch_, width_, height_);
	}

	depthBuffer_ = static_cast<u32 *>(rsxMemalign(kSurfaceAlignment, height_ * depthPitch_));
	if (!depthBuffer_)
		return Result::ErrRsxAlloc;
	rsxAddressToOffset(depthBuffer_, &depthOffset_);
	return Result::Ok;
}

void Renderer::shutdown()
{
	if (!context_)
		return;

	gcmSetWaitFlip(context_);
	rsxFinish(context_, 1);

	for (u32 i = 0; i < kFrameBufferCount; ++i) {
		if (colorBuffer_[i]) {
			rsxFree(colorBuffer_[i]);
			colorBuffer_[i] = nullptr;
		}
	}
	if (depthBuffer_) {
		rsxFree(depthBuffer_);
		depthBuffer_ = nullptr;
	}
	context_ = nullptr;
}

void Renderer::setClearColor(f32 r, f32 g, f32 b, f32 a)
{
	clearColor_ = Color(r, g, b, a).toARGB32();
}

void Renderer::setRenderTarget(u32 index)
{
	gcmSurface sf = {};

	sf.colorFormat = GCM_SURFACE_X8R8G8B8;
	sf.colorTarget = GCM_SURFACE_TARGET_0;
	sf.colorLocation[0] = GCM_LOCATION_RSX;
	sf.colorOffset[0] = colorOffset_[index];
	sf.colorPitch[0] = colorPitch_;
	for (u32 i = 1; i < GCM_MAX_MRT_COUNT; ++i) {
		sf.colorLocation[i] = GCM_LOCATION_RSX;
		sf.colorOffset[i] = 0;
		sf.colorPitch[i] = 64;
	}

	sf.depthFormat = GCM_SURFACE_ZETA_Z24S8;
	sf.depthLocation = GCM_LOCATION_RSX;
	sf.depthOffset = depthOffset_;
	sf.depthPitch = depthPitch_;

	sf.type = GCM_SURFACE_TYPE_LINEAR;
	sf.antiAlias = GCM_SURFACE_CENTER_1;

	sf.width = width_;
	sf.height = height_;
	sf.x = 0;
	sf.y = 0;

	rsxSetSurface(context_, &sf);
}

void Renderer::setDefaultState()
{
	rsxSetColorMask(context_, GCM_COLOR_MASK_B | GCM_COLOR_MASK_G | GCM_COLOR_MASK_R | GCM_COLOR_MASK_A);
	rsxSetColorMaskMrt(context_, 0);

	const u16 x = 0, y = 0;
	const u16 w = static_cast<u16>(width_), h = static_cast<u16>(height_);
	const f32 zmin = 0.0f, zmax = 1.0f;
	f32 scale[4] = { w * 0.5f, h * -0.5f, (zmax - zmin) * 0.5f, 0.0f };
	f32 offset[4] = { x + w * 0.5f, y + h * 0.5f, (zmax + zmin) * 0.5f, 0.0f };

	rsxSetViewport(context_, x, y, w, h, zmin, zmax, scale, offset);
	rsxSetScissor(context_, x, y, w, h);
	for (u32 i = 0; i < 8; ++i)
		rsxSetViewportClip(context_, i, w, h);

	rsxSetDepthTestEnable(context_, GCM_TRUE);
	rsxSetDepthFunc(context_, GCM_LESS);
	rsxSetDepthWriteEnable(context_, GCM_TRUE);
	rsxSetZMinMaxControl(context_, GCM_FALSE, GCM_TRUE, GCM_FALSE);
	rsxSetShadeModel(context_, GCM_SHADE_MODEL_SMOOTH);
	rsxSetFrontFace(context_, GCM_FRONTFACE_CCW);
	applyCullMode();
}

void Renderer::setCullMode(CullMode mode)
{
	cullMode_ = mode;
	if (context_ && inFrame_)
		applyCullMode();
}

void Renderer::applyCullMode()
{
	switch (cullMode_) {
	case CullMode::None:
		rsxSetCullFaceEnable(context_, GCM_FALSE);
		break;
	case CullMode::Back:
		rsxSetCullFace(context_, GCM_CULL_BACK);
		rsxSetCullFaceEnable(context_, GCM_TRUE);
		break;
	case CullMode::Front:
		rsxSetCullFace(context_, GCM_CULL_FRONT);
		rsxSetCullFaceEnable(context_, GCM_TRUE);
		break;
	}
}

void Renderer::beginFrame()
{
	if (!context_)
		return;

	inFrame_ = true;
	frameStats_ = RenderStats();

	setRenderTarget(backBuffer_);
	setDefaultState();

	// Mesh data is written by the PPU between frames; drop stale vertex cache lines once per frame.
	rsxInvalidateVertexCache(context_);

	rsxSetClearColor(context_, clearColor_);
	rsxSetClearDepthStencil(context_, 0xffffff00);
	rsxClearSurface(context_, GCM_CLEAR_R | GCM_CLEAR_G | GCM_CLEAR_B | GCM_CLEAR_A |
							  GCM_CLEAR_S | GCM_CLEAR_Z);
}

void Renderer::endFrame()
{
	if (!context_)
		return;

	// Wait for the flip queued last frame before queueing the next one.
	if (firstFlip_)
		gcmResetFlipStatus();
	else
		waitFlip();

	gcmSetFlip(context_, backBuffer_);
	rsxFlushBuffer(context_);
	gcmSetWaitFlip(context_);

	backBuffer_ ^= 1;
	firstFlip_ = false;
	++frameIndex_;
	inFrame_ = false;
	lastStats_ = frameStats_;
}

void Renderer::waitFlip()
{
	while (gcmGetFlipStatus() != 0)
		usleep(200);
	gcmResetFlipStatus();
}

void Renderer::waitIdle()
{
	rsxSetWriteBackendLabel(context_, kLabelIndex, labelValue_);
	rsxSetWaitLabel(context_, kLabelIndex, labelValue_);
	++labelValue_;

	rsxSetWriteBackendLabel(context_, kLabelIndex, labelValue_);
	rsxFlushBuffer(context_);
	while (*reinterpret_cast<vu32 *>(gcmGetLabelAddress(kLabelIndex)) != labelValue_)
		usleep(30);
	++labelValue_;
}

} // namespace nucleus
