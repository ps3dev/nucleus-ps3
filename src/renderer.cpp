#include <nucleus/clock.hpp>
#include <nucleus/renderer.hpp>

#include <algorithm>
#include <malloc.h>
#include <stdio.h>
#include <unistd.h>

#include <ppu-asm.h>
#include <sys/systime.h>
#include <sysutil/video.h>

#include <nucleus/texture.hpp>

namespace nucleus {

namespace {

constexpr u32 kHostAlignment = 1024 * 1024;	// RSX IO mappings are 1 MiB granular
constexpr u32 kStateBufferSize = 64 * 1024;
constexpr u32 kBytesPerPixel = 4;				// X8R8G8B8 colour, Z24S8 depth

// Labels 0-63 belong to the system.
constexpr u32 kLabelFrameDone = 128;			// frameIndex + 1 of the last frame the GPU finished
constexpr u32 kLabelPrepared = 129;				// seq << 16 | buffer << 8 | flip queue id
constexpr u32 kLabelBufferStatus = 130;			// + buffer: kBufferIdle / kBufferBusy
constexpr u32 kLabelReady = 133;				// + seq % kFrameBufferCount: as kLabelPrepared
constexpr u32 kLabelDraw = 136;					// NUCLEUS_DEBUG_RSX: frame << 16 | draw, after each draw
constexpr u32 kLabelWait = 255;
constexpr u32 kReportGpuMarks = 0;			// + slot * kGpuMarks + mark: gpuMark timestamps
constexpr u32 kBufferIdle = 0;
constexpr u32 kBufferBusy = 1;

constexpr u8 kColorTile = 0;
constexpr u8 kDepthTile = 1;
constexpr u32 kTileCount = 15;

// Commands that did not fit into a side buffer (Renderer::splitFrame), dropped.
volatile u32 g_sideDropped = 0;
#ifdef NUCLEUS_PROFILE
u64 g_bufferFull[3];	// the system's callback for a full command buffer, as a function descriptor
u64 g_bufferTicks;		// spent in it this frame
u32 g_bufferWaits;
#endif
constexpr u32 kSideReserveWords = 64;	// kept free for endFrame's return

// Graphics exceptions the RSX reported (gcmSetGraphicsHandler: called on another thread).
volatile u32 g_gfxExceptions = 0;
volatile u32 g_gfxExceptionValue = 0;

void graphicsHandler(const u32 value)
{
	g_gfxExceptionValue = value;
	g_gfxExceptions = g_gfxExceptions + 1;
}
// The part of the RSX's compression memory each tile region uses: one tag per 64 KiB.
constexpr u32 kCompressionTags = 0x800;
struct TileTags {
	u32 first, count;
};
TileTags g_tileTags[kTileCount] = {};
u32 g_tilesInUse = (1u << kColorTile) | (1u << kDepthTile);	// bit t: tile region t is taken
constexpr u8 kZcull = 0;

// Preferred first; 960x1080 is the 1080 mode RSX fill rate copes with.
const u32 kResolutionIds[] = {
	VIDEO_RESOLUTION_960x1080,
	VIDEO_RESOLUTION_720,
	VIDEO_RESOLUTION_480,
	VIDEO_RESOLUTION_576,
};

u32 alignUp(u32 v, u32 a) { return (v + a - 1) & ~(a - 1); }

vu32 *label(u32 index) { return reinterpret_cast<vu32 *>(gcmGetLabelAddress(static_cast<u8>(index))); }

// Shared with the vblank and flip handlers, which run on the graphics interrupt thread.
struct FlipState {
	volatile bool active;
	volatile bool pending;		// a flip was issued and has not happened yet
	volatile u32 displayed;		// buffer on screen
	volatile u32 flipping;		// buffer of the pending flip
	volatile u32 lastSeq;		// frame number (frameIndex + 1) of the last flip issued
	volatile PresentMode mode;
};
FlipState gFlip = {};

} // namespace

Renderer::~Renderer()
{
	shutdown();
}

Result Renderer::init(const RendererConfig &config)
{
	if (context_)
		return Result::ErrAlreadyInitialized;

	if (config.hostBufferSize % kHostAlignment != 0 ||
		config.hostBufferSize < config.commandBufferSize + kStateBufferSize)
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

#ifdef NUCLEUS_PROFILE
	// Times the system's callback. It is a function of 32-bit descriptors (code, TOC).
	const u32 *full = reinterpret_cast<const u32 *>(reinterpret_cast<uintptr_t>(static_cast<gcmContextCallback>(context_->callback)));
	g_bufferFull[0] = full[0];
	g_bufferFull[1] = full[1];
	context_->callback = reinterpret_cast<gcmContextCallback>(static_cast<uintptr_t>(__get_opd32(mainBufferFull)));
#endif

	gcmSetGraphicsHandler(graphicsHandler);
	stalled_ = false;

	// Host buffer layout: [command buffer][state command buffer][host heap].
	u8 *host = static_cast<u8 *>(hostBuffer_);
	stateBuffer_ = reinterpret_cast<u32 *>(host + config.commandBufferSize);
	commandBufferSize_ = config.commandBufferSize;
	rsxAddressToOffset(stateBuffer_, &stateBufferOffset_);
	const u32 heapStart = config.commandBufferSize + kStateBufferSize;
	hostHeapReady_ = false;
	if (config.hostBufferSize > heapStart)
		hostHeapReady_ = heapInit(&hostHeap_, host + heapStart, config.hostBufferSize - heapStart) != 0;

	Result r = initVideo();
	if (ok(r)) {
		waitIdle();
		r = allocSurfaces();
	}
	if (!ok(r)) {
		shutdown();
		return r;
	}
	recordDefaultState();
	presentMode_ = config.presentMode;
	initFlip();

	frameIndex_ = 0;
	printf("nucleus: renderer %ux%u, aspect %.3f, pitch %u, tiled colour %d depth %d, zcull %d, host heap %u KiB\n",
		   width_, height_, aspect_, colorPitch_, colorTiled_, depthTiled_, zcullBound_,
		   hostHeapReady_ ? (config.hostBufferSize - heapStart) / 1024 : 0);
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

	width_ = res.width;
	height_ = res.height;
	// Tiled surfaces need one of the pitches the tile unit supports; the display uses the same.
	const u32 linearPitch = width_ * kBytesPerPixel;
	const u32 tiledPitch = gcmGetTiledPitchSize(linearPitch);
	colorPitch_ = tiledPitch ? tiledPitch : linearPitch;
	depthPitch_ = colorPitch_;

	videoConfiguration vconfig = {};
	vconfig.resolution = static_cast<u8>(resId);
	vconfig.format = VIDEO_BUFFER_FORMAT_XRGB;
	vconfig.aspect = VIDEO_ASPECT_AUTO;
	vconfig.pitch = colorPitch_;
	if (videoConfigure(VIDEO_PRIMARY, &vconfig, nullptr, 0) != 0)
		return Result::ErrVideoConfigure;

	videoState state;
	if (videoGetState(VIDEO_PRIMARY, 0, &state) != 0)
		return Result::ErrVideoConfigure;

	aspect_ = (state.displayMode.aspect == VIDEO_ASPECT_4_3) ? 4.0f / 3.0f : 16.0f / 9.0f;
	return Result::Ok;
}

Result Renderer::allocSurfaces()
{
	// Heights padded for Zcull (64 lines); every buffer starts on a 64 KiB tile boundary.
	const u32 paddedHeight = alignUp(height_, GCM_ZCULL_ALIGN_HEIGHT);
	const bool tileable = gcmGetTiledPitchSize(colorPitch_) == colorPitch_;	// a pitch the tile unit supports

	// Colour: all buffers in one region, one tile.
	const u32 frameSize = alignUp(colorPitch_ * paddedHeight, GCM_TILE_ALIGN_OFFSET);
	const u32 colorSize = frameSize * kFrameBufferCount;
	colorRegion_ = rsxMemalign(GCM_TILE_ALIGN_OFFSET, colorSize);
	if (!colorRegion_)
		return Result::ErrRsxAlloc;
	u32 colorBase = 0;
	rsxAddressToOffset(colorRegion_, &colorBase);
	if (tileable && gcmSetTileInfo(kColorTile, GCM_LOCATION_RSX, colorBase, colorSize, colorPitch_,
								   GCM_COMPMODE_DISABLED, 0, 0) == 0)
		colorTiled_ = gcmBindTile(kColorTile) == 0;
	for (u32 i = 0; i < kFrameBufferCount; ++i) {
		colorOffset_[i] = colorBase + i * frameSize;
		gcmSetDisplayBuffer(static_cast<u8>(i), colorOffset_[i], colorPitch_, width_, height_);
	}

	// Depth: its own compressed tile, on another memory bank than colour; Zcull on top.
	const u32 depthSize = alignUp(depthPitch_ * paddedHeight, GCM_TILE_ALIGN_OFFSET);
	depthRegion_ = rsxMemalign(GCM_TILE_ALIGN_OFFSET, depthSize);
	if (!depthRegion_)
		return Result::ErrRsxAlloc;
	rsxAddressToOffset(depthRegion_, &depthOffset_);
	depthTiled_ = tileable && bindTile(kDepthTile, depthOffset_, depthSize, depthPitch_, 2, true);
	if (depthTiled_)
		zcullBound_ = gcmBindZcull(kZcull, depthOffset_, alignUp(width_, GCM_ZCULL_ALIGN_WIDTH), paddedHeight, 0,
								   GCM_ZCULL_Z24S8, GCM_SURFACE_CENTER_1, GCM_ZCULL_LESS, GCM_ZCULL_LONES,
								   GCM_SCULL_SFUNC_LESS, 1, 0xff) == 0;
	return Result::Ok;
}

void Renderer::releaseSurfaces()
{
	if (zcullBound_)
		gcmUnbindZcull(kZcull);
	if (depthTiled_)
		gcmUnbindTile(kDepthTile);
	if (colorTiled_)
		gcmUnbindTile(kColorTile);
	zcullBound_ = depthTiled_ = colorTiled_ = false;
	if (colorRegion_)
		rsxFree(colorRegion_);
	if (depthRegion_)
		rsxFree(depthRegion_);
	colorRegion_ = depthRegion_ = nullptr;
}

// The state every frame starts from, recorded once into the state command buffer; beginFrame()
// calls it. Cull mode and render target change at run time and are set outside it.
void Renderer::recordDefaultState()
{
	gcmContextData rec;
	rec.begin = stateBuffer_;
	rec.current = stateBuffer_;
	rec.end = stateBuffer_ + kStateBufferSize / sizeof(u32) - 1;
	rec.callback = 0;	// never reached: the state is a few hundred bytes

	rsxSetColorMask(&rec, GCM_COLOR_MASK_B | GCM_COLOR_MASK_G | GCM_COLOR_MASK_R | GCM_COLOR_MASK_A);
	rsxSetColorMaskMrt(&rec, 0);

	const u16 x = 0, y = 0;
	const u16 w = static_cast<u16>(width_), h = static_cast<u16>(height_);
	const f32 zmin = 0.0f, zmax = 1.0f;
	f32 scale[4] = { w * 0.5f, h * -0.5f, (zmax - zmin) * 0.5f, 0.0f };
	f32 offset[4] = { x + w * 0.5f, y + h * 0.5f, (zmax + zmin) * 0.5f, 0.0f };

	rsxSetViewport(&rec, x, y, w, h, zmin, zmax, scale, offset);
	rsxSetScissor(&rec, x, y, w, h);
	for (u32 i = 0; i < 8; ++i)
		rsxSetViewportClip(&rec, i, w, h);

	rsxSetDepthTestEnable(&rec, GCM_TRUE);
	rsxSetDepthFunc(&rec, GCM_LESS);
	rsxSetDepthWriteEnable(&rec, GCM_TRUE);
	rsxSetZMinMaxControl(&rec, GCM_FALSE, GCM_TRUE, GCM_FALSE);
	if (zcullBound_) {
		rsxSetZCullControl(&rec, GCM_ZCULL_LESS, GCM_ZCULL_LONES);
		rsxSetZCullEnable(&rec, GCM_TRUE, GCM_FALSE);
	}
	rsxSetBlendEnable(&rec, GCM_FALSE);
	rsxSetAlphaTestEnable(&rec, GCM_FALSE);
	rsxSetShadeModel(&rec, GCM_SHADE_MODEL_SMOOTH);
	rsxSetFrontFace(&rec, GCM_FRONTFACE_CCW);

	// The rest of the RSX's documented initial state: librsx sets none at init, so the RSX would
	// otherwise keep whatever these were before.
	rsxSetBlendEnableMrt(&rec, GCM_FALSE, GCM_FALSE, GCM_FALSE);
	rsxSetBlendEquation(&rec, GCM_FUNC_ADD, GCM_FUNC_ADD);
	rsxSetBlendFunc(&rec, GCM_ONE, GCM_ZERO, GCM_ONE, GCM_ZERO);
	rsxSetAlphaFunc(&rec, GCM_ALWAYS, 0);
	rsxSetAntialiasingControl(&rec, GCM_FALSE, GCM_FALSE, GCM_FALSE, 0xffff);
	rsxSetDepthBoundsTestEnable(&rec, GCM_FALSE);
	rsxSetStencilTestEnable(&rec, GCM_FALSE);
	rsxSetTwoSidedStencilTestEnable(&rec, GCM_FALSE);
	rsxSetLogicOpEnable(&rec, GCM_FALSE);
	rsxSetDitherEnable(&rec, GCM_TRUE);
	rsxSetFragmentProgramGammaEnable(&rec, GCM_FALSE);
	rsxSetPolygonOffsetFillEnable(&rec, GCM_FALSE);
	rsxSetPolygonSmoothEnable(&rec, GCM_FALSE);
	rsxSetFrontPolygonMode(&rec, GCM_POLYGON_MODE_FILL);
	rsxSetBackPolygonMode(&rec, GCM_POLYGON_MODE_FILL);
	rsxSetPointSpriteControl(&rec, GCM_FALSE, 0, 0);
	rsxSetUserClipPlaneControl(&rec, GCM_USER_CLIP_PLANE_DISABLE, GCM_USER_CLIP_PLANE_DISABLE,
							   GCM_USER_CLIP_PLANE_DISABLE, GCM_USER_CLIP_PLANE_DISABLE, GCM_USER_CLIP_PLANE_DISABLE,
							   GCM_USER_CLIP_PLANE_DISABLE);
	rsxSetRestartIndexEnable(&rec, GCM_FALSE);
	rsxSetFrequencyDividerOperation(&rec, 0);
	rsxSetTwoSideLightEnable(&rec, GCM_FALSE);
	rsxSetZPixelCountEnable(&rec, GCM_FALSE);
	rsxSetZCullStatsEnable(&rec, GCM_FALSE);
	rsxSetRenderEnable(&rec, GCM_TRUE, 0);
	stateWords_ = static_cast<u32>(rec.current - stateBuffer_);
	rsxSetReturnCommand(&rec);
}

void Renderer::initFlip()
{
	for (u32 i = 0; i < kFrameBufferCount; ++i)
		*label(kLabelBufferStatus + i) = kBufferIdle;
	// Buffer 0 is on screen (display buffer 0 after videoConfigure); rendering starts in 1.
	*label(kLabelBufferStatus + 0) = kBufferBusy;
	*label(kLabelPrepared) = 0;
	*label(kLabelDraw) = 0;
	*label(kLabelFrameDone) = 0;
	backBuffer_ = 1;
	lastPreparedBuffer_ = 0;

	gFlip.displayed = 0;
	gFlip.flipping = 0;
	gFlip.pending = false;
	gFlip.lastSeq = 0;
	gFlip.mode = presentMode_;
	for (u32 i = 0; i < kFrameBufferCount; ++i)
		*label(kLabelReady + i) = 0;
	__sync();
	gFlip.active = true;

	gcmSetFlipMode(GCM_FLIP_HSYNC);		// the flip is issued in vblank: no tearing
	gcmSetVBlankHandler(vblankHandler);
	gcmSetFlipHandler(flipHandler);
}

// At every vblank: show the next frame the GPU has finished, if any. Fifo: the frame after
// the last one shown, so every frame is shown in order. Latest: the newest, skipping the rest.
// The labels carry the low 16 bits of the frame number; lastSeq keeps all 32.
void Renderer::vblankHandler(u32)
{
	if (!gFlip.active || gFlip.pending)
		return;
	const u32 last = gFlip.lastSeq;
	u32 seq, prepared;
	if (gFlip.mode == PresentMode::Fifo) {
		seq = last + 1;
		prepared = *label(kLabelReady + seq % kFrameBufferCount);
		if ((prepared >> 16) != (seq & 0xffff))
			return;	// not rendered yet
	} else {
		prepared = *label(kLabelPrepared);
		const u32 ahead = ((prepared >> 16) - last) & 0xffff;
		if (ahead == 0 || ahead >= 0x8000)
			return;	// nothing newer than what is on screen
		seq = last + ahead;
	}
	if (gcmSetFlipImmediate(static_cast<u8>(prepared & 0xff)) != 0)
		return;
	gFlip.flipping = (prepared >> 8) & 0xff;
	gFlip.lastSeq = seq;
	gFlip.pending = true;
}

// After a flip: the buffers from the old screen buffer up to the new one (frames shown and
// frames skipped) may be rendered into again.
void Renderer::flipHandler(u32)
{
	if (!gFlip.active)
		return;
	const u32 shown = gFlip.flipping;
	for (u32 i = gFlip.displayed; i != shown; i = (i + 1) % kFrameBufferCount)
		*label(kLabelBufferStatus + i) = kBufferIdle;
	gFlip.displayed = shown;
	gFlip.pending = false;
}

void Renderer::shutdown()
{
	if (!context_)
		return;

	if (!inFrame_)
		callPendingSide();
	waitIdle();
	if (gFlip.active && !stalled_) {
		// Show a black frame before the surfaces go: the display keeps scanning the buffer on
		// screen, and once its tile is unbound a picture reads as garbage. Black (all zero bytes)
		// reads the same tiled or not.
		if (!inFrame_) {
			const u32 clearColor = clearColor_;
			clearColor_ = 0;
			beginFrame();
			endFrame();
			clearColor_ = clearColor;
			waitIdle();
		}
		// Let it reach the screen (a few vblanks), then stop flipping.
		for (u32 i = 0; i < 1000 && (gFlip.displayed != lastPreparedBuffer_ || gFlip.pending); ++i)
			usleep(1000);
		gFlip.active = false;
		gcmSetVBlankHandler(nullptr);
		gcmSetFlipHandler(nullptr);
	}
	releaseSurfaces();
	for (u32 *&side : sideBuffer_) {
		freeHostMemory(side);
		side = nullptr;
	}
	pendingSide_ = -1;
	hostHeapReady_ = false;
	stateBuffer_ = nullptr;
	context_ = nullptr;
}

void *Renderer::allocHostMemory(u32 size, u32 alignment)
{
	if (!context_ || !hostHeapReady_ || size == 0)
		return nullptr;
	return heapAllocateAligned(&hostHeap_, size, alignment < 16 ? 16 : alignment);
}

void Renderer::freeHostMemory(void *ptr)
{
	if (ptr && context_ && hostHeapReady_)
		heapFree(&hostHeap_, ptr);
}

void Renderer::setClearColor(f32 r, f32 g, f32 b, f32 a)
{
	clearColor_ = Color(r, g, b, a).toARGB32();
}

void Renderer::setRenderTarget(u32 index)
{
	setSurface(&colorOffset_[index], &colorPitch_, nullptr, 1, GCM_SURFACE_X8R8G8B8);
}

void Renderer::setSurface(const u32 *colorOffsets, const u32 *colorPitches, const u8 *locations, u32 count,
						  u8 colorFormat, u32 width, u32 height)
{
	static const u8 kTargets[kMaxRenderTargets] = {
		GCM_SURFACE_TARGET_0, GCM_SURFACE_TARGET_MRT1, GCM_SURFACE_TARGET_MRT2, GCM_SURFACE_TARGET_MRT3,
	};
	gcmSurface sf = {};

	sf.colorFormat = colorFormat;
	sf.colorTarget = kTargets[count - 1];
	for (u32 i = 0; i < GCM_MAX_MRT_COUNT; ++i) {
		sf.colorLocation[i] = locations && i < count ? locations[i] : GCM_LOCATION_RSX;
		sf.colorOffset[i] = i < count ? colorOffsets[i] : 0;
		sf.colorPitch[i] = i < count ? colorPitches[i] : 64;
	}

	sf.depthFormat = GCM_SURFACE_ZETA_Z24S8;
	sf.depthLocation = GCM_LOCATION_RSX;
	sf.depthOffset = depthOffset_;
	sf.depthPitch = depthPitch_;

	sf.type = GCM_SURFACE_TYPE_LINEAR;
	sf.antiAlias = GCM_SURFACE_CENTER_1;

	const bool frameSize = (width == 0 || width == width_) && (height == 0 || height == height_);
	sf.width = static_cast<u16>(frameSize ? width_ : width);
	sf.height = static_cast<u16>(frameSize ? height_ : height);
	sf.x = 0;
	sf.y = 0;

	rsxSetSurface(context_, &sf);
	// The RSX does not dither float targets: dithering must be off while drawing into one.
	floatTarget_ = colorFormat == GCM_SURFACE_F_W16Z16Y16X16;
	const bool dither = !floatTarget_;
	if (dither != dither_) {
		rsxSetDitherEnable(context_, dither ? GCM_TRUE : GCM_FALSE);
		dither_ = dither;
	}
	if (!frameSize) {
		setViewport(0, 0, width, height);	// until the next target change
	} else if (viewportSet_) {
		setViewport(0, 0, width_, height_);
		viewportSet_ = false;
	}
	if (depthOnly_) {
		// Back from a depth target: colour writes and Zcull.
		rsxSetColorMask(context_, GCM_COLOR_MASK_B | GCM_COLOR_MASK_G | GCM_COLOR_MASK_R | GCM_COLOR_MASK_A);
		if (zcullBound_)
			rsxSetZCullEnable(context_, GCM_TRUE, GCM_FALSE);
		depthOnly_ = false;
	}
	// Targets 1-3 are written only where their colour mask allows.
	static const u32 kMrtMask[kMaxRenderTargets] = { 0, 0x000000f0, 0x00000ff0, 0x0000fff0 };
	if (count != mrtCount_)
		rsxSetColorMaskMrt(context_, kMrtMask[count - 1]);
	mrtCount_ = count;
}

void Renderer::setViewport(u32 x, u32 y, u32 width, u32 height)
{
	if (!context_)
		return;
	const u16 vx = static_cast<u16>(x), vy = static_cast<u16>(y);
	const u16 w = static_cast<u16>(width), h = static_cast<u16>(height);
	f32 scale[4] = { w * 0.5f, h * -0.5f, 0.5f, 0.0f };
	f32 offset[4] = { vx + w * 0.5f, vy + h * 0.5f, 0.5f, 0.0f };
	rsxSetViewport(context_, vx, vy, w, h, 0.0f, 1.0f, scale, offset);
	rsxSetScissor(context_, vx, vy, w, h);
	// The clip rectangles too: the default state's, the frame's size, would cut a larger target.
	for (u32 i = 0; i < 8; ++i)
		rsxSetViewportClip(context_, i, static_cast<u16>(vx + w), static_cast<u16>(vy + h));
	viewportSet_ = true;
}

void Renderer::setDepthTarget(const Texture &depth)
{
	if (!context_ || !inFrame_ || !depth.valid() || depth.format() != TextureFormat::Depth24)
		return;
	gcmSurface sf = {};
	sf.colorFormat = GCM_SURFACE_A8R8G8B8;
	sf.colorTarget = GCM_SURFACE_TARGET_NONE;
	for (u32 i = 0; i < GCM_MAX_MRT_COUNT; ++i) {
		sf.colorLocation[i] = GCM_LOCATION_RSX;
		sf.colorOffset[i] = 0;
		sf.colorPitch[i] = 64;
	}
	sf.depthFormat = GCM_SURFACE_ZETA_Z24S8;
	sf.depthLocation = GCM_LOCATION_RSX;
	sf.depthOffset = depth.offset();
	sf.depthPitch = depth.pitch();
	sf.type = GCM_SURFACE_TYPE_LINEAR;
	sf.antiAlias = GCM_SURFACE_CENTER_1;
	sf.width = static_cast<u16>(depth.width());
	sf.height = static_cast<u16>(depth.height());
	rsxSetSurface(context_, &sf);
	// Zcull belongs to the frame's depth buffer.
	if (zcullBound_)
		rsxSetZCullEnable(context_, GCM_FALSE, GCM_FALSE);
	rsxSetColorMask(context_, 0);
	if (mrtCount_ != 1)
		rsxSetColorMaskMrt(context_, 0);
	mrtCount_ = 1;
	setViewport(0, 0, depth.width(), depth.height());
	depthOnly_ = true;
	floatTarget_ = false;
}

void Renderer::clearDepth()
{
	if (!context_ || !inFrame_)
		return;
	rsxSetClearDepthStencil(context_, 0xffffff00);
	rsxClearSurface(context_, GCM_CLEAR_Z | GCM_CLEAR_S);
}

void Renderer::setRenderTarget(const Texture &target)
{
	const Texture *targets[1] = { &target };
	setRenderTargets(targets, 1);
}

void Renderer::setRenderTargets(const Texture *const *targets, u32 count)
{
	if (!context_ || !inFrame_ || !targets || count == 0 || count > kMaxRenderTargets ||
		targets[0]->width() > width_ || targets[0]->height() > height_)
		return;
	u32 offsets[kMaxRenderTargets], pitches[kMaxRenderTargets];
	u8 locations[kMaxRenderTargets];
	for (u32 i = 0; i < count; ++i) {
		offsets[i] = targets[i]->offset();
		pitches[i] = targets[i]->pitch();
		locations[i] = targets[i]->inHostMemory() ? GCM_LOCATION_CELL : GCM_LOCATION_RSX;
	}
	// A8R8G8B8 keeps alpha, unlike the frame's format. Targets drawn together share a format.
	setSurface(offsets, pitches, locations, count,
			   targets[0]->format() == TextureFormat::Half4 ? GCM_SURFACE_F_W16Z16Y16X16 : GCM_SURFACE_A8R8G8B8,
			   targets[0]->width(), targets[0]->height());
}

void Renderer::setBackBufferTarget()
{
	if (!context_ || !inFrame_)
		return;
	claimBackBuffer();
	setRenderTarget(backBuffer_);
}

// Once a frame: the GPU waits until the back buffer has left the screen, then marks it busy.
void Renderer::claimBackBuffer()
{
	if (backBufferClaimed_)
		return;
	gpuMark(kGpuMarkBackBufferWait);
	rsxSetWaitLabel(context_, kLabelBufferStatus + backBuffer_, kBufferIdle);
	rsxSetWriteCommandLabel(context_, kLabelBufferStatus + backBuffer_, kBufferBusy);
	gpuMark(kGpuMarkBackBufferFree);
	backBufferClaimed_ = true;
}

void Renderer::setSceneTarget(const Texture *target)
{
	if (inFrame_)
		return;
	if (target && (!target->valid() || target->width() != width_ || target->height() != height_ ||
				   (target->format() != TextureFormat::Argb8 && target->format() != TextureFormat::Half4)))
		return;
	sceneTarget_ = target;
}

void Renderer::setMainTarget()
{
	if (!context_ || !inFrame_)
		return;
	if (sceneTarget_)
		setRenderTarget(*sceneTarget_);
	else
		setRenderTarget(backBuffer_);
}

void Renderer::clearTarget(u32 argb)
{
	if (!context_ || !inFrame_)
		return;
	rsxSetClearColor(context_, argb);
	rsxClearSurface(context_, GCM_CLEAR_R | GCM_CLEAR_G | GCM_CLEAR_B | GCM_CLEAR_A);
}

volatile u32 *Renderer::labelAddress(u32 index) const
{
	return index < 256 ? label(index) : nullptr;
}

void Renderer::gpuWriteLabel(u32 index, u32 value)
{
	if (context_ && inFrame_ && index < 256)
		rsxSetWriteBackendLabel(context_, static_cast<u8>(index), value);
}

void Renderer::gpuWaitLabel(u32 index, u32 value)
{
	if (context_ && inFrame_ && index < 256)
		rsxSetWaitLabel(context_, static_cast<u8>(index), value);
}

void Renderer::gpuWriteHostWord(volatile u32 *word, u32 value)
{
	u32 offset = 0;
	if (!context_ || !inFrame_ || !word || rsxAddressToOffset(const_cast<u32 *>(word), &offset) != 0)
		return;
	rsxInlineTransfer(context_, offset, &value, 1, GCM_LOCATION_CELL);
}

void Renderer::invalidateTextureCache()
{
	if (context_)
		rsxInvalidateTextureCache(context_, GCM_INVALIDATE_TEXTURE);
}

void Renderer::bindDepthTexture(u32 unit)
{
	if (!context_ || unit >= kTextureUnits)
		return;
	const u8 u = static_cast<u8>(unit);
	gcmTexture tex = {};
	tex.format = GCM_TEXTURE_FORMAT_A8R8G8B8 | GCM_TEXTURE_FORMAT_LIN;
	tex.mipmap = 1;
	tex.dimension = GCM_TEXTURE_DIMS_2D;
	tex.cubemap = GCM_FALSE;
	tex.remap = (GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_B_SHIFT) |
				(GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_G_SHIFT) |
				(GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_R_SHIFT) |
				(GCM_TEXTURE_REMAP_TYPE_REMAP << GCM_TEXTURE_REMAP_TYPE_A_SHIFT) |
				(GCM_TEXTURE_REMAP_COLOR_B << GCM_TEXTURE_REMAP_COLOR_B_SHIFT) |
				(GCM_TEXTURE_REMAP_COLOR_G << GCM_TEXTURE_REMAP_COLOR_G_SHIFT) |
				(GCM_TEXTURE_REMAP_COLOR_R << GCM_TEXTURE_REMAP_COLOR_R_SHIFT) |
				(GCM_TEXTURE_REMAP_COLOR_A << GCM_TEXTURE_REMAP_COLOR_A_SHIFT);
	tex.width = static_cast<u16>(width_);
	tex.height = static_cast<u16>(height_);
	tex.depth = 1;
	tex.location = GCM_LOCATION_RSX;
	tex.pitch = depthPitch_;
	tex.offset = depthOffset_;
	rsxLoadTexture(context_, u, &tex);
	rsxTextureControl(context_, u, GCM_TRUE, 0, 0, GCM_TEXTURE_MAX_ANISO_1);
	rsxTextureFilter(context_, u, 0, GCM_TEXTURE_NEAREST, GCM_TEXTURE_NEAREST, GCM_TEXTURE_CONVOLUTION_QUINCUNX);
	rsxTextureWrapMode(context_, u, GCM_TEXTURE_CLAMP_TO_EDGE, GCM_TEXTURE_CLAMP_TO_EDGE, GCM_TEXTURE_CLAMP_TO_EDGE,
					   GCM_TEXTURE_UNSIGNED_REMAP_NORMAL, GCM_TEXTURE_ZFUNC_LESS, 0);
	invalidateTextureBinding(unit);	// not a Texture: the next Texture::bind on this unit must load
}

void Renderer::setCullMode(CullMode mode)
{
	cullMode_ = mode;
	if (context_ && inFrame_)
		applyCullMode();
}

void Renderer::setScissor(u32 x, u32 y, u32 w, u32 h)
{
	if (context_ && inFrame_)
		rsxSetScissor(context_, static_cast<u16>(x), static_cast<u16>(y), static_cast<u16>(w), static_cast<u16>(h));
}

void Renderer::setZCull(bool depth, bool stencil)
{
	if (context_ && zcullBound_ && !depthOnly_)
		rsxSetZCullEnable(context_, depth ? GCM_TRUE : GCM_FALSE, stencil ? GCM_TRUE : GCM_FALSE);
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

	// Per-frame data of frame N - kFramesInFlight is about to be reused: the GPU must be done
	// with that frame.
	const u32 slot = static_cast<u32>(frameIndex_ % kFramesInFlight);
	if (frameIndex_ >= kFramesInFlight) {
		waitLabel(kLabelFrameDone, static_cast<u32>(frameIndex_ - kFramesInFlight + 1));
#ifdef NUCLEUS_PROFILE
		// The backend writes reports in order: that frame's timestamps have landed too.
		gpuEnds_[1] = gpuEnds_[0];
		gpuEnds_[0] = (gpuTimesSet_ & (1u << kGpuMarkFrameEnd)) ? gpuTimes_[kGpuMarkFrameEnd] : 0;
		gpuTimesSet_ = gpuMarksSet_[slot];
		for (u32 m = 0; m < kGpuMarks; ++m)
			if (gpuTimesSet_ & (1u << m))
				gpuTimes_[m] = gcmGetTimeStamp(kReportGpuMarks + slot * kGpuMarks + m);
#endif
	}
	gpuMarksSet_[slot] = 0;

	inFrame_ = true;
	frameStats_ = RenderStats();
	invalidateVertexBindings();
	invalidateTextureBindings();

	// The GPU waits until the back buffer has left the screen, then claims it. With a scene
	// target, not before the frame draws into it (setBackBufferTarget): the frame's first part
	// would otherwise wait for the next vblank, until the frame before is shown.
	backBufferClaimed_ = false;
	if (!sceneTarget_)
		claimBackBuffer();
	gpuMark(kGpuMarkFrameStart);

	depthOnly_ = false;	// the default state restores viewport, colour mask and Zcull
	viewportSet_ = false;
	setRenderTarget(backBuffer_);
	rsxSetCallCommand(context_, stateBufferOffset_);
	mrtCount_ = 1;	// the default state masks targets 1-3
	dither_ = true;	// ... and dithers
	sceneCovered_ = false;
	if (sceneTarget_)
		setMainTarget();
	applyCullMode();

	// Mesh and texture data is written by the PPU between frames; drop stale cache lines once
	// per frame.
	rsxInvalidateVertexCache(context_);
	rsxInvalidateTextureCache(context_, GCM_INVALIDATE_TEXTURE);

	rsxSetClearDepthStencil(context_, 0xffffff00);
	if (sceneTarget_) {
		rsxClearSurface(context_, GCM_CLEAR_S | GCM_CLEAR_Z);	// the scene target's owner clears it
	} else {
		rsxSetClearColor(context_, clearColor_);
		rsxClearSurface(context_, GCM_CLEAR_R | GCM_CLEAR_G | GCM_CLEAR_B | GCM_CLEAR_A |
								  GCM_CLEAR_S | GCM_CLEAR_Z);
	}
}

bool Renderer::splitFrame()
{
	if (!context_ || !inFrame_ || split_ || stalled_)
		return false;
	if (!sideBuffer_[0]) {
		for (u32 i = 0; i < kFramesInFlight; ++i) {
			sideBuffer_[i] = static_cast<u32 *>(allocHostMemory(kSideBufferSize, 128));
			if (!sideBuffer_[i] || rsxAddressToOffset(sideBuffer_[i], &sideOffset_[i]) != 0) {
				for (u32 *&side : sideBuffer_) {
					freeHostMemory(side);
					side = nullptr;
				}
				return false;
			}
		}
	}

	gpuMark(kGpuMarkSplit);
	// This side buffer was last recorded in frame N - kFramesInFlight, which has finished.
	u32 *side = sideBuffer_[frameIndex_ % kFramesInFlight];
	mainBegin_ = context_->begin;
	mainEnd_ = context_->end;
	mainCurrent_ = context_->current;
	mainCallback_ = context_->callback;
	context_->begin = side;
	context_->current = side;
	context_->end = side + kSideBufferSize / sizeof(u32) - kSideReserveWords;	// room for the return
	context_->callback = reinterpret_cast<gcmContextCallback>(static_cast<uintptr_t>(__get_opd32(sideBufferFull)));
	split_ = true;

	// The default state inline (the side buffer is called, and calls do not nest), the main
	// target, and nothing assumed about what the GPU ran before.
	for (u32 i = 0; i < stateWords_; ++i)
		side[i] = stateBuffer_[i];
	context_->current = side + stateWords_;
	depthOnly_ = false;
	viewportSet_ = false;
	dither_ = true;
	mrtCount_ = 1;
	setMainTarget();
	applyCullMode();
	invalidateVertexBindings();
	invalidateTextureBindings();
	rsxInvalidateVertexCache(context_);
	rsxInvalidateTextureCache(context_, GCM_INVALIDATE_TEXTURE);
	rsxSetClearDepthStencil(context_, 0xffffff00);
	rsxClearSurface(context_, GCM_CLEAR_S | GCM_CLEAR_Z);
	gpuMark(kGpuMarkResume);
	return true;
}

void Renderer::setSideWork(void (*submit)(void *), void *arg, f32 after)
{
	if (!submit)
		sideWork_ = nextSideWork_ = SideWork();
	else
		nextSideWork_ = { submit, arg, after };
}

void Renderer::runSideWork()
{
	const SideWork work = sideWork_;
	sideWork_ = SideWork();
	if (work.submit)
		work.submit(work.arg);
}

void Renderer::copyToBackBuffer(const Texture &picture)
{
	if (!context_ || !inFrame_ || !picture.inHostMemory() || picture.width() != width_ || picture.height() != height_)
		return;
	claimBackBuffer();
	// In strips the transfer takes.
	constexpr u32 kStrip = 1024;
	for (u32 x = 0; x < width_; x += kStrip)
		rsxSetTransferImage(context_, GCM_TRANSFER_MAIN_TO_LOCAL, colorOffset_[backBuffer_] + x * 4, colorPitch_, 0, 0,
							picture.offset() + x * 4, picture.pitch(), 0, 0, std::min(kStrip, width_ - x), height_, 4);
}

// The end of a part of the main command buffer: the system goes on in the next one, once the GPU has
// left it.
s32 Renderer::mainBufferFull([[maybe_unused]] gcmContextData *context, [[maybe_unused]] u32 count)
{
#ifdef NUCLEUS_PROFILE
	const u64 start = Clock::now();
	const s32 r = reinterpret_cast<s32 (*)(gcmContextData *, u32)>(g_bufferFull)(context, count);
	g_bufferTicks += Clock::now() - start;
	++g_bufferWaits;
	return r;
#else
	return -1;
#endif
}

// A side buffer is full: the command is dropped (counted, logged by endFrame).
s32 Renderer::sideBufferFull(gcmContextData *, u32)
{
	g_sideDropped = g_sideDropped + 1;
	return -1;
}

void Renderer::resumeMainBuffer()
{
	context_->begin = mainBegin_;
	context_->end = mainEnd_;
	context_->current = mainCurrent_;
	context_->callback = mainCallback_;
}

// The main command buffer calls the side buffer recorded last, if it has not yet, and queues
// that frame's flip.
void Renderer::callPendingSide()
{
	if (pendingSide_ < 0)
		return;
	runSideWork();	// the GPU will wait for it
	rsxSetCallCommand(context_, sideOffset_[pendingSide_]);
	pendingSide_ = -1;
	queueFlip(pendingBuffer_, pendingSeq_);
}

void Renderer::endFrame()
{
	if (!context_)
		return;

	claimBackBuffer();	// a frame that never drew into it is still flipped
	gpuMark(kGpuMarkFrameEnd);
	const u32 seq = static_cast<u32>(frameIndex_ + 1);
	if (split_) {
		// The second part ends. The main buffer runs the previous frame's, then (after the next
		// frame's first part) this one's; each followed by its flip, issued from the main buffer.
		context_->end += kSideReserveWords;
		rsxSetReturnCommand(context_);
		resumeMainBuffer();
		split_ = false;
		callPendingSide();
		sideWork_ = nextSideWork_;
		nextSideWork_ = SideWork();
		pendingSide_ = static_cast<s32>(frameIndex_ % kFramesInFlight);
		pendingBuffer_ = backBuffer_;
		pendingSeq_ = seq;
		if (g_sideDropped) {
			printf("nucleus: frame %llu: %u commands past the side buffer (%u KiB) dropped\n",
				   static_cast<unsigned long long>(frameIndex_), g_sideDropped, kSideBufferSize / 1024);
			g_sideDropped = 0;
		}
	} else {
		// The previous frame's second part first: frames reach the screen in order.
		callPendingSide();
		queueFlip(backBuffer_, seq);
	}
	rsxFlushBuffer(context_);

	backBuffer_ = (backBuffer_ + 1) % kFrameBufferCount;
	++frameIndex_;
	inFrame_ = false;
#ifdef NUCLEUS_PROFILE
	frameStats_.bufferWaitMs = static_cast<f32>(Clock::toSeconds(g_bufferTicks) * 1000.0);
	frameStats_.bufferWaits = g_bufferWaits;
	g_bufferTicks = 0;
	g_bufferWaits = 0;
#endif
	lastStats_ = frameStats_;
}

// Queues the flip of buffer, frame seq (frameIndex + 1): shown once everything before is rendered.
void Renderer::queueFlip(u32 buffer, u32 seq)
{
	// The queue is full only while several frames wait for vblanks.
	s32 qid;
	const u64 start = sysGetSystemTime();
	while ((qid = static_cast<s32>(gcmSetPrepareFlip(context_, static_cast<u8>(buffer)))) < 0) {
		if (waitTimedOut(start, kLabelPrepared, 0))
			return;
		usleep(100);
	}

	// Written by the GPU once everything before it is rendered: the vblank handler then flips.
	const u32 prepared = (seq & 0xffff) << 16 | buffer << 8 | (static_cast<u32>(qid) & 0xff);
	rsxSetWriteBackendLabel(context_, kLabelReady + seq % kFrameBufferCount, prepared);
	rsxSetWriteBackendLabel(context_, kLabelPrepared, prepared);
	rsxSetWriteBackendLabel(context_, kLabelFrameDone, seq);
	lastPreparedBuffer_ = buffer;
}

void Renderer::setPresentMode(PresentMode mode)
{
	presentMode_ = mode;
	gFlip.mode = mode;
}

PresentMode Renderer::presentMode() const
{
	return presentMode_;
}

s32 Renderer::acquireTile()
{
	for (u32 t = 0; t < kTileCount; ++t) {
		if (!(g_tilesInUse & (1u << t))) {
			g_tilesInUse |= 1u << t;
			return static_cast<s32>(t);
		}
	}
	return -1;
}

bool Renderer::bindTile(s32 tile, u32 offset, u32 size, u32 pitch, u8 bank, bool depth)
{
	if (tile < 0 || static_cast<u32>(tile) >= kTileCount)
		return false;
	const u8 index = static_cast<u8>(tile);
	TileTags &tags = g_tileTags[tile];
	tags = {};
	if (depth) {
		// The first gap between the other regions' tags that is large enough.
		const u32 count = size / GCM_TILE_ALIGN_OFFSET;
		u32 first = 0;
		for (u32 t = 0; t < kTileCount;) {
			const TileTags &other = g_tileTags[t];
			if (first < other.first + other.count && other.first < first + count) {
				first = other.first + other.count;
				t = 0;
			} else {
				++t;
			}
		}
		if (first + count <= kCompressionTags &&
			gcmSetTileInfo(index, GCM_LOCATION_RSX, offset, size, pitch, GCM_COMPMODE_Z32_SEPSTENCIL_REGULAR,
						   static_cast<u16>(first), bank) == 0) {
			tags = { first, count };
			if (gcmBindTile(index) == 0)
				return true;
			tags = {};
		}
	}
	return gcmSetTileInfo(index, GCM_LOCATION_RSX, offset, size, pitch, GCM_COMPMODE_DISABLED, 0, bank) == 0 &&
		   gcmBindTile(index) == 0;
}

void Renderer::releaseTile(s32 tile)
{
	if (tile > kDepthTile && static_cast<u32>(tile) < kTileCount) {
		g_tilesInUse &= ~(1u << tile);
		g_tileTags[tile] = {};
	}
}

void Renderer::gpuMark(u32 mark)
{
#ifdef NUCLEUS_PROFILE
	if (!context_ || !inFrame_ || mark >= kGpuMarks)
		return;
	const u32 slot = static_cast<u32>(frameIndex_ % kFramesInFlight);
	rsxSetTimeStamp(context_, kReportGpuMarks + slot * kGpuMarks + mark);
	gpuMarksSet_[slot] |= 1u << mark;
#else
	(void)mark;
#endif
}

f32 Renderer::gpuMs(u32 from, u32 to) const
{
	if (from >= kGpuMarks || to >= kGpuMarks || !(gpuTimesSet_ & (1u << from)) || !(gpuTimesSet_ & (1u << to)))
		return -1.0f;
	return static_cast<f32>(static_cast<s64>(gpuTimes_[to] - gpuTimes_[from])) * 1e-6f;
}

f32 Renderer::gpuWorkMs(u32 from, u32 to) const
{
	const f32 ms = gpuMs(from, to);
	const f32 wait = gpuBackBufferWaitMs();
	const bool within = ms >= 0.0f && wait >= 0.0f && gpuTimes_[kGpuMarkBackBufferWait] >= gpuTimes_[from] &&
						gpuTimes_[kGpuMarkBackBufferFree] <= gpuTimes_[to];
	return within ? ms - wait : ms;
}

f32 Renderer::gpuBackBufferWaitMs() const
{
	return gpuMs(kGpuMarkBackBufferWait, kGpuMarkBackBufferFree);
}

f32 Renderer::gpuFrameMs() const
{
	const f32 first = gpuWorkMs(kGpuMarkFrameStart, kGpuMarkSplit);
	const f32 second = gpuWorkMs(kGpuMarkResume, kGpuMarkFrameEnd);
	if (first >= 0.0f && second >= 0.0f)
		return first + second;
	return gpuWorkMs(kGpuMarkFrameStart, kGpuMarkFrameEnd);
}

// From the latest end of an earlier frame's work before this frame's start (a split frame's
// first part follows the second part of the frame two back, not of the one before).
f32 Renderer::gpuIdleMs() const
{
	if (!(gpuTimesSet_ & (1u << kGpuMarkFrameStart)))
		return -1.0f;
	const u64 start = gpuTimes_[kGpuMarkFrameStart];
	u64 end = 0;
	for (u64 e : gpuEnds_)
		if (e && e <= start && e > end)
			end = e;
	return end ? static_cast<f32>(start - end) * 1e-6f : -1.0f;
}

// Until the label reaches value (wrap-safe), polled.
void Renderer::waitLabel(u32 index, u32 value)
{
	const u64 start = sysGetSystemTime();
	while (static_cast<s32>(*label(index) - value) < 0 && !waitTimedOut(start, index, value))
		usleep(100);
}

// True once the GPU is taken for stalled: on a graphics exception, or kGpuTimeoutUs after start.
bool Renderer::waitTimedOut(u64 startUs, u32 index, u32 value)
{
	if (stalled_)
		return true;
	if (g_gfxExceptions == 0 && sysGetSystemTime() - startUs < kGpuTimeoutUs)
		return false;
	reportStall(index, value);
	stalled_ = true;
	return true;
}

void Renderer::labelDraw()
{
#ifdef NUCLEUS_DEBUG_RSX
	if (context_ && inFrame_)
		rsxSetWriteBackendLabel(context_, kLabelDraw,
								static_cast<u32>(frameIndex_ & 0xffff) << 16 | (frameStats_.drawCalls & 0xffff));
#endif
}

// Logs why the GPU is taken for stalled; with NUCLEUS_DEBUG_RSX also where it stopped. Kept
// short: after a GPU fault only about 2 KB of output reaches the console.
void Renderer::reportStall(u32 index, u32 value)
{
	if (g_gfxExceptions)
		printf("nucleus: GPU stalled in frame %llu: graphics exception 0x%x\n",
			   static_cast<unsigned long long>(frameIndex_), g_gfxExceptionValue);
	else
		printf("nucleus: GPU stalled in frame %llu: no progress for %u ms (label %u is 0x%x, waiting for 0x%x)\n",
			   static_cast<unsigned long long>(frameIndex_), kGpuTimeoutUs / 1000, index, *label(index), value);
#ifdef NUCLEUS_DEBUG_RSX
	// The draw label: frame and draw (Mesh::draw order within the frame) the GPU last finished.
	const u32 drawn = *label(kLabelDraw);
	printf("nucleus: last draw the GPU finished: frame %u draw %u (frame %u issued %u draws, frame %u %u)\n",
		   drawn >> 16, drawn & 0xffff, static_cast<u32>((frameIndex_ - 1) & 0xffff), lastStats_.drawCalls,
		   static_cast<u32>(frameIndex_ & 0xffff), frameStats_.drawCalls);
	// get is the next command the GPU fetches; it can be a few draws past the one that failed.
	gcmControlRegister *ctrl = gcmGetControlRegister();
	const u32 get = ctrl->get, put = ctrl->put;
	u32 hostOffset = 0;
	rsxAddressToOffset(hostBuffer_, &hostOffset);
	printf("nucleus: FIFO get 0x%08x put 0x%08x (command buffer 0x%08x, default state 0x%08x)\n", get, put,
		   hostOffset, stateBufferOffset_);
	constexpr u32 kWords = 64;	// before get
	if (get >= hostOffset + kWords * 4 && get + 32 <= hostOffset + commandBufferSize_ + kStateBufferSize) {
		const u32 *base = static_cast<const u32 *>(hostBuffer_);
		const u32 at = (get - hostOffset) / 4;
		for (u32 i = (at - kWords) & ~7u; i <= at; i += 8) {
			printf("nucleus:  %08x:", hostOffset + i * 4);
			for (u32 j = i; j < i + 8; ++j)
				printf(j == at ? " [%08x]" : " %08x", base[j]);
			printf("\n");
		}
	}
#endif
	fflush(stdout);
}

void Renderer::finish()
{
	if (!context_)
		return;
	if (!inFrame_)
		callPendingSide();
	waitIdle();
}

bool Renderer::readFrame([[maybe_unused]] u8 *out)
{
#ifdef NUCLEUS_PROFILE
	if (!context_ || inFrame_ || !out)
		return false;
	finish();
	// X8R8G8B8 words; through the tile region the CPU reads it linear.
	const u8 *base = static_cast<const u8 *>(colorRegion_) + (colorOffset_[lastPreparedBuffer_] - colorOffset_[0]);
	for (u32 y = 0; y < height_; ++y) {
		const u8 *src = base + y * colorPitch_;
		u8 *dst = out + y * width_ * 3;
		for (u32 x = 0; x < width_; ++x, src += 4, dst += 3) {
			dst[0] = src[1];
			dst[1] = src[2];
			dst[2] = src[3];
		}
	}
	return true;
#else
	return false;
#endif
}

void Renderer::waitIdle()
{
	rsxSetWriteBackendLabel(context_, kLabelWait, labelValue_);
	rsxSetWaitLabel(context_, kLabelWait, labelValue_);
	++labelValue_;

	rsxSetWriteBackendLabel(context_, kLabelWait, labelValue_);
	rsxFlushBuffer(context_);
	const u64 start = sysGetSystemTime();
	while (*label(kLabelWait) != labelValue_ && !waitTimedOut(start, kLabelWait, labelValue_))
		usleep(30);
	++labelValue_;
}

} // namespace nucleus
