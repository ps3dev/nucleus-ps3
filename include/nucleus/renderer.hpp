#ifndef NUCLEUS_RENDERER_HPP
#define NUCLEUS_RENDERER_HPP

#include <ppu-types.h>
#include <rsx/rsx.h>
#include <sys/heap.h>

#include <nucleus/color.hpp>
#include <nucleus/debug.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

enum class CullMode : u8 {
	None,
	Back,	// default: counter-clockwise triangles face the viewer
	Front,
};

// Counted only in NUCLEUS_DEBUG builds (nucleus/debug.hpp); 0 otherwise.
struct RenderStats {
	u32 drawCalls = 0;
	u32 triangles = 0;
	u32 vertexBinds = 0;	// draws that had to bind their vertex arrays (the rest reused them)
	u32 textureBinds = 0;	// texture binds that reached the GPU (the rest matched the unit)
	// NUCLEUS_DEBUG builds: time the PPU waited in the middle of the frame because the command
	// buffer was full (RendererConfig::commandBufferSize): the GPU had yet to read what was in it.
	f32 bufferWaitMs = 0.0f;
	u32 bufferWaits = 0;	// how often it had reached the end of a part of the buffer
};

// How finished frames reach the screen; the display always flips in vblank (no tearing).
enum class PresentMode : u8 {
	// Every frame is shown, in order, one per vblank at most: 60 fps on a 60 Hz display, the
	// CPU and GPU wait when they get ahead. For games.
	Fifo,
	// Each vblank shows the newest finished frame; frames finished in between are never shown.
	// The CPU and GPU run as fast as they can: for measuring frame cost, not for play (it wastes
	// work and the frame time varies).
	Latest,
};

struct RendererConfig {
	// Main memory mapped for RSX, laid out as
	//   [command buffer][state command buffer (64 KiB)][host heap: allocHostMemory()]
	// It comes out of the ~200 MB the PPU heap and everything else share. Multiple of 1 MiB.
	u32 hostBufferSize = 16 * 1024 * 1024;
	u32 commandBufferSize = 0x80000;		// 512 KiB command buffer
	PresentMode presentMode = PresentMode::Fifo;
};

// Owns the RSX context, the colour surfaces and the depth buffer (tiled, depth compressed,
// with Zcull), and the flip scheduling.
//
// Flipping: endFrame() queues the frame's flip (gcmSetPrepareFlip) and has the GPU write a
// label once the frame is rendered; a vblank handler flips to the next rendered frame
// (gcmSetFlipImmediate; which one depends on the PresentMode) and the flip handler releases
// the buffers that left the screen. Before rendering into a buffer the GPU waits until it is
// released, so the CPU never waits for a flip directly: it waits in beginFrame() when it gets
// kFramesInFlight frames ahead of the GPU, which in Fifo mode holds both to the display rate.
//
// Two-phase lifetime: construct, then init(); shutdown() (or the destructor) releases.
// There is one RSX: create a single Renderer per process.
class Renderer {
public:
	static constexpr u32 kFrameBufferCount = 3;
	// Frames the CPU may build ahead of the GPU. When frame N begins, the GPU has finished frame
	// N - kFramesInFlight, so per-frame data indexed frameIndex() % kFramesInFlight is free again.
	// Three: a split frame's second part (splitFrame) ends the GPU's queue, and with two the CPU
	// only began frame N + 2 then, leaving the GPU without work while it was built (measured:
	// 2 ms a frame in camera_demo's close view, DeferredSpu).
	static constexpr u32 kFramesInFlight = 3;
	static constexpr u32 kTextureUnits = 16;	// fragment texture units
	// Tile regions (RSX has 15) for surfaces besides the frame's: acquireTile() returns a free
	// one, or -1; releaseTile() gives it back (unbinding it is the caller's job).
	static s32 acquireTile();
	static void releaseTile(s32 tile);

	Renderer() = default;
	~Renderer();

	Renderer(const Renderer &) = delete;
	Renderer &operator=(const Renderer &) = delete;

	Result init(const RendererConfig &config = RendererConfig());
	void shutdown();

	// Waits until the GPU has finished frame frameIndex() - kFramesInFlight, binds the back
	// buffer, applies the default state, clears colour + depth.
	void beginFrame();
	// Queues the flip of the frame; shown at the first vblank after the GPU has rendered it.
	void endFrame();
	// Splits the frame being built, for overlapping the GPU with work it waits for (Scene's
	// deferred lighting on the SPUs): what was recorded so far runs at once, the rest of the
	// frame (up to its flip) runs after the next frame's first part. The GPU then works on frame
	// N + 1 while the SPUs work for frame N; frame N reaches the screen a frame later. The
	// second part records into a side command buffer (host memory, kSideBufferSize, allocated at
	// the first split; it holds one frame's rest: commands past it are dropped and logged). It
	// starts with the default state and the main target (setMainTarget), with depth cleared:
	// the next frame's first part draws into the depth buffer before it runs. False, and
	// nothing changes, outside a frame, when already split or without host memory for the side
	// buffers.
	bool splitFrame();
	bool frameSplit() const { return split_; }
	static constexpr u32 kSideBufferSize = 1024 * 1024;
	// Waits until the GPU has executed every command sent so far (a split frame's second part
	// included), e.g. before freeing meshes or textures it may still read. Application calls it
	// before onShutdown.
	void finish();
	// Debug builds (make DEBUG=1): waits like finish(), then copies the last frame queued for
	// display into out, width() x height() rows of 3 bytes (R, G, B). Outside a frame. False
	// in release builds or when there is no frame yet.
	bool readFrame(u8 *out);
	// GPU faults: on a graphics exception, or when a wait for the GPU runs past kGpuTimeoutUs,
	// the renderer logs it, takes the GPU for stalled and stops waiting for it; the application
	// then quits. Built with NUCLEUS_DEBUG_RSX (make DEBUG_RSX=1), the GPU also writes a label
	// after every draw, and the log adds the last draw it finished and the commands it stopped
	// at (FIFO offsets and words, to decode against the NV4097 methods).
	bool stalled() const { return stalled_; }
	static constexpr u32 kGpuTimeoutUs = 3000000;
	// Mesh::draw calls it after each draw: with NUCLEUS_DEBUG_RSX, the draw label (see above).
	void labelDraw();

	// RSX-visible main memory (GCM_LOCATION_CELL, offsets from rsxAddressToOffset), for data the
	// PPU rewrites often, such as per-frame vertices. nullptr when full or not initialized.
	void *allocHostMemory(u32 size, u32 alignment = 128);
	void freeHostMemory(void *ptr);

	// Labels for synchronizing the GPU with the PPU or the SPUs: 32-bit words the GPU writes and
	// waits for, at labelAddress(). Indices kUserLabelFirst to kUserLabelFirst + kUserLabelCount
	// - 1 are free for the application. SPUs reach them by DMA.
	static constexpr u32 kUserLabelFirst = 192;
	static constexpr u32 kUserLabelCount = 32;
	// Indices kEngineLabelFirst to kEngineLabelFirst + kEngineLabelCount - 1: the engine's own
	// (Scene's deferred lighting on the SPUs).
	static constexpr u32 kEngineLabelFirst = 160;
	static constexpr u32 kEngineLabelCount = 32;
	volatile u32 *labelAddress(u32 index) const;
	// Inside a frame: the GPU writes value to the label once everything before has been rendered
	// (and the textures read).
	void gpuWriteLabel(u32 index, u32 value);
	// Inside a frame: the GPU waits until the label holds value (exactly), then goes on. A label
	// never written stalls the GPU: the renderer reports it after kGpuTimeoutUs.
	void gpuWaitLabel(u32 index, u32 value);
	// Inside a frame: the GPU writes value to the 32-bit word at word (in host memory, from
	// allocHostMemory, 4-byte aligned) when its command processor gets there. It does not wait
	// for the drawing before it to finish.
	void gpuWriteHostWord(volatile u32 *word, u32 value);

	void setClearColor(f32 r, f32 g, f32 b, f32 a = 1.0f);
	void setClearColor(const Color &c) { clearColor_ = c.toARGB32(); }
	u32 clearColor() const { return clearColor_; }	// 0xAARRGGBB

	// Takes effect at the next vblank.
	void setPresentMode(PresentMode mode);
	PresentMode presentMode() const;

	// Applied by beginFrame() and immediately when called inside a frame.
	void setCullMode(CullMode mode);
	CullMode cullMode() const { return cullMode_; }

	// Limits drawing to a rectangle of the frame (pixels, origin top left), inside a frame.
	// beginFrame() resets it to the whole frame, as does resetScissor().
	void setScissor(u32 x, u32 y, u32 w, u32 h);
	void resetScissor() { setScissor(0, 0, width_, height_); }
	// Zcull of the frame's depth buffer (when it has one), depth on and stencil off by default.
	// Depth off for draws whose fragments must reach the stencil test even when they fail the
	// depth test (z-fail); stencil on to drop whole tiles that fail the stencil cull function
	// (rsxSetSCullControl) before they are shaded.
	void setZCull(bool depth, bool stencil = false);

	// Render targets, inside a frame. setRenderTarget draws into a texture made with
	// Texture::createRenderTarget (of the frame's size), or a host memory texture of that size
	// (Texture::createInHostMemory, pitch a multiple of 64), keeping the frame's depth buffer;
	// setBackBufferTarget() returns to the frame. Before sampling a target drawn this frame,
	// call invalidateTextureCache(). A target smaller than the frame (both sizes at most the
	// frame's) is drawn at its own size: the viewport and scissor cover it until the next target
	// change, and the depth buffer's top left corner goes with it (draw with the depth test
	// off).
	void setRenderTarget(const class Texture &target);
	// Several targets at once (MRT, count 1 to kMaxRenderTargets): fragment program output
	// COLORi goes to targets[i], all of one format. The RSX faults on the first draw unless the
	// fragment program declares registers up to R(count) (it exports targets 1-3 from R2-R4; a
	// program writing fewer outputs than count: rsx-cgc -regcount count + 1), and unless the
	// alpha test is off.
	static constexpr u32 kMaxRenderTargets = 4;
	void setRenderTargets(const class Texture *const *targets, u32 count);
	void setBackBufferTarget();
	// Scene target (post-processing, PostProcess): a render target of the frame's size
	// (Texture::createRenderTarget, Argb8 or Half4) that takes the frame's drawing in place of the
	// back buffer. While one is set, beginFrame() and a split frame's second part bind it and
	// clear only depth and stencil: its owner clears it (a Half4 target cannot be cleared with
	// the clear command) and resolves it into the back buffer (setBackBufferTarget()) before
	// endFrame(), or the screen shows whatever the back buffer held. The GPU waits for the back
	// buffer to leave the screen only there, so the frame's drawing before it overlaps the
	// frame shown. nullptr: none. Outside a frame. Dithering follows the target: off on a Half4 target (it does not apply), on
	// otherwise.
	void setSceneTarget(const class Texture *target);
	const class Texture *sceneTarget() const { return sceneTarget_; }
	// The frame's main target: the scene target when one is set, else the back buffer. What
	// draws into other targets (G-buffer, shadow maps) returns here.
	void setMainTarget();
	// Whoever fills every pixel of the scene target this frame (Scene: its background where
	// nothing was drawn) says so; its owner then need not clear it. Reset by beginFrame().
	void setSceneTargetCovered() { sceneCovered_ = true; }
	bool sceneTargetCovered() const { return sceneCovered_; }
	// Whether the current colour target holds half floats (the alpha test's reference is then
	// a half float too).
	bool floatTarget() const { return floatTarget_; }
	// Draws depth only, into a Depth24 render target of any size (a shadow map): no colour is
	// written, the viewport and scissor cover the target, Zcull is off. Any other target, or
	// setBackBufferTarget(), returns to the frame's size and depth buffer.
	void setDepthTarget(const class Texture &depth);
	// Draws only into the rectangle x, y, width x height of the current target (pixels, from the
	// top left), e.g. one tile of a shadow map atlas. Until the next target change, which
	// restores the target's whole area.
	void setViewport(u32 x, u32 y, u32 width, u32 height);
	// Clears the colour of the current targets (all of them) to argb (0xAARRGGBB).
	void clearTarget(u32 argb);
	// Clears the current depth target (or the frame's depth buffer) to the far plane.
	void clearDepth();
	void invalidateTextureCache();
	// Binds the frame's depth buffer (Z24S8) to a fragment texture unit as an A8R8G8B8 texture,
	// nearest, clamped: a = depth bits 23-16, r = 15-8, g = 7-0, b = stencil. Depth (0..1) =
	// dot(float3(a, r, g), float3(65536, 256, 1) * 255 / 16777215). Read it only while nothing
	// writes depth.
	void bindDepthTexture(u32 unit);

	// GPU timing. gpuMark(m) has the GPU record the time it reaches this point of the frame
	// (a report timestamp, ns). gpuMs(from, to) is the time between two marks in the newest frame
	// the GPU has finished (kFramesInFlight frames old), negative when either mark was not set in
	// it. Marks kGpuMarkFrameStart and kGpuMarkFrameEnd are set by the renderer around the frame's
	// work (after waiting for the back buffer, before the flip); a split frame (splitFrame) also
	// gets kGpuMarkSplit at the end of its first part and kGpuMarkResume at the start of its
	// second. Marks 1-6 and 10-15 are free to use (Scene uses 1-6, 10, 11, 14 and 15, PostProcess
	// 12 and 13). Between marks of the two parts of a split frame lies the next frame's first part.
	// gpuFrameMs() is the frame's own work, split or not; gpuIdleMs() the time the GPU had
	// nothing to do before it began (from the end of the work before: waiting for the back
	// buffer to leave the screen, or for commands).
	// NUCLEUS_DEBUG builds only: otherwise gpuMark does nothing and gpuMs returns -1.
	static constexpr u32 kGpuMarks = 16;
	static constexpr u32 kGpuMarkFrameStart = 0;
	static constexpr u32 kGpuMarkSplit = 7;
	static constexpr u32 kGpuMarkResume = 8;
	static constexpr u32 kGpuMarkFrameEnd = 9;
	void gpuMark(u32 mark);
	f32 gpuMs(u32 from, u32 to) const;
	f32 gpuFrameMs() const;
	f32 gpuIdleMs() const;

	// Counters for the frame being built (reset by beginFrame) and the last completed frame.
	void addDraw([[maybe_unused]] u32 triangles) { NUCLEUS_STAT(++frameStats_.drawCalls; frameStats_.triangles += triangles); }

	// Vertex arrays bound by the last Mesh::draw, as the RSX offset of the vertex data (the
	// vertex format is fixed, so the offset identifies the bindings). Mesh::draw skips binding
	// when it matches. Code that binds vertex arrays itself calls invalidateVertexBindings();
	// beginFrame() does too.
	bool vertexBindingsMatch(u32 vertexOffset) const { return boundVertexOffset_ == vertexOffset; }
	void setVertexBindings(u32 vertexOffset)
	{
		boundVertexOffset_ = vertexOffset;
		NUCLEUS_STAT(++frameStats_.vertexBinds);
	}
	void invalidateVertexBindings() { boundVertexOffset_ = kNoBinding; }

	// Texture bound to each fragment unit by Texture::bind, as a key of texture and sampler.
	// Code that loads a texture unit itself calls invalidateTextureBinding(unit); beginFrame()
	// clears them all (and invalidates the GPU texture cache, so texels written between frames
	// are seen).
	bool textureBindingMatches(u32 unit, u64 key) const { return unit < kTextureUnits && boundTexture_[unit] == key; }
	void setTextureBinding(u32 unit, u64 key)
	{
		if (unit < kTextureUnits) {
			boundTexture_[unit] = key;
			NUCLEUS_STAT(++frameStats_.textureBinds);
		}
	}
	void invalidateTextureBinding(u32 unit) { if (unit < kTextureUnits) boundTexture_[unit] = 0; }
	void invalidateTextureBindings() { for (u64 &k : boundTexture_) k = 0; }
	const RenderStats &frameStats() const { return frameStats_; }
	const RenderStats &lastFrameStats() const { return lastStats_; }

	bool initialized() const { return context_ != nullptr; }
	u32 width() const { return width_; }
	u32 height() const { return height_; }
	// Bytes per row of the frame's colour and depth surfaces; render targets use the same.
	u32 surfacePitch() const { return colorPitch_; }
	f32 aspectRatio() const { return aspect_; }
	gcmContextData *context() const { return context_; }
	// Number of frames ended so far; per-frame data indexes by it (N % kFramesInFlight).
	u64 frameIndex() const { return frameIndex_; }

private:
	Result initVideo();
	Result allocSurfaces();
	void releaseSurfaces();
	void recordDefaultState();
	void initFlip();
	void setRenderTarget(u32 index);
	// locations: GCM_LOCATION_RSX or _CELL per target; nullptr: all in RSX local memory.
	// width x height: 0 for the frame's size.
	void setSurface(const u32 *colorOffsets, const u32 *colorPitches, const u8 *locations, u32 count,
					u8 colorFormat, u32 width = 0, u32 height = 0);
	void applyCullMode();
	void waitLabel(u32 index, u32 value);
	void waitIdle();
	bool waitTimedOut(u64 startUs, u32 index, u32 value);
	void reportStall(u32 index, u32 value);
	static void vblankHandler(u32 head);
	static void flipHandler(u32 head);
	static s32 mainBufferFull(gcmContextData *context, u32 count);
	static s32 sideBufferFull(gcmContextData *context, u32 count);
	void resumeMainBuffer();
	void callPendingSide();
	void queueFlip(u32 buffer, u32 seq);

	gcmContextData *context_ = nullptr;
	void *hostBuffer_ = nullptr;
	u32 *stateBuffer_ = nullptr;		// default state, called by every beginFrame()
	u32 stateBufferOffset_ = 0;
	u32 stateWords_ = 0;				// its commands, without the return
	// splitFrame(): the side buffers (by frameIndex % kFramesInFlight), the one recorded but not
	// yet called (-1: none), and the main command buffer's context while recording into one.
	u32 *sideBuffer_[kFramesInFlight] = {};
	u32 sideOffset_[kFramesInFlight] = {};
	s32 pendingSide_ = -1;
	u32 pendingBuffer_ = 0;				// its frame's back buffer and seq (frameIndex + 1)
	u32 pendingSeq_ = 0;
	bool split_ = false;
	u32 *mainBegin_ = nullptr;
	u32 *mainEnd_ = nullptr;
	u32 *mainCurrent_ = nullptr;
	gcmContextCallback mainCallback_ = nullptr;
	heap_cntrl hostHeap_ = {};
	bool hostHeapReady_ = false;

	u32 width_ = 0;
	u32 height_ = 0;
	f32 aspect_ = 16.0f / 9.0f;

	u32 colorPitch_ = 0;
	void *colorRegion_ = nullptr;		// all colour buffers, one tile region
	u32 colorOffset_[kFrameBufferCount] = {};

	u32 depthPitch_ = 0;
	void *depthRegion_ = nullptr;
	u32 depthOffset_ = 0;
	bool colorTiled_ = false;
	bool depthTiled_ = false;
	bool zcullBound_ = false;

	u32 backBuffer_ = 0;
	u32 lastPreparedBuffer_ = 0;
	u16 gpuMarksSet_[kFramesInFlight] = {};	// per frame slot: bit m = gpuMark(m) was called
	u16 gpuTimesSet_ = 0;					// gpuTimes_: marks of the newest finished frame
	u64 gpuTimes_[kGpuMarks] = {};
	u64 gpuEnds_[2] = {};	// kGpuMarkFrameEnd of the two frames before gpuTimes_' (0: not set)
	u64 frameIndex_ = 0;
	u32 clearColor_ = 0xff000000;	// A8R8G8B8
	CullMode cullMode_ = CullMode::Back;
	PresentMode presentMode_ = PresentMode::Fifo;
	bool inFrame_ = false;
	bool stalled_ = false;
	u32 mrtCount_ = 1;	// targets of the current surface (their colour mask is set)
	bool depthOnly_ = false;	// setDepthTarget: colour masked, Zcull off
	bool dither_ = true;		// dithering on (the default state's); off on float targets
	bool floatTarget_ = false;	// the colour target holds half floats
	const class Texture *sceneTarget_ = nullptr;
	bool sceneCovered_ = false;
	bool backBufferClaimed_ = false;	// this frame's GPU has waited for its back buffer
	void claimBackBuffer();
	bool viewportSet_ = false;	// setViewport since the last target change (or the frame's start)
	u32 commandBufferSize_ = 0;
	RenderStats frameStats_;
	RenderStats lastStats_;
	u32 labelValue_ = 1;
	static constexpr u32 kNoBinding = ~0u;
	u32 boundVertexOffset_ = kNoBinding;
	u64 boundTexture_[kTextureUnits] = {};	// 0: unknown (texture ids start at 1)
};

} // namespace nucleus

#endif
