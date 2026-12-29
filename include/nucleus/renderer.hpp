/*! \file nucleus/renderer.hpp
\brief The RSX: frames, targets, state and GPU synchronization.
*/

#ifndef NUCLEUS_RENDERER_HPP
#define NUCLEUS_RENDERER_HPP

#include <ppu-types.h>
#include <rsx/rsx.h>
#include <sys/heap.h>

#include <nucleus/color.hpp>
#include <nucleus/profile.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

/*! \brief Which triangles are not drawn; counter-clockwise ones face the viewer. */
enum class CullMode : u8 {
	None,	/*!< \brief Draws every triangle. */
	Back,	/*!< \brief Drops the ones that face away (the default). */
	Front,	/*!< \brief Drops the ones that face the viewer. */
};

/*! \brief What a frame drew.

Counted only in NUCLEUS_PROFILE builds (profile.hpp); 0 otherwise.
*/
struct RenderStats {
	u32 drawCalls = 0;		/*!< \brief Draws. */
	u32 triangles = 0;		/*!< \brief Triangles in them. */
	u32 vertexBinds = 0;	/*!< \brief Draws that had to bind their vertex arrays (the rest reused them). */
	u32 textureBinds = 0;	/*!< \brief Texture binds that reached the GPU (the rest matched the unit). */

	/*! \brief Time the PPU waited in the middle of the frame because the command buffer was full.

	The GPU had yet to read what was in it (RendererConfig::commandBufferSize).
	*/
	f32 bufferWaitMs = 0.0f;
	u32 bufferWaits = 0;	/*!< \brief How often it had reached the end of a part of the buffer. */
};

/*! \brief How finished frames reach the screen; the display always flips in vblank (no tearing). */
enum class PresentMode : u8 {
	/*! \brief Every frame is shown, in order, one per vblank at most. For games.

	60 fps on a 60 Hz display; the CPU and GPU wait when they get ahead.
	*/
	Fifo,

	/*! \brief Each vblank shows the newest finished frame; frames finished in between are never
	shown.

	The CPU and GPU run as fast as they can: for measuring frame cost, not for play (it wastes work
	and the frame time varies).
	*/
	Latest,
};

/*! \brief What Renderer::init allocates and how frames are shown. */
struct RendererConfig {
	/*! \brief Main memory mapped for the RSX, a multiple of 1 MiB.

	Laid out as command buffer, state command buffer (64 KiB) and host heap
	(Renderer::allocHostMemory). It comes out of the about 200 MB the PPU heap and everything else
	share.
	*/
	u32 hostBufferSize = 16 * 1024 * 1024;
	u32 commandBufferSize = 0x80000;				/*!< \brief The command buffer's size, 512 KiB by default. */
	PresentMode presentMode = PresentMode::Fifo;	/*!< \brief How finished frames reach the screen. */
};

/*! \brief Owns the RSX context, the colour surfaces and the depth buffer, and schedules the flips.

The depth buffer is tiled and depth compressed, with Zcull.

Flipping: endFrame() queues the frame's flip (gcmSetPrepareFlip) and has the GPU write a label once
the frame is rendered; a vblank handler flips to the next rendered frame (gcmSetFlipImmediate; which
one depends on the PresentMode) and the flip handler releases the buffers that left the screen.
Before rendering into a buffer the GPU waits until it is released, so the CPU never waits for a flip
directly: it waits in beginFrame() when it gets kFramesInFlight frames ahead of the GPU, which in
Fifo mode holds both to the display rate.

Two-phase lifetime: construct, then init(); shutdown() (or the destructor) releases. There is one
RSX: create a single Renderer per process. Application has one (Application::renderer()).
*/
class Renderer {
public:
	static constexpr u32 kFrameBufferCount = 3;	/*!< \brief Colour buffers the frames are drawn into in turn. */

	/*! \brief Frames the CPU may build ahead of the GPU.

	When frame N begins, the GPU has finished frame N - kFramesInFlight, so per-frame data indexed
	frameIndex() % kFramesInFlight is free again. Three: a split frame's second part (splitFrame())
	ends the GPU's queue, and with two the CPU only began frame N + 2 then, leaving the GPU without
	work while it was built (measured: 2 ms a frame in camera_demo's close view, DeferredSpu).
	*/
	static constexpr u32 kFramesInFlight = 3;
	static constexpr u32 kTextureUnits = 16;	/*!< \brief Fragment texture units. */

	/*! \brief Takes a tile region for a surface besides the frame's (the RSX has 15).

	\return A free region's index, or -1. Binding it is the caller's job.
	*/
	static s32 acquireTile();

	/*! \brief Sets up and binds a tile region that acquireTile() returned.

	\param tile The region.
	\param offset Where the surface starts in RSX memory: on a 64 KiB boundary.
	\param size Its size: whole 64 KiB blocks.
	\param pitch Its pitch, one that the tile unit supports.
	\param bank Its memory bank, 0 to 3.
	\param depth Whether it is a depth buffer. The RSX then keeps it compressed as long as its
	compression memory lasts, which saves much of the memory traffic of clearing, drawing and
	reading it. The CPU still reads plain depths (slowly).
	\return Whether the region is bound.
	*/
	static bool bindTile(s32 tile, u32 offset, u32 size, u32 pitch, u8 bank, bool depth);

	/*! \brief Gives a tile region back; unbinding it is the caller's job.

	\param tile What acquireTile() returned.
	*/
	static void releaseTile(s32 tile);

	/*! \brief Creates an empty object. */
	Renderer() = default;
	/*! \brief Releases everything, as shutdown(). */
	~Renderer();

	Renderer(const Renderer &) = delete;			/*!< \brief Not copyable. */
	Renderer &operator=(const Renderer &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Sets up the RSX, the video mode and the surfaces.

	\param config Memory sizes and the present mode.
	\return Result::Ok, ErrAlreadyInitialized, ErrInvalidArgument, ErrHostAlloc, ErrRsxInit,
	ErrNoResolution, ErrVideoConfigure or ErrRsxAlloc.
	*/
	Result init(const RendererConfig &config = RendererConfig());

	/*! \brief Waits for the GPU and releases everything. */
	void shutdown();

	/*! \brief Starts a frame.

	Waits until the GPU has finished frame frameIndex() - kFramesInFlight, binds the back buffer (or
	the scene target), applies the default state, and clears colour and depth.
	*/
	void beginFrame();

	/*! \brief Queues the flip of the frame; it is shown at the first vblank after the GPU has
	rendered it.
	*/
	void endFrame();

	/*! \brief Splits the frame being built, for overlapping the GPU with work it waits for (Scene's
	deferred lighting on the SPUs).

	What was recorded so far runs at once, the rest of the frame (up to its flip) runs after the
	next frame's first part. The GPU then works on frame N + 1 while the SPUs work for frame N;
	frame N reaches the screen a frame later.

	The second part records into a side command buffer (host memory, kSideBufferSize, allocated at
	the first split; it holds one frame's rest: commands past it are dropped and logged). It starts
	with the default state and the main target (setMainTarget()), with depth cleared: the next
	frame's first part draws into the depth buffer before it runs.

	\return False, and nothing changes, outside a frame, when already split or without host memory
	for the side buffers.
	*/
	bool splitFrame();

	/*! \brief Library-internal: has SPU jobs that a split frame's second part waits for submitted
	in the next frame, among the Scene's.

	The GPU runs that part after the next frame's first one, when the SPUs already light the next
	frame: queued behind those jobs, or before them, it would wait. Without such jobs in the next
	frame they are submitted when it ends, or in finish().

	\param submit Submits them, with arg; nullptr takes the last call back.
	\param arg For submit.
	\param after The share of the Scene's jobs that goes before them, 0 to 1.
	*/
	void setSideWork(void (*submit)(void *), void *arg, f32 after);
	/*! \brief Library-internal: whether the frame before left such jobs, not submitted yet. */
	bool hasSideWork() const { return sideWork_.submit != nullptr; }
	/*! \brief Library-internal: the share of the Scene's jobs before them. */
	f32 sideWorkAfter() const { return sideWork_.after; }
	/*! \brief Library-internal: submits them, if any. */
	void runSideWork();

	/*! \brief Library-internal: copies a picture of the screen's size from main memory (Argb8) into
	the back buffer, which it claims.

	\param picture The picture (Texture::createInHostMemory()).
	*/
	void copyToBackBuffer(const class Texture &picture);

	/*! \brief Returns whether the frame being built was split. */
	bool frameSplit() const { return split_; }
	/*! \brief Bytes of a side command buffer (splitFrame()). */
	static constexpr u32 kSideBufferSize = 1024 * 1024;

	/*! \brief Waits until the GPU has executed every command sent so far (a split frame's second
	part included).

	Call it e.g. before freeing meshes or textures it may still read. Application calls it before
	Application::onShutdown.
	*/
	void finish();

	/*! \brief Waits like finish(), then copies the last frame queued for display. Call it outside a
	frame.

	\param out Receives width() x height() pixels of 3 bytes (R, G, B), row by row.
	\return False in builds without NUCLEUS_PROFILE, or when there is no frame yet.
	*/
	bool readFrame(u8 *out);

	/*! \brief Returns whether the GPU is taken for stalled.

	On a graphics exception, or when a wait for the GPU runs past kGpuTimeoutUs, the renderer logs
	it and stops waiting for the GPU; the application then quits. Built with NUCLEUS_DEBUG_RSX
	(<tt>make DEBUG_RSX=1</tt>), the GPU also writes a label after every draw, and the log adds the
	last draw it finished and the commands it stopped at (FIFO offsets and words, to decode against
	the NV4097 methods).
	*/
	bool stalled() const { return stalled_; }

	/*! \brief Microseconds a wait for the GPU may take before it counts as stalled. */
	static constexpr u32 kGpuTimeoutUs = 3000000;

	/*! \brief Mesh::draw calls it after each draw: writes the draw label in NUCLEUS_DEBUG_RSX
	builds (see stalled()).
	*/
	void labelDraw();

	/*! \brief Allocates RSX-visible main memory, for data the PPU rewrites often, such as per-frame
	vertices.

	Its location is GCM_LOCATION_CELL; rsxAddressToOffset gives its offsets.

	\param size Bytes.
	\param alignment The address's alignment in bytes.
	\return The memory; nullptr when full or not initialized.
	*/
	void *allocHostMemory(u32 size, u32 alignment = 128);

	/*! \brief Frees memory of allocHostMemory(). The GPU must no longer read it.

	\param ptr The memory.
	*/
	void freeHostMemory(void *ptr);

	/*! \brief The first label free for the application (see labelAddress()). */
	static constexpr u32 kUserLabelFirst = 192;
	static constexpr u32 kUserLabelCount = 32;	/*!< \brief How many labels are free for the application. */

	/*! \brief The first of the engine's own labels (Scene's deferred lighting on the SPUs,
	particles).
	*/
	static constexpr u32 kEngineLabelFirst = 160;
	static constexpr u32 kEngineLabelCount = 32;	/*!< \brief How many labels are the engine's. */

	/*! \brief A label for synchronizing the GPU with the PPU or the SPUs: a 32-bit word the GPU
	writes and waits for.

	SPUs reach it by DMA.

	\param index Which one: kUserLabelFirst to kUserLabelFirst + kUserLabelCount - 1 are free for
	the application.
	\return Its address.
	*/
	volatile u32 *labelAddress(u32 index) const;

	/*! \brief Has the GPU write a label once everything before has been rendered (and the textures
	read). Inside a frame.

	\param index The label.
	\param value What it writes.
	*/
	void gpuWriteLabel(u32 index, u32 value);

	/*! \brief Has the GPU wait until a label holds a value (exactly). Inside a frame.

	A label never written stalls the GPU: the renderer reports it after kGpuTimeoutUs.

	\param index The label.
	\param value What it waits for.
	*/
	void gpuWaitLabel(u32 index, u32 value);

	/*! \brief Has the GPU write a word in main memory when its command processor gets there. Inside
	a frame.

	It does not wait for the drawing before it to finish.

	\param word The word, in memory of allocHostMemory(), 4-byte aligned.
	\param value What it writes.
	*/
	void gpuWriteHostWord(volatile u32 *word, u32 value);

	/*! \brief Sets the colour beginFrame() clears to.

	\param r Red, 0 to 1.
	\param g Green, 0 to 1.
	\param b Blue, 0 to 1.
	\param a Alpha, 0 to 1.
	*/
	void setClearColor(f32 r, f32 g, f32 b, f32 a = 1.0f);

	/*! \brief Sets the colour beginFrame() clears to.

	\param c The colour, clamped to [0, 1].
	*/
	void setClearColor(const Color &c) { clearColor_ = c.toARGB32(); }

	/*! \brief Returns the clear colour as 0xAARRGGBB. */
	u32 clearColor() const { return clearColor_; }

	/*! \brief Changes how finished frames reach the screen, from the next vblank on.

	\param mode The mode.
	*/
	void setPresentMode(PresentMode mode);

	/*! \brief Returns how finished frames reach the screen. */
	PresentMode presentMode() const;

	/*! \brief Sets which triangles are not drawn.

	Applied by beginFrame(), and immediately when called inside a frame.

	\param mode The mode.
	*/
	void setCullMode(CullMode mode);

	/*! \brief Returns which triangles are not drawn. */
	CullMode cullMode() const { return cullMode_; }

	/*! \brief Limits drawing to a rectangle of the frame. Inside a frame.

	beginFrame() resets it to the whole frame, as does resetScissor().

	\param x The left edge in pixels.
	\param y The top edge in pixels.
	\param w The width in pixels.
	\param h The height in pixels.
	*/
	void setScissor(u32 x, u32 y, u32 w, u32 h);

	/*! \brief Allows drawing in the whole frame again. */
	void resetScissor() { setScissor(0, 0, width_, height_); }

	/*! \brief Sets Zcull of the frame's depth buffer (when it has one).

	\param depth On by default. Off for draws whose fragments must reach the stencil test even when
	they fail the depth test (z-fail).
	\param stencil Off by default. On to drop whole tiles that fail the stencil cull function
	(rsxSetSCullControl) before they are shaded.
	*/
	void setZCull(bool depth, bool stencil = false);

	/*! \brief Draws into a texture, keeping the frame's depth buffer. Inside a frame.

	setBackBufferTarget() returns to the frame. Before sampling a target drawn in this frame, call
	invalidateTextureCache().

	A target smaller than the frame (both sizes at most the frame's) is drawn at its own size: the
	viewport and scissor cover it until the next target change, and the depth buffer's top left
	corner goes with it (draw with the depth test off).

	\param target A texture made with Texture::createRenderTarget, or a host memory texture of the
	frame's size (Texture::createInHostMemory, pitch a multiple of 64).
	*/
	void setRenderTarget(const class Texture &target);
	static constexpr u32 kMaxRenderTargets = 4;	/*!< \brief Targets setRenderTargets() takes at most. */

	/*! \brief Draws into several targets at once (MRT). Inside a frame.

	\note The RSX faults on the first draw unless the fragment program declares registers up to
	R(count) (it exports targets 1-3 from R2-R4; a program writing fewer outputs than count: rsx-cgc
	-regcount count + 1), and unless the alpha test is off.
	\param targets Fragment program output COLORi goes to targets[i]; all of one format.
	\param count 1 to kMaxRenderTargets.
	*/
	void setRenderTargets(const class Texture *const *targets, u32 count);

	/*! \brief Draws into the frame's back buffer again. */
	void setBackBufferTarget();

	/*! \brief Sets a target that takes the frame's drawing in place of the back buffer
	(PostProcess). Outside a frame.

	While one is set, beginFrame() and a split frame's second part bind it and clear only depth and
	stencil: its owner clears it (a Half4 target cannot be cleared with the clear command) and
	resolves it into the back buffer (setBackBufferTarget()) before endFrame(), or the screen shows
	whatever the back buffer held. The GPU waits for the back buffer to leave the screen only there,
	so the frame's drawing before it overlaps the frame shown. Dithering follows the target: off on
	a Half4 target (it does not apply), on otherwise.

	\param target A render target of the frame's size (Texture::createRenderTarget, Argb8 or Half4);
	nullptr: none.
	*/
	void setSceneTarget(const class Texture *target);

	/*! \brief Returns the scene target, nullptr without one. */
	const class Texture *sceneTarget() const { return sceneTarget_; }

	/*! \brief Draws into the frame's main target: the scene target when one is set, else the back
	buffer.

	What draws into other targets (G-buffer, shadow maps) returns here.
	*/
	void setMainTarget();

	/*! \brief Tells that every pixel of the scene target is filled in this frame, so its owner need
	not clear it.

	Scene does so: it fills the background where nothing was drawn. Reset by beginFrame().
	*/
	void setSceneTargetCovered() { sceneCovered_ = true; }

	/*! \brief Returns whether setSceneTargetCovered() was called in this frame. */
	bool sceneTargetCovered() const { return sceneCovered_; }

	/*! \brief Returns whether the current colour target holds half floats (the alpha test's
	reference is then a half float too).
	*/
	bool floatTarget() const { return floatTarget_; }

	/*! \brief Draws depth only, into a shadow map: no colour is written. Inside a frame.

	The viewport and scissor cover the target, Zcull is off. Any other target, or
	setBackBufferTarget(), returns to the frame's size and depth buffer.

	\param depth A Depth24 render target of any size.
	*/
	void setDepthTarget(const class Texture &depth);

	/*! \brief Draws only into a rectangle of the current target, e.g. one tile of a shadow map
	atlas.

	Until the next target change, which restores the target's whole area.

	\param x The left edge in pixels.
	\param y The top edge in pixels.
	\param width The width in pixels.
	\param height The height in pixels.
	*/
	void setViewport(u32 x, u32 y, u32 width, u32 height);

	/*! \brief Clears the colour of the current targets (all of them).

	\param argb The colour, 0xAARRGGBB.
	*/
	void clearTarget(u32 argb);

	/*! \brief Clears the current depth target (or the frame's depth buffer) to the far plane. */
	void clearDepth();

	/*! \brief Has the GPU read texels from memory again: after drawing into a texture, or rewriting
	one.
	*/
	void invalidateTextureCache();

	/*! \brief Binds the frame's depth buffer (Z24S8) as an A8R8G8B8 texture: nearest, clamped.

	a = depth bits 23-16, r = 15-8, g = 7-0, b = stencil. Depth (0..1) = dot(float3(a, r, g),
	float3(65536, 256, 1) * 255 / 16777215). Read it only while nothing writes depth.

	\param unit The fragment texture unit.
	*/
	void bindDepthTexture(u32 unit);

	/*! \brief Number of GPU marks (gpuMark()).

	Marks 1 to 6 and 10 to 15 are free to use; Scene uses 1 to 6, 10, 11, 14 and 15, PostProcess 12
	and 13.
	*/
	static constexpr u32 kGpuMarks = 18;

	/*! \brief Set by the renderer at the start of the frame's work, after waiting for the back
	buffer.
	*/
	static constexpr u32 kGpuMarkFrameStart = 0;

	/*! \brief Set at the end of a split frame's first part (splitFrame()). */
	static constexpr u32 kGpuMarkSplit = 7;
	static constexpr u32 kGpuMarkResume = 8;	/*!< \brief Set at the start of a split frame's second part. */
	/*! \brief Set at the end of the frame's work, before the flip. */
	static constexpr u32 kGpuMarkFrameEnd = 9;
	/*! \brief Set before the GPU waits for the back buffer to leave the screen. */
	static constexpr u32 kGpuMarkBackBufferWait = 16;
	static constexpr u32 kGpuMarkBackBufferFree = 17;	/*!< \brief Set once that wait is over. */

	/*! \brief Has the GPU record the time it reaches this point of the frame (a report timestamp,
	ns).

	It does nothing in builds without NUCLEUS_PROFILE.

	\param mark The mark to set, below kGpuMarks.
	*/
	void gpuMark(u32 mark);

	/*! \brief The time between two marks in the newest frame the GPU has finished (kFramesInFlight
	frames old).

	Between marks of the two parts of a split frame lies the next frame's first part.

	\param from The earlier mark.
	\param to The later mark.
	\return Milliseconds; negative when either mark was not set in that frame, and in builds without
	NUCLEUS_PROFILE.
	*/
	f32 gpuMs(u32 from, u32 to) const;

	/*! \brief As gpuMs(), without the wait for the back buffer if that lies between the marks.

	\param from The earlier mark.
	\param to The later mark.
	\return Milliseconds; negative as with gpuMs().
	*/
	f32 gpuWorkMs(u32 from, u32 to) const;

	/*! \brief Returns the GPU time of the frame's own work in ms, split or not (as gpuWorkMs()). */
	f32 gpuFrameMs() const;

	/*! \brief Returns how long the GPU waited for the frame's back buffer to leave the screen, in ms
	(as gpuMs()).

	With a scene target (setSceneTarget()) that is within the frame, and is time the GPU has left
	over; without one it is before the frame's work, a part of gpuIdleMs().
	*/
	f32 gpuBackBufferWaitMs() const;

	/*! \brief Returns how long the GPU had nothing to do before the frame's work began, in ms (as
	gpuMs()).

	From the end of the work before: waiting for the back buffer to leave the screen, or for
	commands.
	*/
	f32 gpuIdleMs() const;

	/*! \brief Counts a draw in the frame's RenderStats.

	\param triangles Its triangles.
	*/
	void addDraw([[maybe_unused]] u32 triangles) { NUCLEUS_STAT(++frameStats_.drawCalls; frameStats_.triangles += triangles); }

	/*! \brief Whether the vertex arrays bound last are a mesh's.

	The vertex format is fixed, so the offset of the vertex data identifies the bindings; Mesh::draw
	skips binding when it matches.

	\param vertexOffset The vertex data's RSX offset.
	\return True when they are bound.
	*/
	bool vertexBindingsMatch(u32 vertexOffset) const { return boundVertexOffset_ == vertexOffset; }

	/*! \brief Notes which vertex arrays are bound now.

	\param vertexOffset The vertex data's RSX offset.
	*/
	void setVertexBindings(u32 vertexOffset)
	{
		boundVertexOffset_ = vertexOffset;
		NUCLEUS_STAT(++frameStats_.vertexBinds);
	}

	/*! \brief Forgets the bound vertex arrays: for code that binds vertex arrays itself.
	beginFrame() does so too.
	*/
	void invalidateVertexBindings() { boundVertexOffset_ = kNoBinding; }

	/*! \brief Whether a texture unit holds a texture with its sampler; Texture::bind skips binding
	then.

	\param unit The fragment texture unit.
	\param key Identifies the texture and sampler.
	\return True when it is bound.
	*/
	bool textureBindingMatches(u32 unit, u64 key) const { return unit < kTextureUnits && boundTexture_[unit] == key; }

	/*! \brief Notes what a texture unit holds now.

	\param unit The fragment texture unit.
	\param key Identifies the texture and sampler.
	*/
	void setTextureBinding(u32 unit, u64 key)
	{
		if (unit < kTextureUnits) {
			boundTexture_[unit] = key;
			NUCLEUS_STAT(++frameStats_.textureBinds);
		}
	}

	/*! \brief Forgets what a texture unit holds: for code that loads a texture unit itself.

	\param unit The fragment texture unit.
	*/
	void invalidateTextureBinding(u32 unit) { if (unit < kTextureUnits) boundTexture_[unit] = 0; }

	/*! \brief Forgets what every texture unit holds.

	beginFrame() does so too (and invalidates the GPU texture cache, so texels written between
	frames are seen).
	*/
	void invalidateTextureBindings() { for (u64 &k : boundTexture_) k = 0; }

	/*! \brief Returns the counters of the frame being built (reset by beginFrame()). */
	const RenderStats &frameStats() const { return frameStats_; }
	/*! \brief Returns the counters of the last completed frame. */
	const RenderStats &lastFrameStats() const { return lastStats_; }

	/*! \brief Returns whether init() succeeded. */
	bool initialized() const { return context_ != nullptr; }
	/*! \brief Returns the frame's width in pixels. */
	u32 width() const { return width_; }
	/*! \brief Returns the frame's height in pixels. */
	u32 height() const { return height_; }

	/*! \brief Returns the bytes per row of the frame's colour and depth surfaces; render targets
	use the same.
	*/
	u32 surfacePitch() const { return colorPitch_; }

	/*! \brief Returns the picture's width divided by its height on the display, for
	Camera::setPerspective.
	*/
	f32 aspectRatio() const { return aspect_; }

	/*! \brief Returns the command buffer being recorded, for librsx calls. */
	gcmContextData *context() const { return context_; }

	/*! \brief Returns the number of frames ended so far; per-frame data indexes by it (N %
	kFramesInFlight).
	*/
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
	struct SideWork {
		void (*submit)(void *) = nullptr;
		void *arg = nullptr;
		f32 after = 0.0f;
	};
	SideWork sideWork_, nextSideWork_;	// the frame before's, this one's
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
	u32 gpuMarksSet_[kFramesInFlight] = {};	// per frame slot: bit m = gpuMark(m) was called
	u32 gpuTimesSet_ = 0;					// gpuTimes_: marks of the newest finished frame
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
