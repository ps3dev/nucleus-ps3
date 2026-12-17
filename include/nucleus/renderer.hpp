#ifndef NUCLEUS_RENDERER_HPP
#define NUCLEUS_RENDERER_HPP

#include <ppu-types.h>
#include <rsx/rsx.h>

#include <nucleus/color.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

enum class CullMode : u8 {
	None,
	Back,	// default: counter-clockwise triangles face the viewer
	Front,
};

struct RenderStats {
	u32 drawCalls = 0;
	u32 triangles = 0;
};

struct RendererConfig {
	// Main memory mapped for RSX: the command buffer plus room for RSX-visible main-memory data.
	// All engine resources live in RSX local memory, so this stays small; it comes out of the
	// ~200 MB the PPU heap and everything else share. Multiple of 1 MiB.
	u32 hostBufferSize = 16 * 1024 * 1024;
	u32 commandBufferSize = 0x80000;		// 512 KiB command buffer
};

// Owns the RSX context, the double-buffered colour surfaces and the depth buffer.
// Two-phase lifetime: construct, then init(); shutdown() (or the destructor) releases.
// There is one RSX: create a single Renderer per process.
class Renderer {
public:
	static constexpr u32 kFrameBufferCount = 2;

	Renderer() = default;
	~Renderer();

	Renderer(const Renderer &) = delete;
	Renderer &operator=(const Renderer &) = delete;

	Result init(const RendererConfig &config = RendererConfig());
	void shutdown();

	// Binds the back buffer, sets viewport/scissor and default state, clears colour + depth.
	void beginFrame();
	// Queues the flip of the back buffer (vsync) and waits for the previous one.
	void endFrame();

	void setClearColor(f32 r, f32 g, f32 b, f32 a = 1.0f);
	void setClearColor(const Color &c) { clearColor_ = c.toARGB32(); }

	// Applied by beginFrame() and immediately when called inside a frame.
	void setCullMode(CullMode mode);
	CullMode cullMode() const { return cullMode_; }

	// Counters for the frame being built (reset by beginFrame) and the last completed frame.
	void addDraw(u32 triangles) { ++frameStats_.drawCalls; frameStats_.triangles += triangles; }
	const RenderStats &frameStats() const { return frameStats_; }
	const RenderStats &lastFrameStats() const { return lastStats_; }

	bool initialized() const { return context_ != nullptr; }
	u32 width() const { return width_; }
	u32 height() const { return height_; }
	f32 aspectRatio() const { return aspect_; }
	gcmContextData *context() const { return context_; }
	// Number of frames flipped so far; per-frame buffers index by it (N % kFrameBufferCount).
	u64 frameIndex() const { return frameIndex_; }

private:
	Result initVideo();
	Result allocSurfaces();
	void setRenderTarget(u32 index);
	void setDefaultState();
	void applyCullMode();
	void waitFlip();
	void waitIdle();

	gcmContextData *context_ = nullptr;
	void *hostBuffer_ = nullptr;

	u32 width_ = 0;
	u32 height_ = 0;
	f32 aspect_ = 16.0f / 9.0f;

	u32 colorPitch_ = 0;
	u32 *colorBuffer_[kFrameBufferCount] = {};
	u32 colorOffset_[kFrameBufferCount] = {};

	u32 depthPitch_ = 0;
	u32 *depthBuffer_ = nullptr;
	u32 depthOffset_ = 0;

	u32 backBuffer_ = 0;
	bool firstFlip_ = true;
	u64 frameIndex_ = 0;
	u32 clearColor_ = 0xff000000;	// A8R8G8B8
	CullMode cullMode_ = CullMode::Back;
	bool inFrame_ = false;
	RenderStats frameStats_;
	RenderStats lastStats_;
	u32 labelValue_ = 1;
};

} // namespace nucleus

#endif
