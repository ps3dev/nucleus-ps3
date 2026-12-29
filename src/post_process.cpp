#include <nucleus/post_process.hpp>

#include <malloc.h>
#include <math.h>
#include <new>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <rsx/rsx.h>

#include <nucleus/builtin_jobs.hpp>
#include <nucleus/builtin_shaders.hpp>
#include <nucleus/camera.hpp>
#include <nucleus/renderer.hpp>

#include "mlaa_params.h"

namespace nucleus {

namespace {

// Labels: the image is in main memory (written frameIndex + 1 by the GPU), smoothed (by the last job).
constexpr u32 kLabelMlaaReady = Renderer::kEngineLabelFirst + 3;
constexpr u32 kLabelMlaaDone = Renderer::kEngineLabelFirst + 4;
constexpr u32 kGroupMlaa = 4;			// of the job queue
// They share out the bands. An SPU takes two jobs from the queue at once and may hold two more: with
// 3 for each, every SPU finds one.
constexpr u32 kMlaaJobsPerSpu = 3;
constexpr u32 kMlaaThreshold = 16;		// brightness steps from this on are edges (of 255)
constexpr u32 kMlaaMaxPolls = 100000;	// of the ready label, about two microseconds each

// SPU time the jobs should wait for the image, all together (ms).
constexpr f32 kMlaaWaitLeast = 1.5f, kMlaaWaitMost = 4.0f;

} // namespace

PostProcess::~PostProcess()
{
	release();
}

Result PostProcess::loadPass(Pass &pass, u32 id, const char *sampler, const char *sampler2)
{
	Result r = BuiltinShaders::load(pass.program, static_cast<BuiltinShaders::Id>(id));
	if (!ok(r))
		return r;
	pass.texelSize = pass.program.vertexConst("texelSize");
	pass.params = pass.program.vertexConst("postParams");
	pass.params2 = pass.program.vertexConst("postParams2");
	pass.unit = sampler ? pass.program.textureUnit(sampler) : -1;
	pass.unit2 = sampler2 ? pass.program.textureUnit(sampler2) : -1;
	pass.fogRay = pass.program.vertexConst("fogRay");
	pass.fogParams = pass.program.vertexConst("fogParams");
	pass.fogColor = pass.program.vertexConst("fogColor");
	pass.depthUnit = pass.program.textureUnit("depthBuffer");
	pass.envUnit = pass.program.textureUnit("envMap");
	return (sampler && pass.unit < 0) || (sampler2 && pass.unit2 < 0) ? Result::ErrInvalidData : Result::Ok;
}

Result PostProcess::init(Renderer &renderer)
{
	if (!renderer.initialized())
		return Result::ErrNotInitialized;
	release();
	const u32 w = renderer.width(), h = renderer.height();
	// 8 bytes a pixel: a pitch the tile unit supports where there is one.
	u32 pitch = gcmGetTiledPitchSize(w * 8);
	if (pitch < w * 8)
		pitch = (w * 8 + 63) & ~63u;
	// Banks: the scene target on 0 with the back buffers (idle while the scene draws), away from
	// depth (2) and the deferred targets (1, 3); FXAA's on 1, away from both it reads and writes.
	Result r = scene_.createRenderTarget(w, h, pitch, true, 0, TextureFormat::Half4);
	if (ok(r)) r = ldr_.createRenderTarget(w, h, renderer.surfacePitch(), true, 1);
	// Bloom: half the width and a quarter of the height (square texels on 960 x 1080's wide
	// pixels), tiled, on the banks apart from the scene target. 8-bit, the light times
	// kBloomScale: half floats took four times as long to filter.
	const u32 bw = w / 2, bh = h / 4;
	u32 bloomPitch = gcmGetTiledPitchSize(bw * 4);
	if (bloomPitch < bw * 4)
		bloomPitch = (bw * 4 + 63) & ~63u;
	for (u32 i = 0; i < 2 && ok(r); ++i) {
		r = bloomTex_[i].createRenderTarget(bw, bh, bloomPitch, true, i ? 3 : 1);
		bloomTex_[i].sampler().filter = TextureFilter::Bilinear;	// the blur's taps between texels, the upscale
	}
	if (ok(r)) {
		ldr_.sampler().filter = TextureFilter::Bilinear;	// FXAA's taps between texels
		printf("nucleus: post-processing, render targets %s\n",
			   scene_.tiled() && ldr_.tiled() ? "tiled" : "linear (no tile region)");
	}
	if (ok(r)) r = loadPass(toneMap_, static_cast<u32>(BuiltinShaders::Id::PostToneMap), "sceneBuffer");
	if (ok(r)) r = loadPass(fxaaPass_, static_cast<u32>(BuiltinShaders::Id::PostFxaa), "ldrBuffer");
	if (ok(r)) r = loadPass(fill_, static_cast<u32>(BuiltinShaders::Id::PostFill), nullptr);
	if (ok(r))
		r = loadPass(toneMapBloom_, static_cast<u32>(BuiltinShaders::Id::PostToneMapBloom), "sceneBuffer",
					 "bloomBuffer");
	if (ok(r)) r = loadPass(bloomDown_, static_cast<u32>(BuiltinShaders::Id::PostBloomDown), "sceneBuffer");
	if (ok(r)) r = loadPass(bloomBlur_, static_cast<u32>(BuiltinShaders::Id::PostBloomBlur), "bloomBuffer");
	if (ok(r)) r = loadPass(toneMapFog_, static_cast<u32>(BuiltinShaders::Id::PostToneMapFog), "sceneBuffer");
	if (ok(r))
		r = loadPass(toneMapBloomFog_, static_cast<u32>(BuiltinShaders::Id::PostToneMapBloomFog), "sceneBuffer",
					 "bloomBuffer");
	const Pass *fogPasses[2] = { &toneMapFog_, &toneMapBloomFog_ };
	for (const Pass *p : fogPasses)
		if (ok(r) && (p->depthUnit < 0 || p->envUnit < 0 || !p->fogRay || !p->fogParams || !p->fogColor))
			r = Result::ErrInvalidData;
	if (ok(r)) {
		static const u32 whiteFace[4 * 4] = { 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu,
											  0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu,
											  0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu,
											  0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu };
		const u32 *const faces[6] = { whiteFace, whiteFace, whiteFace, whiteFace, whiteFace, whiteFace };
		TextureOptions options;
		options.mipmaps = false;
		r = whiteCube_.createCube(faces, 4, options);
	}
	if (ok(r)) {
		Vertex v[4] = {};
		const f32 corners[4][2] = { { -1.0f, -1.0f }, { 1.0f, -1.0f }, { 1.0f, 1.0f }, { -1.0f, 1.0f } };
		for (u32 i = 0; i < 4; ++i) {
			v[i].position[0] = corners[i][0];
			v[i].position[1] = corners[i][1];
		}
		const u16 indices[6] = { 0, 1, 2, 0, 2, 3 };
		r = quad_.create(v, 4, indices, 6);
	}
	if (!ok(r)) {
		release();
		return r;
	}
	renderer_ = &renderer;
	ready_ = true;
	setEnabled(true);
	return Result::Ok;
}

void PostProcess::release()
{
	if (renderer_ && renderer_->sceneTarget() == &scene_)
		renderer_->setSceneTarget(nullptr);
	releaseMlaa();
	renderer_ = nullptr;
	enabled_ = false;
	ready_ = false;
	toneMap_.program.release();
	fxaaPass_.program.release();
	fill_.program.release();
	toneMapBloom_.program.release();
	bloomDown_.program.release();
	bloomBlur_.program.release();
	toneMapFog_.program.release();
	toneMapBloomFog_.program.release();
	whiteCube_.release();
	for (Texture &t : bloomTex_)
		t.release();
	quad_.release();
	scene_.release();
	ldr_.release();
}

void PostProcess::setEnabled(bool on)
{
	if (!ready_)
		return;
	renderer_->setSceneTarget(on ? &scene_ : nullptr);
	enabled_ = renderer_->sceneTarget() == &scene_;
}

void PostProcess::setFog(const Fog *fog)
{
	fogOn_ = fog != nullptr;
	if (fog)
		fog_ = *fog;
}

// The view ray: the camera's rotation back to world space times (x / P00, y / P11, -1) at the
// quad's corner (x, y in clip space), so that it advances one unit along the view direction.
void PostProcess::setFogConstants(Renderer &renderer, Pass &pass, const Camera &camera)
{
	gcmContextData *ctx = renderer.context();
	const Matrix4 projection = camera.projection();
	const Matrix3 toWorld = transpose(camera.view().getUpper3x3());
	const Matrix3 ray(toWorld.getCol0() / projection.getCol0().getX(), toWorld.getCol1() / projection.getCol1().getY(),
					  toWorld.getCol2());
	const f32 k = (fog_.density > 0.0f ? fog_.density : 0.0f) * 1.44269504f;	// log2(e)
	const f32 params[4] = { k * fog_.start, k, (projection.getCol2().getZ() - 1.0f) * 0.5f,
							projection.getCol3().getZ() * 0.5f };
	const bool cube = fog_.cubeMap && fog_.cubeMap->cube();
	const f32 color[4] = { fog_.color.r, fog_.color.g, fog_.color.b, cube ? fog_.cubeLod : 0.0f };
	pass.program.setVertexConst(ctx, pass.fogRay, Matrix4(ray, Vector3(0.0f)));
	pass.program.setVertexConst(ctx, pass.fogParams, params);
	pass.program.setVertexConst(ctx, pass.fogColor, color);
	renderer.bindDepthTexture(static_cast<u32>(pass.depthUnit));
	(cube ? *fog_.cubeMap : whiteCube_).bind(renderer, static_cast<u32>(pass.envUnit));
}

void PostProcess::drawPass(Renderer &renderer, Pass &pass, const Texture *input, const f32 *params,
						   const f32 *params2, const Texture *input2, const Camera *fogCamera)
{
	gcmContextData *ctx = renderer.context();
	// The texel of the texture read.
	f32 texel[4] = { 1.0f / renderer.width(), 1.0f / renderer.height(), 0.0f, 0.0f };
	if (input) {
		texel[0] = 1.0f / input->width();
		texel[1] = 1.0f / input->height();
	}
	const f32 none[4] = {};
	pass.program.setFrame(renderer.frameIndex());
	pass.program.bind(ctx);
	pass.program.setVertexConst(ctx, pass.texelSize, texel);
	pass.program.setVertexConst(ctx, pass.params, params ? params : none);
	pass.program.setVertexConst(ctx, pass.params2, params2 ? params2 : none);
	if (input && pass.unit >= 0)
		input->bind(renderer, static_cast<u32>(pass.unit));
	if (input2 && pass.unit2 >= 0)
		input2->bind(renderer, static_cast<u32>(pass.unit2));
	if (fogCamera)
		setFogConstants(renderer, pass, *fogCamera);
	quad_.draw(renderer);
}

void PostProcess::apply(Renderer &renderer, const Camera *camera)
{
	if (!ready_ || !enabled_ || renderer.sceneTarget() != &scene_)
		return;
	gcmContextData *ctx = renderer.context();
	renderer.gpuMark(kGpuMarkStart);

	// Full-screen passes: nothing the scene left on may cut or blend them.
	rsxSetBlendEnable(ctx, GCM_FALSE);
	rsxSetAlphaTestEnable(ctx, GCM_FALSE);
	rsxSetDepthTestEnable(ctx, GCM_FALSE);
	rsxSetDepthWriteEnable(ctx, GCM_FALSE);
	rsxSetDepthBoundsTestEnable(ctx, GCM_FALSE);
	rsxSetStencilTestEnable(ctx, GCM_FALSE);
	rsxSetCullFaceEnable(ctx, GCM_FALSE);
	renderer.resetScissor();
	renderer.invalidateTextureCache();	// the scene target was just drawn

	// Bloom: the light above the threshold into bloomTex_[0], blurred there (each round
	// horizontally into [1], vertically back).
	if (bloom_) {
		renderer.setRenderTarget(bloomTex_[0]);
		const f32 downParams[4] = { bloomThreshold_, kBloomScale, 0.0f, 0.0f };
		drawPass(renderer, bloomDown_, &scene_, downParams);
		const f32 bw = 1.0f / bloomTex_[0].width(), bh = 1.0f / bloomTex_[0].height();
		const f32 across[4] = { bw, 0.0f, 0.0f, 0.0f }, down[4] = { 0.0f, bh, 0.0f, 0.0f };
		for (u32 i = 0; i < kBloomRounds; ++i) {
			renderer.invalidateTextureCache();
			renderer.setRenderTarget(bloomTex_[1]);
			drawPass(renderer, bloomBlur_, &bloomTex_[0], across);
			renderer.invalidateTextureCache();
			renderer.setRenderTarget(bloomTex_[0]);
			drawPass(renderer, bloomBlur_, &bloomTex_[1], down);
		}
		renderer.invalidateTextureCache();
	}

	// Tone mapping, into FXAA's and MLAA's target or straight into the back buffer.
	if (fxaa_ || mlaa_)
		renderer.setRenderTarget(ldr_);
	else
		renderer.setBackBufferTarget();
	const f32 shoulder = 1.0f - knee_ > 1.0f / 256.0f ? 1.0f - knee_ : 1.0f / 256.0f;
	const f32 toneParams[4] = { exposure_, knee_, shoulder, exposure_ / (8.0f * shoulder) };
	const f32 toneParams2[4] = { 1.0f + knee_ / (8.0f * shoulder), bloomIntensity_ / kBloomScale, 0.0f, 0.0f };
	// With fog, the fogged twin of the pass for every pixel. (Drawing it again over the plain
	// one only past the fog's start, by the depth bounds test, cost more: outside Deferred the
	// RSX shaded the pixels it then dropped, measured.)
	const bool fog = fogOn_ && camera;
	Pass &toneMap = fog ? (bloom_ ? toneMapBloomFog_ : toneMapFog_) : (bloom_ ? toneMapBloom_ : toneMap_);
	drawPass(renderer, toneMap, &scene_, toneParams, toneParams2, bloom_ ? &bloomTex_[0] : nullptr,
			 fog ? camera : nullptr);

	// Unless the frame covered every pixel (Scene fills its background), the scene target is
	// cleared for the next frame. Each pixel was read above by the pixel at the same place, which
	// the RSX finishes before a later draw writes there.
	if (!renderer.sceneTargetCovered()) {
		renderer.setRenderTarget(scene_);
		const u32 argb = renderer.clearColor();
		const f32 clear[4] = { ((argb >> 16) & 0xff) / 255.0f, ((argb >> 8) & 0xff) / 255.0f,
							   (argb & 0xff) / 255.0f, (argb >> 24) / 255.0f };
		drawPass(renderer, fill_, nullptr, clear);
	}

	if (mlaa_)
		runMlaa(renderer);
	renderer.setBackBufferTarget();
	if (fxaa_ && !mlaa_) {
		renderer.invalidateTextureCache();	// FXAA's target was just drawn
		const f32 none[4] = {};
		drawPass(renderer, fxaaPass_, &ldr_, none);	// its parameters are constants in the shader
	}

	rsxSetDepthTestEnable(ctx, GCM_TRUE);
	rsxSetDepthWriteEnable(ctx, GCM_TRUE);
	rsxSetDepthFunc(ctx, GCM_LESS);
	renderer.setCullMode(renderer.cullMode());
	renderer.gpuMark(kGpuMarkEnd);
}

Result PostProcess::initMlaa(SpuJobs &jobs)
{
	if (!ready_ || !jobs.ready())
		return Result::ErrNotInitialized;
	releaseMlaa();
	const u32 w = ldr_.width(), h = ldr_.height();
	if (w > NUCLEUS_MLAA_WIDTH || (w & 15))
		return Result::ErrInvalidArgument;
	static_assert(kMlaaSets == Renderer::kFramesInFlight, "a set of jobs per frame in flight");
	mlaaPerFrame_ = kMlaaJobsPerSpu * jobs.spuCount();
	const u32 count = kMlaaSets * mlaaPerFrame_, jobBytes = (count * sizeof(SpuJob) + 127) & ~127u;
	Result r = BuiltinJobs::load(mlaaProgram_, BuiltinJobs::Id::Mlaa);
	for (Texture &t : mlaaHost_)
		if (ok(r)) r = t.createInHostMemory(*renderer_, w, h);
	for (SpuFence &f : mlaaFences_)
		if (ok(r)) r = f.init();
	if (ok(r)) {
		mlaaMemory_ = memalign(128, jobBytes + kMlaaSets * sizeof(NucleusMlaaCounters));
		if (!mlaaMemory_)
			r = Result::ErrOutOfMemory;
	}
	if (!ok(r)) {
		releaseMlaa();
		return r;
	}
	SpuJob *job = static_cast<SpuJob *>(mlaaMemory_);
	for (u32 i = 0; i < count; ++i)
		new (&job[i]) SpuJob();
	memset(static_cast<u8 *>(mlaaMemory_) + jobBytes, 0, kMlaaSets * sizeof(NucleusMlaaCounters));
	*renderer_->labelAddress(kLabelMlaaReady) = 0;
	*renderer_->labelAddress(kLabelMlaaDone) = 0;
	mlaaJobs_ = &jobs;
	mlaaSpuMs_ = 0.0f;
	mlaa_ = true;
	printf("nucleus: MLAA on the SPUs: bands of %u rows\n", NUCLEUS_MLAA_BAND(w));
	return Result::Ok;
}

void PostProcess::releaseMlaa()
{
	mlaa_ = false;
	if (mlaaMemory_)
		renderer_->setSideWork(nullptr, nullptr, 0.0f);
	// Jobs still running would write into what is freed here: then everything is left as it is.
	for (SpuFence &f : mlaaFences_) {
		if (f.valid() && !ok(f.wait(1000000))) {
			printf("nucleus: MLAA jobs still running, their memory is not freed\n");
			return;
		}
	}
	for (SpuFence &f : mlaaFences_)
		f.release();
	mlaaProgram_.release();
	for (Texture &t : mlaaHost_)
		t.release();
	free(mlaaMemory_);
	mlaaMemory_ = nullptr;
	mlaaJobs_ = nullptr;
}

// Queues the jobs of the set prepared last.
void PostProcess::submitMlaa(void *self)
{
	PostProcess &p = *static_cast<PostProcess *>(self);
	const SpuJob *jobs = static_cast<const SpuJob *>(p.mlaaMemory_) + p.mlaaSet_ * p.mlaaPerFrame_;
	const SpuJob *list[kMlaaJobsPerSpu * 8];
	for (u32 i = 0; i < p.mlaaPerFrame_; ++i)
		list[i] = &jobs[i];
	if (!ok(p.mlaaJobs_->submitList(list, p.mlaaPerFrame_, p.mlaaFences_[p.mlaaSet_], kGroupMlaa))) {
		// The GPU must not wait for them. From the next frame on without.
		printf("nucleus: MLAA jobs not queued, MLAA is off\n");
		*p.renderer_->labelAddress(kLabelMlaaDone) = p.mlaaValue_;
		p.mlaa_ = false;
	}
}

// ldr_, smoothed on the SPUs, into the back buffer.
void PostProcess::runMlaa(Renderer &renderer)
{
	renderer.runSideWork();	// the frame before's, if no Scene did: this one's take its place
	gcmContextData *ctx = renderer.context();
	const u32 set = static_cast<u32>(renderer.frameIndex() % kMlaaSets);
	const u32 value = static_cast<u32>(renderer.frameIndex()) + 1;
	const u32 w = ldr_.width(), h = ldr_.height(), band = NUCLEUS_MLAA_BAND(w);
	const Texture &from = mlaaHost_[0], &to = mlaaHost_[1];
	SpuJob *jobs = static_cast<SpuJob *>(mlaaMemory_) + set * mlaaPerFrame_;
	const u32 jobBytes = (kMlaaSets * mlaaPerFrame_ * sizeof(SpuJob) + 127) & ~127u;
	NucleusMlaaCounters &c = reinterpret_cast<NucleusMlaaCounters *>(static_cast<u8 *>(mlaaMemory_) + jobBytes)[set];
	// Finished long ago, normally: the GPU has waited for them, and the renderer for the GPU.
	bool good = ok(mlaaFences_[set].wait(1000000));
	if (good && c.done) {
		constexpr f32 kTicksPerMs = 79800.0f;	// the SPU decrementer: the timebase, 79.8 MHz
		mlaaSpuMs_ = static_cast<f32>(c.ticks) / kTicksPerMs;
		// Among the Scene's jobs they should start just before the image is there: later the GPU
		// waits for them, earlier the SPUs wait for the GPU. So a little of the latter, all told.
		const f32 waited = static_cast<f32>(c.wait_ticks) / kTicksPerMs;
		if (waited > kMlaaWaitMost)
			mlaaAfter_ = fminf(mlaaAfter_ + 0.01f, 1.0f);
		else if (waited < kMlaaWaitLeast)
			mlaaAfter_ = fmaxf(mlaaAfter_ - 0.01f, 0.1f);
	}
	memset(&c, 0, sizeof(c));
	for (u32 i = 0; i < mlaaPerFrame_ && good; ++i) {
		jobs[i].reset(mlaaProgram_);
		NucleusMlaaParams *p = jobs[i].params<NucleusMlaaParams>();
		good = p && jobs[i].valid();
		if (!good)
			break;
		p->src_ea = reinterpret_cast<uintptr_t>(from.data());
		p->dst_ea = reinterpret_cast<uintptr_t>(to.data());
		p->ready_label_ea = reinterpret_cast<uintptr_t>(renderer.labelAddress(kLabelMlaaReady));
		p->done_label_ea = reinterpret_cast<uintptr_t>(renderer.labelAddress(kLabelMlaaDone));
		p->counters_ea = reinterpret_cast<uintptr_t>(&c);
		p->value = value;
		p->bands = (h + band - 1) / band;
		p->max_polls = kMlaaMaxPolls;
		p->threshold = kMlaaThreshold;
		p->width = static_cast<u16>(w);
		p->height = static_cast<u16>(h);
		p->rows = band;
	}
	// In strips the transfer takes.
	constexpr u32 kStrip = 1024;
	for (u32 x = 0; x < w; x += kStrip)
		rsxSetTransferImage(ctx, GCM_TRANSFER_LOCAL_TO_MAIN, from.offset() + x * 4, from.pitch(), 0, 0, ldr_.offset() + x * 4,
							ldr_.pitch(), 0, 0, w - x < kStrip ? w - x : kStrip, h, 4);
	renderer.gpuWriteLabel(kLabelMlaaReady, value);
	if (!good) {	// the image as it is
		printf("nucleus: MLAA jobs did not finish or are invalid, MLAA is off\n");
		mlaa_ = false;
		renderer.gpuWaitLabel(kLabelMlaaReady, value);
		renderer.copyToBackBuffer(from);
		return;
	}
	mlaaSet_ = set;
	mlaaValue_ = value;
	if (renderer.frameSplit())
		renderer.setSideWork(submitMlaa, this, mlaaAfter_);
	else
		submitMlaa(this);
	renderer.gpuWaitLabel(kLabelMlaaDone, value);
	renderer.copyToBackBuffer(to);
}

f32 PostProcess::gpuMs(const Renderer &renderer) const
{
	return renderer.gpuWorkMs(kGpuMarkStart, kGpuMarkEnd);
}

} // namespace nucleus
