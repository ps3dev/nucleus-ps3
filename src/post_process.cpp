#include <nucleus/post_process.hpp>

#include <stdio.h>

#include <rsx/rsx.h>

#include <nucleus/builtin_shaders.hpp>
#include <nucleus/renderer.hpp>

namespace nucleus {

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
	renderer_ = nullptr;
	enabled_ = false;
	ready_ = false;
	toneMap_.program.release();
	fxaaPass_.program.release();
	fill_.program.release();
	toneMapBloom_.program.release();
	bloomDown_.program.release();
	bloomBlur_.program.release();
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

void PostProcess::drawPass(Renderer &renderer, Pass &pass, const Texture *input, const f32 *params,
						   const f32 *params2, const Texture *input2)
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
	quad_.draw(renderer);
}

void PostProcess::apply(Renderer &renderer)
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

	// Tone mapping, into FXAA's target or straight into the back buffer.
	if (fxaa_)
		renderer.setRenderTarget(ldr_);
	else
		renderer.setBackBufferTarget();
	const f32 shoulder = 1.0f - knee_ > 1.0f / 256.0f ? 1.0f - knee_ : 1.0f / 256.0f;
	const f32 toneParams[4] = { exposure_, knee_, shoulder, exposure_ / (8.0f * shoulder) };
	const f32 toneParams2[4] = { 1.0f + knee_ / (8.0f * shoulder), bloomIntensity_ / kBloomScale, 0.0f, 0.0f };
	if (bloom_)
		drawPass(renderer, toneMapBloom_, &scene_, toneParams, toneParams2, &bloomTex_[0]);
	else
		drawPass(renderer, toneMap_, &scene_, toneParams, toneParams2);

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

	renderer.setBackBufferTarget();
	if (fxaa_) {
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

f32 PostProcess::gpuMs(const Renderer &renderer) const
{
	return renderer.gpuMs(kGpuMarkStart, kGpuMarkEnd);
}

} // namespace nucleus
