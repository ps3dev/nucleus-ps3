#include <nucleus/scene.hpp>

#include <stdio.h>

#include <malloc.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <new>

#include <nucleus/builtin_shaders.hpp>
#include <nucleus/camera.hpp>
#include <nucleus/frustum.hpp>
#include <nucleus/material.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/renderer.hpp>
#include <nucleus/shader.hpp>

namespace nucleus {

namespace {

// Renderer GPU marks of render()'s passes (see SceneStats::gpu*).
constexpr u32 kGpuMarkScene = 1;
constexpr u32 kGpuMarkGBuffer = 2;
constexpr u32 kGpuMarkLights = 3;
constexpr u32 kGpuMarkSceneEnd = 4;

constexpr u32 kNodeAlignment = 16;	// vectormath types are 16-byte aligned

// Sort key: shader id (16) | material id (16) | view depth (32, front to back).
// Positive IEEE floats order like their bit patterns.
u64 makeKey(u16 shader, u16 material, f32 depth)
{
	if (depth < 0.0f)
		depth = 0.0f;
	u32 bits;
	memcpy(&bits, &depth, sizeof(bits));
	return (u64(shader) << 48) | (u64(material) << 32) | u64(bits);
}

// Blended layer: depth only, far to near.
u64 makeBackToFrontKey(f32 depth)
{
	if (depth < 0.0f)
		depth = 0.0f;
	u32 bits;
	memcpy(&bits, &depth, sizeof(bits));
	return u64(~bits);
}

// Largest axis scale of a matrix's upper 3x3, to grow bounding spheres.
f32 maxScale(const Matrix4 &m)
{
	const f32 sx = lengthSqr(m.getCol0().getXYZ());
	const f32 sy = lengthSqr(m.getCol1().getXYZ());
	const f32 sz = lengthSqr(m.getCol2().getXYZ());
	return sqrtf(std::max(sx, std::max(sy, sz)));
}

void setColor(f32 out[4], const Color &c, f32 intensity)
{
	out[0] = c.r * intensity;
	out[1] = c.g * intensity;
	out[2] = c.b * intensity;
	out[3] = 1.0f;
}

void setVector(f32 out[4], const Vector3 &v, f32 w)
{
	out[0] = v.getX();
	out[1] = v.getY();
	out[2] = v.getZ();
	out[3] = w;
}

struct ScissorRect {
	u32 x, y, w, h;
};

// Pixel rectangle that contains a view-space sphere's projection (conservative: projects the
// sphere's bounding box). The whole frame when the sphere reaches the near plane; false when
// the rectangle is empty.
bool lightScissor(const Vector3 &c, f32 r, const Matrix4 &projection, f32 zNear, u32 width, u32 height,
				  ScissorRect &rect)
{
	const f32 cx = c.getX(), cy = c.getY(), cz = c.getZ();
	if (cz + r > -zNear) {
		rect = { 0, 0, width, height };
		return true;
	}
	// The camera looks down -Z: distances of the box's nearest and farthest faces.
	const f32 zn = -(cz + r), zf = -(cz - r);
	const f32 sx = projection.getCol0().getX(), sy = projection.getCol1().getY();
	const f32 x0 = std::min((cx - r) / zn, (cx - r) / zf) * sx;
	const f32 x1 = std::max((cx + r) / zn, (cx + r) / zf) * sx;
	const f32 y0 = std::min((cy - r) / zn, (cy - r) / zf) * sy;
	const f32 y1 = std::max((cy + r) / zn, (cy + r) / zf) * sy;

	// NDC to pixels; the frame's y axis points down.
	const f32 w = static_cast<f32>(width), h = static_cast<f32>(height);
	const f32 left = std::max(0.0f, floorf((x0 * 0.5f + 0.5f) * w));
	const f32 right = std::min(w, ceilf((x1 * 0.5f + 0.5f) * w));
	const f32 top = std::max(0.0f, floorf((0.5f - y1 * 0.5f) * h));
	const f32 bottom = std::min(h, ceilf((0.5f - y0 * 0.5f) * h));
	if (right <= left || bottom <= top)
		return false;
	rect = { static_cast<u32>(left), static_cast<u32>(top), static_cast<u32>(right - left),
			 static_cast<u32>(bottom - top) };
	return true;
}

} // namespace

Matrix4 SceneNode::localMatrix() const
{
	return Matrix4(Matrix3(rotation_) * Matrix3::scale(scale_), position_);
}

Scene::~Scene()
{
	release();
}

Result Scene::init(u32 maxNodes, u32 maxDraws, u32 maxSkinJoints)
{
	if (nodes_)
		return Result::ErrAlreadyInitialized;
	if (maxNodes == 0 || maxDraws == 0 || maxSkinJoints > (1u << 24))
		return Result::ErrInvalidArgument;

	nodes_ = static_cast<SceneNode *>(memalign(kNodeAlignment, maxNodes * sizeof(SceneNode)));
	draws_ = static_cast<DrawItem *>(malloc(maxDraws * sizeof(DrawItem)));
	palette_ = maxSkinJoints ? static_cast<Vector4 *>(memalign(kNodeAlignment, maxSkinJoints * 3 * sizeof(Vector4)))
							 : nullptr;
	if (!nodes_ || !draws_ || (maxSkinJoints && !palette_)) {
		free(nodes_);
		free(draws_);
		free(palette_);
		nodes_ = nullptr;
		draws_ = nullptr;
		palette_ = nullptr;
		return Result::ErrOutOfMemory;
	}

	const u32 white = 0xffffffffu;
	TextureOptions whiteOptions;
	whiteOptions.mipmaps = false;
	const u32 black = 0;
	Result r = white_.create(&white, 1, 1, whiteOptions);
	if (ok(r))
		r = black_.create(&black, 1, 1, whiteOptions);
	if (!ok(r)) {
		white_.release();
		free(nodes_);
		free(draws_);
		free(palette_);
		nodes_ = nullptr;
		draws_ = nullptr;
		palette_ = nullptr;
		return r;
	}

	capacity_ = maxNodes;
	maxDraws_ = maxDraws;
	paletteRows_ = maxSkinJoints * 3;
	freeList_ = nullptr;
	for (u32 i = maxNodes; i-- > 0;) {
		SceneNode *n = new (&nodes_[i]) SceneNode();
		n->nextSibling_ = freeList_;
		freeList_ = n;
	}
	firstRoot_ = nullptr;
	stats_ = SceneStats();
	return Result::Ok;
}

void Scene::release()
{
	if (!nodes_)
		return;
	for (u32 i = 0; i < capacity_; ++i)
		nodes_[i].~SceneNode();
	free(nodes_);
	free(draws_);
	free(palette_);
	white_.release();
	black_.release();
	releaseDeferred();
	lightingMode_ = LightingMode::Forward;
	nodes_ = nullptr;
	draws_ = nullptr;
	palette_ = nullptr;
	capacity_ = 0;
	maxDraws_ = 0;
	paletteRows_ = 0;
	freeList_ = nullptr;
	firstRoot_ = nullptr;
	stats_ = SceneStats();
}

SceneNode *Scene::createNode(SceneNode *parent)
{
	if (!freeList_)
		return nullptr;
	if (parent && !parent->used_)
		return nullptr;

	SceneNode *n = freeList_;
	freeList_ = n->nextSibling_;
	*n = SceneNode();
	n->used_ = true;
	link(n, parent);
	++stats_.nodes;
	return n;
}

void Scene::destroyNode(SceneNode *node)
{
	if (!node || !node->used_)
		return;
	while (node->firstChild_)
		destroyNode(node->firstChild_);

	unlink(node);
	*node = SceneNode();
	node->nextSibling_ = freeList_;
	freeList_ = node;
	--stats_.nodes;
}

void Scene::link(SceneNode *node, SceneNode *parent)
{
	node->parent_ = parent;
	SceneNode *&head = parent ? parent->firstChild_ : firstRoot_;
	node->nextSibling_ = head;
	head = node;
}

void Scene::unlink(SceneNode *node)
{
	SceneNode **link = node->parent_ ? &node->parent_->firstChild_ : &firstRoot_;
	while (*link && *link != node)
		link = &(*link)->nextSibling_;
	if (*link)
		*link = node->nextSibling_;
	node->parent_ = nullptr;
	node->nextSibling_ = nullptr;
}

void Scene::updateTransforms()
{
	const Matrix4 identity = Matrix4::identity();
	for (SceneNode *n = firstRoot_; n; n = n->nextSibling_)
		updateNode(n, identity, false);
}

void Scene::updateNode(SceneNode *node, const Matrix4 &parentWorld, bool parentChanged)
{
	const bool changed = node->dirty_ || parentChanged;
	if (changed) {
		node->world_ = node->parent_ ? parentWorld * node->localMatrix() : node->localMatrix();
		node->dirty_ = false;
	}
	for (SceneNode *c = node->firstChild_; c; c = c->nextSibling_)
		updateNode(c, node->world_, changed);
}

void Scene::collect(const SceneNode *node, const Frustum &frustum, const Matrix4 &view)
{
	if (!node->visible_)
		return;

	const Mesh *mesh = node->mesh_;
	const Material *mat = node->material_;
	if (mesh && mesh->valid() && mat && mat->shader && mat->shader->valid()) {
		++stats_.candidates;
		const bool skinned = mesh->skinned() && mat->shader->standardParams().skins();
		const u32 rows = skinned ? mesh->jointCount() * 3 : 0;
		Point3 centre;
		f32 radius;
		if (skinned && node->skin_) {
			skinBounds(node, *mesh, centre, radius);
		} else {
			const Matrix4 &w = node->world_;
			centre = Point3((w * mesh->boundsCenter()).getXYZ());
			radius = mesh->boundsRadius() * maxScale(w);
		}
		if (!frustum.intersectsSphere(centre, radius)) {
			++stats_.culled;
		} else if (drawCount_ >= maxDraws_ || rows > paletteRows_ - paletteUsed_) {
			++stats_.dropped;
		} else {
			// Camera looks down -Z: view-space depth is -z.
			const f32 depth = -static_cast<f32>((view * centre).getZ());
			DrawItem &d = draws_[drawCount_++];
			switch (mat->blend) {
			case BlendMode::AlphaTest:
				d.layer = LayerAlphaTest;
				break;
			case BlendMode::AlphaBlend:
			case BlendMode::Additive:
				d.layer = LayerBlended;
				break;
			default:
				d.layer = LayerOpaque;
				break;
			}
			d.key = d.layer == LayerBlended ? makeBackToFrontKey(depth)
											: makeKey(mat->shader->id(), mat->id(), depth);
			d.node = node;
			d.centre[0] = centre.getX();
			d.centre[1] = centre.getY();
			d.centre[2] = centre.getZ();
			d.radius = radius;
			d.palette = paletteUsed_;
			d.jointCount = rows / 3;
			d.deferred = deferredFrame_ && d.layer != LayerBlended && mat->shader->standardParams().readsLightBuffer();
			if (skinned) {
				writePalette(node, *mesh, palette_ + paletteUsed_);
				paletteUsed_ += rows;
				++stats_.skinned;
				stats_.joints += d.jointCount;
			}
		}
	}

	for (const SceneNode *c = node->firstChild_; c; c = c->nextSibling_)
		collect(c, frustum, view);
}

// A skinned vertex is a weighted blend of where its joints' poses put it, and joint k's pose puts it within
// radius_k * scale of the joint's position: the sphere around those balls holds the mesh.
void Scene::skinBounds(const SceneNode *node, const Mesh &mesh, Point3 &centre, f32 &radius)
{
	Vector3 lo(1e30f), hi(-1e30f);
	for (u32 k = 0; k < mesh.jointCount(); ++k) {
		const SceneNode *joint = node->skin_[mesh.joint(k).node];
		const Matrix4 &w = joint ? joint->world_ : node->world_;
		const Vector3 r(mesh.joint(k).radius * maxScale(w));
		lo = minPerElem(lo, w.getTranslation() - r);
		hi = maxPerElem(hi, w.getTranslation() + r);
	}
	const Vector3 c = (lo + hi) * 0.5f;
	f32 extent = 0.0f;
	for (u32 k = 0; k < mesh.jointCount(); ++k) {
		const SceneNode *joint = node->skin_[mesh.joint(k).node];
		const Matrix4 &w = joint ? joint->world_ : node->world_;
		extent = std::max(extent, static_cast<f32>(length(w.getTranslation() - c)) + mesh.joint(k).radius * maxScale(w));
	}
	centre = Point3(c);
	radius = extent;
}

// Joint k's matrix takes a vertex from the mesh's bind pose to where the joint's current pose
// puts it, in the space of the mesh's node (whose transform the shader applies after it):
// inverse(node world) * joint world * inverse bind. Three rows each, as the shader reads them.
// Without the joint nodes: the identity, the bind pose.
void Scene::writePalette(const SceneNode *node, const Mesh &mesh, Vector4 *rows)
{
	const Matrix4 toNode = node->skin_ ? affineInverse(node->world_) : Matrix4::identity();
	for (u32 k = 0; k < mesh.jointCount(); ++k, rows += 3) {
		const MeshJoint &j = mesh.joint(k);
		const SceneNode *joint = node->skin_ ? node->skin_[j.node] : nullptr;
		const Matrix4 m = transpose(joint ? toNode * joint->world_ * j.inverseBind : Matrix4::identity());
		rows[0] = m.getCol0();
		rows[1] = m.getCol1();
		rows[2] = m.getCol2();
	}
}

void Scene::render(Renderer &renderer, const Camera &camera)
{
	if (!nodes_ || !renderer.initialized())
		return;

	updateTransforms();

	const u32 nodes = stats_.nodes;
	stats_ = SceneStats();
	stats_.nodes = nodes;
	stats_.gpuGBufferMs = renderer.gpuMs(kGpuMarkScene, kGpuMarkGBuffer);
	stats_.gpuLightsMs = renderer.gpuMs(kGpuMarkGBuffer, kGpuMarkLights);
	stats_.gpuShadingMs = renderer.gpuMs(kGpuMarkLights, kGpuMarkSceneEnd);
	if (stats_.gpuShadingMs < 0.0f)
		stats_.gpuShadingMs = renderer.gpuMs(kGpuMarkScene, kGpuMarkSceneEnd);
	stats_.gpuTotalMs = renderer.gpuMs(kGpuMarkScene, kGpuMarkSceneEnd);
	renderer.gpuMark(kGpuMarkScene);

	const Matrix4 view = camera.view();
	const Frustum frustum(camera.projection() * view);
	prepareLights(camera, view);
	deferredFrame_ = lightingMode_ == LightingMode::Deferred && deferred_.ready;

	drawCount_ = 0;
	paletteUsed_ = 0;
	for (const SceneNode *n = firstRoot_; n; n = n->nextSibling_)
		collect(n, frustum, view);

	std::sort(draws_, draws_ + drawCount_,
			  [](const DrawItem &a, const DrawItem &b) { return a.layer != b.layer ? a.layer < b.layer : a.key < b.key; });

	if (deferredFrame_) {
		drawGBuffer(renderer, camera);
		renderer.gpuMark(kGpuMarkGBuffer);
		if (stats_.gbufferDraws)
			drawDeferredLights(renderer, camera, frustum);
		renderer.gpuMark(kGpuMarkLights);
		// The base pass redraws the G-buffer's surfaces with the same vertex programs: equal depth.
		rsxSetDepthFunc(renderer.context(), GCM_LEQUAL);
	}
	drawQueue(renderer, camera);
	if (deferredFrame_)
		rsxSetDepthFunc(renderer.context(), GCM_LESS);
	stats_.drawn = drawCount_;
	drawLightPasses(renderer, camera, frustum);
	renderer.gpuMark(kGpuMarkSceneEnd);
}

Result Scene::initDeferred(Renderer &renderer)
{
	if (!nodes_ || !renderer.initialized())
		return Result::ErrNotInitialized;
	if (deferred_.ready)
		return Result::Ok;
	Deferred &d = deferred_;
	const u32 w = renderer.width(), h = renderer.height(), pitch = renderer.surfacePitch();
	// Tiled, on banks apart from colour (0) and depth (2): the light pass reads the normal target
	// and depth while it writes the light buffer.
	Result r = d.normal.createRenderTarget(w, h, pitch, true, 1);
	if (ok(r)) r = d.lightBuffer.createRenderTarget(w, h, pitch, true, 3);
	if (ok(r))
		printf("nucleus: deferred lighting, render targets %s\n",
			   d.normal.tiled() && d.lightBuffer.tiled() ? "tiled" : "linear (no tile region)");
	if (ok(r)) r = BuiltinShaders::load(d.gbuffer[0], BuiltinShaders::Id::GBuffer);
	if (ok(r)) r = BuiltinShaders::load(d.gbuffer[1], BuiltinShaders::Id::GBufferAlpha);
	if (ok(r)) r = BuiltinShaders::load(d.gbuffer[2], BuiltinShaders::Id::GBufferSkinned);
	if (ok(r)) r = BuiltinShaders::load(d.gbuffer[3], BuiltinShaders::Id::GBufferAlphaSkinned);
	if (ok(r)) r = BuiltinShaders::load(d.lightShader, BuiltinShaders::Id::DeferredLight);
	if (ok(r)) {
		Vertex v[4] = {};
		const f32 corners[4][2] = { { -1.0f, -1.0f }, { 1.0f, -1.0f }, { 1.0f, 1.0f }, { -1.0f, 1.0f } };
		for (u32 i = 0; i < 4; ++i) {
			v[i].position[0] = corners[i][0];
			v[i].position[1] = corners[i][1];
		}
		const u16 indices[6] = { 0, 1, 2, 0, 2, 3 };
		r = d.quad.create(v, 4, indices, 6);
	}
	if (ok(r)) {
		d.normalUnit = d.lightShader.textureUnit("normalBuffer");
		d.depthUnit = d.lightShader.textureUnit("depthBuffer");
		if (d.normalUnit < 0 || d.depthUnit < 0)
			r = Result::ErrInvalidData;
	}
	if (!ok(r)) {
		releaseDeferred();
		return r;
	}
	d.ready = true;
	return Result::Ok;
}

void Scene::releaseDeferred()
{
	Deferred &d = deferred_;
	d.normal.release();
	d.lightBuffer.release();
	for (ShaderProgram &s : d.gbuffer)
		s.release();
	d.lightShader.release();
	d.quad.release();
	d.normalUnit = d.depthUnit = -1;
	d.ready = false;
}

Result Scene::setLightingMode(LightingMode mode)
{
	if (mode == LightingMode::Deferred && !deferred_.ready)
		return Result::ErrNotInitialized;
	lightingMode_ = mode;
	return Result::Ok;
}

// G-buffer pass: the deferred draws (opaque, then alpha-tested) into the normal target and the
// frame's depth buffer, which keeps 1 (the far plane) where nothing was drawn.
void Scene::drawGBuffer(Renderer &renderer, const Camera &camera)
{
	gcmContextData *ctx = renderer.context();
	const Matrix4 view = camera.view();
	const Matrix4 projection = camera.projection();
	const u64 frame = renderer.frameIndex();
	renderer.setRenderTarget(deferred_.normal);
	renderer.clearTarget(0xff808080u);	// normal (0, 0, 0): no surface

	const ShaderProgram *boundShader = nullptr;
	const Material *boundMaterial = nullptr;
	MaterialState state;
	for (u32 i = 0; i < drawCount_; ++i) {
		const DrawItem &item = draws_[i];
		if (item.layer == LayerBlended)
			break;	// sorted last
		if (!item.deferred)
			continue;
		const Material &mat = *item.node->material_;
		ShaderProgram *shader = &deferred_.gbuffer[(item.layer == LayerAlphaTest ? 1 : 0) + (item.jointCount ? 2 : 0)];
		applyAlphaTest(ctx, alphaTestCutoff(mat), state);
		applyCulling(renderer, mat.doubleSided, state);
		if (shader != boundShader) {
			shader->setFrame(frame);
			uploadLights(ctx, *shader);
			shader->bind(ctx);
			boundShader = shader;
			boundMaterial = nullptr;
		}
		drawItem(ctx, *shader, item, view, projection, boundMaterial, renderer);
		++stats_.gbufferDraws;
	}
	resetMaterialState(renderer, state);
	renderer.setBackBufferTarget();
}

// Light pass: every point light in view adds its light to the G-buffer's pixels inside its
// screen rectangle whose depth lies within the light sphere's depth range (the depth bounds
// test rejects the rest, sky included, before the fragment program runs). Depth writes off:
// the depth buffer is also read as a texture, and says where each pixel's surface is.
void Scene::drawDeferredLights(Renderer &renderer, const Camera &camera, const Frustum &frustum)
{
	gcmContextData *ctx = renderer.context();
	const Matrix4 view = camera.view();
	const Matrix4 projection = camera.projection();
	Deferred &d = deferred_;
	renderer.setRenderTarget(d.lightBuffer);
	renderer.clearTarget(0);
	renderer.invalidateTextureCache();	// the G-buffer was just drawn

	// Depth test on but always passing: the depth unit runs, so the depth bounds test applies.
	rsxSetDepthFunc(ctx, GCM_ALWAYS);
	rsxSetDepthWriteEnable(ctx, GCM_FALSE);
	rsxSetDepthBoundsTestEnable(ctx, GCM_TRUE);
	rsxSetBlendFunc(ctx, GCM_ONE, GCM_ONE, GCM_ONE, GCM_ONE);
	rsxSetBlendEquation(ctx, GCM_FUNC_ADD, GCM_FUNC_ADD);
	rsxSetBlendEnable(ctx, GCM_TRUE);
	rsxSetCullFaceEnable(ctx, GCM_FALSE);

	ShaderProgram &shader = d.lightShader;
	shader.setFrame(renderer.frameIndex());
	uploadLights(ctx, shader);
	shader.bind(ctx);
	d.normal.bind(renderer, static_cast<u32>(d.normalUnit));
	renderer.bindDepthTexture(static_cast<u32>(d.depthUnit));
	const ShaderProgram::StandardParams &p = shader.standardParams();

	for (u32 li = 0; li < kMaxPointLights; ++li) {
		const PointLight &light = lighting_.points[li];
		if (!light.enabled || light.range <= 0.0f)
			continue;
		Point3 world = light.position;
		if (light.node)
			world = Point3((light.node->worldMatrix() * light.position).getXYZ());
		if (!frustum.intersectsSphere(world, light.range))
			continue;
		const Vector3 viewPos = (view * world).getXYZ();
		ScissorRect rect;
		if (!lightScissor(viewPos, light.range, projection, camera.zNear(), renderer.width(), renderer.height(),
						  rect))
			continue;
		f32 position[4], color[4];
		setVector(position, viewPos, 1.0f / (light.range * light.range));
		setColor(color, light.color, light.intensity);
		shader.setVertexConst(ctx, p.lightPosition, position);
		shader.setVertexConst(ctx, p.lightColor, color);
		// Depth buffer values of the sphere's nearest and farthest view z (nearest clamped to the
		// near plane): d(z) = 0.5 * (P22 * z + P23) / -z + 0.5.
		const f32 p22 = projection.getCol2().getZ(), p23 = projection.getCol3().getZ();
		const f32 zNear = fminf(viewPos.getZ() + light.range, -camera.zNear());
		const f32 zFar = viewPos.getZ() - light.range;
		const f32 dNear = 0.5f * (p22 * zNear + p23) / -zNear + 0.5f;
		const f32 dFar = fminf(0.5f * (p22 * zFar + p23) / -zFar + 0.5f, 1.0f);
		rsxSetDepthBounds(ctx, fmaxf(dNear, 0.0f), dFar);
		renderer.setScissor(rect.x, rect.y, rect.w, rect.h);
		d.quad.draw(renderer);
		++stats_.deferredLights;
	}

	rsxSetBlendEnable(ctx, GCM_FALSE);
	rsxSetDepthBoundsTestEnable(ctx, GCM_FALSE);
	rsxSetDepthWriteEnable(ctx, GCM_TRUE);
	rsxSetDepthFunc(ctx, GCM_LESS);
	renderer.setCullMode(renderer.cullMode());
	renderer.resetScissor();
	renderer.setBackBufferTarget();
	renderer.invalidateTextureCache();	// the light buffer was just drawn
}

void Scene::prepareLights(const Camera &camera, const Matrix4 &view)
{
	FrameLights &f = frameLights_;
	const Matrix4 projection = camera.projection();
	// Depth buffer value d = 0.5 * (P22 * z + P23) / -z + 0.5 at view z, so view distance
	// -z = (P23 / 2) / (d + (P22 - 1) / 2).
	f.deferredParams[0] = projection.getCol0().getX();
	f.deferredParams[1] = projection.getCol1().getY();
	f.deferredParams[2] = (projection.getCol2().getZ() - 1.0f) * 0.5f;
	f.deferredParams[3] = projection.getCol3().getZ() * 0.5f;
	setColor(f.ambient, lighting_.ambient, 1.0f);

	// Shaders want the direction towards the light; a zero direction would make NaNs.
	const DirectionalLight &d = lighting_.directional;
	const Vector3 toLight = view.getUpper3x3() * -d.direction;
	if (d.enabled && lengthSqr(toLight) > 1e-12f) {
		setVector(f.dirDirection, normalize(toLight), 0.0f);
		setColor(f.dirColor, d.color, d.intensity);
	} else {
		setVector(f.dirDirection, Vector3::zAxis(), 0.0f);
		setColor(f.dirColor, Colors::Black, 0.0f);
	}
}

void Scene::uploadLights(gcmContextData *ctx, const ShaderProgram &shader) const
{
	const ShaderProgram::StandardParams &p = shader.standardParams();
	const FrameLights &f = frameLights_;
	shader.setFragmentConst(ctx, p.ambientColor, f.ambient);
	shader.setFragmentConst(ctx, p.dirLightDirection, f.dirDirection);
	shader.setFragmentConst(ctx, p.dirLightColor, f.dirColor);
	shader.setFragmentConst(ctx, p.deferredParams, f.deferredParams);
}

void Scene::drawItem(gcmContextData *ctx, ShaderProgram &shader, const DrawItem &item, const Matrix4 &view,
					 const Matrix4 &projection, const Material *&boundMaterial, Renderer &renderer) const
{
	const SceneNode *node = item.node;
	const Material *mat = node->material_;
	const ShaderProgram::StandardParams &p = shader.standardParams();
	if (mat != boundMaterial) {
		const Color &d = mat->diffuse;
		const Color &s = mat->specular;
		shader.setVertexConst(ctx, p.materialDiffuse, Vector4(d.r, d.g, d.b, d.a));
		shader.setVertexConst(ctx, p.materialSpecular, Vector4(s.r, s.g, s.b, mat->shininess));
		if (p.uvTransform)
			shader.setVertexConst(ctx, p.uvTransform, mat->uvTransform);
		if (p.diffuseMap >= 0) {
			const Texture *map = mat->diffuseMap && mat->diffuseMap->valid() ? mat->diffuseMap : &white_;
			map->bind(renderer, static_cast<u32>(p.diffuseMap));
		}
		if (p.lightBuffer >= 0)
			(item.deferred ? deferred_.lightBuffer : black_).bind(renderer, static_cast<u32>(p.lightBuffer));
		boundMaterial = mat;
	}
	if (item.jointCount)
		shader.setVertexConstArray(ctx, p.joints, palette_ + item.palette, item.jointCount * 3);

	const Matrix4 &world = node->world_;
	const Matrix4 modelView = view * world;
	shader.setVertexConst(ctx, p.modelViewProj, projection * modelView);
	if (p.modelView)
		shader.setVertexConst(ctx, p.modelView, modelView);
	if (p.model)
		shader.setVertexConst(ctx, p.model, world);
	if (p.normalMatrix) {
		const Matrix3 n = transpose(inverse(modelView.getUpper3x3()));
		shader.setVertexConst(ctx, p.normalMatrix, Matrix4(n, Vector3(0.0f)));
	}

	node->mesh_->draw(renderer);
}

void Scene::drawQueue(Renderer &renderer, const Camera &camera)
{
	gcmContextData *ctx = renderer.context();
	const Matrix4 view = camera.view();
	const Matrix4 projection = camera.projection();

	const u64 frame = renderer.frameIndex();
	const ShaderProgram *boundShader = nullptr;
	const Material *boundMaterial = nullptr;
	MaterialState state;

	for (u32 i = 0; i < drawCount_; ++i) {
		const Material &mat = *draws_[i].node->material_;
		ShaderProgram *shader = mat.shader;

		if (mat.blend != state.blend) {
			applyBlend(ctx, mat.blend);
			state.blend = mat.blend;
		}
		applyAlphaTest(ctx, alphaTestCutoff(mat), state);
		applyCulling(renderer, mat.doubleSided, state);

		// Draws are sorted by shader, so each shader is bound once per frame: patch its
		// per-frame fragment constants into this frame's ucode copy, then load it.
		if (shader != boundShader) {
			shader->setFrame(frame);
			if (shader->standardParams().usesLighting())
				uploadLights(ctx, *shader);
			shader->bind(ctx);
			boundShader = shader;
			boundMaterial = nullptr;	// constants are per program: re-send the material
		}
		drawItem(ctx, *shader, draws_[i], view, projection, boundMaterial, renderer);
	}
	resetMaterialState(renderer, state);
}

void Scene::applyBlend(gcmContextData *ctx, BlendMode blend)
{
	switch (blend) {
	case BlendMode::AlphaBlend:
		rsxSetBlendFunc(ctx, GCM_SRC_ALPHA, GCM_ONE_MINUS_SRC_ALPHA, GCM_ZERO, GCM_ONE);
		rsxSetBlendEquation(ctx, GCM_FUNC_ADD, GCM_FUNC_ADD);
		rsxSetBlendEnable(ctx, GCM_TRUE);
		rsxSetDepthWriteEnable(ctx, GCM_FALSE);
		break;
	case BlendMode::Additive:
		rsxSetBlendFunc(ctx, GCM_SRC_ALPHA, GCM_ONE, GCM_ZERO, GCM_ONE);
		rsxSetBlendEquation(ctx, GCM_FUNC_ADD, GCM_FUNC_ADD);
		rsxSetBlendEnable(ctx, GCM_TRUE);
		rsxSetDepthWriteEnable(ctx, GCM_FALSE);
		break;
	default:	// Opaque, AlphaTest
		rsxSetBlendEnable(ctx, GCM_FALSE);
		rsxSetDepthWriteEnable(ctx, GCM_TRUE);
		break;
	}
}

// Fixed-function alpha test on the fragment program's output alpha: no shader variants.
void Scene::applyAlphaTest(gcmContextData *ctx, f32 cutoff, MaterialState &state)
{
	u32 ref = 0;	// 0: test off
	if (cutoff >= 0.0f) {
		const f32 c = cutoff > 1.0f ? 1.0f : cutoff;
		ref = static_cast<u32>(c * 255.0f + 0.5f) + 1;	// + 1: 0 stays "off"
	}
	if (ref == state.alphaRef)
		return;
	if (ref == 0) {
		rsxSetAlphaTestEnable(ctx, GCM_FALSE);
	} else {
		rsxSetAlphaFunc(ctx, GCM_GEQUAL, ref - 1);
		if (state.alphaRef == 0)
			rsxSetAlphaTestEnable(ctx, GCM_TRUE);
	}
	state.alphaRef = ref;
}

void Scene::applyCulling(Renderer &renderer, bool doubleSided, MaterialState &state)
{
	if (doubleSided == state.doubleSided)
		return;
	if (doubleSided)
		rsxSetCullFaceEnable(renderer.context(), GCM_FALSE);
	else
		renderer.setCullMode(renderer.cullMode());	// re-applies the renderer's culling
	state.doubleSided = doubleSided;
}

void Scene::resetMaterialState(Renderer &renderer, MaterialState &state)
{
	gcmContextData *ctx = renderer.context();
	if (state.blend != BlendMode::Opaque && state.blend != BlendMode::AlphaTest)
		applyBlend(ctx, BlendMode::Opaque);
	applyAlphaTest(ctx, -1.0f, state);
	applyCulling(renderer, false, state);
	state.blend = BlendMode::Opaque;
}

void Scene::drawLightPasses(Renderer &renderer, const Camera &camera, const Frustum &frustum)
{
	gcmContextData *ctx = renderer.context();
	const Matrix4 view = camera.view();
	const Matrix4 projection = camera.projection();
	const u64 frame = renderer.frameIndex();
	bool passState = false;
	MaterialState state;	// alpha test and culling follow the material; blend stays additive

	for (u32 li = 0; li < kMaxPointLights; ++li) {
		const PointLight &light = lighting_.points[li];
		if (!light.enabled || light.range <= 0.0f)
			continue;
		Point3 world = light.position;
		if (light.node)
			world = Point3((light.node->worldMatrix() * light.position).getXYZ());
		if (!frustum.intersectsSphere(world, light.range))
			continue;
		const Vector3 viewPos = (view * world).getXYZ();
		ScissorRect rect;
		if (!lightScissor(viewPos, light.range, projection, camera.zNear(), renderer.width(), renderer.height(),
						  rect))
			continue;

		f32 position[4], color[4];
		setVector(position, viewPos, 1.0f / (light.range * light.range));
		setColor(color, light.color, light.intensity);
		const f32 lx = world.getX(), ly = world.getY(), lz = world.getZ();

		const ShaderProgram *boundShader = nullptr;
		const Material *boundMaterial = nullptr;
		u32 lightDraws = 0;
		for (u32 i = 0; i < drawCount_; ++i) {
			const DrawItem &item = draws_[i];
			if (item.layer == LayerBlended)
				break;	// sorted last; blended objects get no point light passes
			if (item.deferred)
				continue;	// lit from the light buffer
			ShaderProgram *shader = item.node->material_->lightShader;
			if (!shader || !shader->valid() || !shader->standardParams().usesPointLight())
				continue;
			const f32 dx = item.centre[0] - lx, dy = item.centre[1] - ly, dz = item.centre[2] - lz;
			const f32 reach = light.range + item.radius;
			if (dx * dx + dy * dy + dz * dz >= reach * reach)
				continue;

			if (!passState) {
				// Add light onto what the base pass left visible; keep alpha.
				rsxSetBlendFunc(ctx, GCM_ONE, GCM_ONE, GCM_ZERO, GCM_ONE);
				rsxSetBlendEquation(ctx, GCM_FUNC_ADD, GCM_FUNC_ADD);
				rsxSetBlendEnable(ctx, GCM_TRUE);
				rsxSetDepthWriteEnable(ctx, GCM_FALSE);
				rsxSetDepthFunc(ctx, GCM_LEQUAL);
				passState = true;
			}
			if (lightDraws == 0)
				renderer.setScissor(rect.x, rect.y, rect.w, rect.h);
			applyAlphaTest(ctx, alphaTestCutoff(*item.node->material_), state);
			applyCulling(renderer, item.node->material_->doubleSided, state);
			if (shader != boundShader) {
				// Constant registers are per program layout: set the light after each load.
				shader->setFrame(frame);
				shader->bind(ctx);
				const ShaderProgram::StandardParams &p = shader->standardParams();
				shader->setVertexConst(ctx, p.lightPosition, position);
				shader->setVertexConst(ctx, p.lightColor, color);
				boundShader = shader;
				boundMaterial = nullptr;
			}
			drawItem(ctx, *shader, item, view, projection, boundMaterial, renderer);
			++lightDraws;
		}
		if (lightDraws) {
			++stats_.lightPasses;
			stats_.lightDraws += lightDraws;
		}
	}

	if (passState) {
		applyAlphaTest(ctx, -1.0f, state);
		applyCulling(renderer, false, state);
		rsxSetBlendEnable(ctx, GCM_FALSE);
		rsxSetDepthWriteEnable(ctx, GCM_TRUE);
		rsxSetDepthFunc(ctx, GCM_LESS);
		renderer.resetScissor();
	}
}

} // namespace nucleus
