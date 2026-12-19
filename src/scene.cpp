#include <nucleus/scene.hpp>

#include <malloc.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <new>

#include <nucleus/camera.hpp>
#include <nucleus/frustum.hpp>
#include <nucleus/material.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/renderer.hpp>
#include <nucleus/shader.hpp>

namespace nucleus {

namespace {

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

Result Scene::init(u32 maxNodes, u32 maxDraws)
{
	if (nodes_)
		return Result::ErrAlreadyInitialized;
	if (maxNodes == 0 || maxDraws == 0)
		return Result::ErrInvalidArgument;

	nodes_ = static_cast<SceneNode *>(memalign(kNodeAlignment, maxNodes * sizeof(SceneNode)));
	draws_ = static_cast<DrawItem *>(malloc(maxDraws * sizeof(DrawItem)));
	if (!nodes_ || !draws_) {
		free(nodes_);
		free(draws_);
		nodes_ = nullptr;
		draws_ = nullptr;
		return Result::ErrOutOfMemory;
	}

	const u32 white = 0xffffffffu;
	TextureOptions whiteOptions;
	whiteOptions.mipmaps = false;
	Result r = white_.create(&white, 1, 1, whiteOptions);
	if (!ok(r)) {
		free(nodes_);
		free(draws_);
		nodes_ = nullptr;
		draws_ = nullptr;
		return r;
	}

	capacity_ = maxNodes;
	maxDraws_ = maxDraws;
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
	white_.release();
	nodes_ = nullptr;
	draws_ = nullptr;
	capacity_ = 0;
	maxDraws_ = 0;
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
		const Matrix4 &w = node->world_;
		const Point3 centre = Point3((w * mesh->boundsCenter()).getXYZ());
		const f32 radius = mesh->boundsRadius() * maxScale(w);
		if (!frustum.intersectsSphere(centre, radius)) {
			++stats_.culled;
		} else if (drawCount_ >= maxDraws_) {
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
		}
	}

	for (const SceneNode *c = node->firstChild_; c; c = c->nextSibling_)
		collect(c, frustum, view);
}

void Scene::render(Renderer &renderer, const Camera &camera)
{
	if (!nodes_ || !renderer.initialized())
		return;

	updateTransforms();

	const u32 nodes = stats_.nodes;
	stats_ = SceneStats();
	stats_.nodes = nodes;

	const Matrix4 view = camera.view();
	const Frustum frustum(camera.projection() * view);
	prepareLights(view);

	drawCount_ = 0;
	for (const SceneNode *n = firstRoot_; n; n = n->nextSibling_)
		collect(n, frustum, view);

	std::sort(draws_, draws_ + drawCount_,
			  [](const DrawItem &a, const DrawItem &b) { return a.layer != b.layer ? a.layer < b.layer : a.key < b.key; });

	drawQueue(renderer, camera);
	stats_.drawn = drawCount_;
	drawLightPasses(renderer, camera, frustum);
}

void Scene::prepareLights(const Matrix4 &view)
{
	FrameLights &f = frameLights_;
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
		boundMaterial = mat;
	}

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
