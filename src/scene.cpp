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

// Largest axis scale of a matrix's upper 3x3, to grow bounding spheres.
f32 maxScale(const Matrix4 &m)
{
	const f32 sx = lengthSqr(m.getCol0().getXYZ());
	const f32 sy = lengthSqr(m.getCol1().getXYZ());
	const f32 sz = lengthSqr(m.getCol2().getXYZ());
	return sqrtf(std::max(sx, std::max(sy, sz)));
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
			draws_[drawCount_].key = makeKey(mat->shader->id(), mat->id(), depth);
			draws_[drawCount_].node = node;
			++drawCount_;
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

	drawCount_ = 0;
	for (const SceneNode *n = firstRoot_; n; n = n->nextSibling_)
		collect(n, frustum, view);

	std::sort(draws_, draws_ + drawCount_,
			  [](const DrawItem &a, const DrawItem &b) { return a.key < b.key; });

	drawQueue(renderer, camera);
	stats_.drawn = drawCount_;
}

void Scene::drawQueue(Renderer &renderer, const Camera &camera)
{
	gcmContextData *ctx = renderer.context();
	const Matrix4 view = camera.view();
	const Matrix4 projection = camera.projection();

	const ShaderProgram *boundShader = nullptr;
	const Material *boundMaterial = nullptr;

	for (u32 i = 0; i < drawCount_; ++i) {
		const SceneNode *node = draws_[i].node;
		const Material *mat = node->material_;
		const ShaderProgram *shader = mat->shader;
		const ShaderProgram::StandardParams &p = shader->standardParams();

		if (shader != boundShader) {
			shader->bind(ctx);
			boundShader = shader;
			boundMaterial = nullptr;	// constants are per program: re-send the material
		}
		if (mat != boundMaterial) {
			const Color &d = mat->diffuse;
			const Color &s = mat->specular;
			shader->setVertexConst(ctx, p.materialDiffuse, Vector4(d.r, d.g, d.b, d.a));
			shader->setVertexConst(ctx, p.materialSpecular, Vector4(s.r, s.g, s.b, mat->shininess));
			boundMaterial = mat;
		}

		const Matrix4 &world = node->world_;
		const Matrix4 modelView = view * world;
		shader->setVertexConst(ctx, p.modelViewProj, projection * modelView);
		if (p.modelView)
			shader->setVertexConst(ctx, p.modelView, modelView);
		if (p.model)
			shader->setVertexConst(ctx, p.model, world);
		if (p.normalMatrix) {
			const Matrix3 n = transpose(inverse(modelView.getUpper3x3()));
			shader->setVertexConst(ctx, p.normalMatrix, Matrix4(n, Vector3(0.0f)));
		}

		node->mesh_->draw(renderer);
	}
}

} // namespace nucleus
