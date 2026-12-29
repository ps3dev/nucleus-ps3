#include <nucleus/scene.hpp>

#include <errno.h>
#include <stdio.h>

#include <malloc.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <new>

#include <nucleus/builtin_jobs.hpp>
#include <nucleus/builtin_shaders.hpp>
#include <nucleus/camera.hpp>
#include <nucleus/decal.hpp>
#include <nucleus/frustum.hpp>
#include <nucleus/material.hpp>
#include <nucleus/mesh.hpp>
#include <nucleus/particles.hpp>
#include <nucleus/primitives.hpp>
#include <nucleus/renderer.hpp>
#include <nucleus/shader.hpp>
#include <nucleus/spu/label_job.h>
#include "light_params.h"

namespace nucleus {

namespace {

// A float in 0..1 as a half float's bits (rounded to nearest; denormals flushed to 0).
u32 halfBits(f32 v)
{
	union { f32 f; u32 u; } x = { v };
	const s32 e = static_cast<s32>((x.u >> 23) & 0xff) - 127 + 15;
	if (v <= 0.0f || e <= 0)
		return 0;
	return (static_cast<u32>(e) << 10) + (((x.u & 0x7fffff) + 0x1000) >> 13);	// a carry rounds into the exponent
}

// Renderer GPU marks of render()'s passes (see SceneStats::gpu*).
constexpr u32 kGpuMarkScene = 1;
constexpr u32 kGpuMarkGBuffer = 2;
constexpr u32 kGpuMarkLights = 3;
constexpr u32 kGpuMarkSceneEnd = 4;
constexpr u32 kGpuMarkCopy = 5;	// DeferredSpu: G-buffer drawn, its copy into main memory starts
constexpr u32 kGpuMarkShadows = 6;	// the shadow map drawn
constexpr u32 kGpuMarkBase = 10;	// the opaque objects drawn, the forward light passes start
constexpr u32 kGpuMarkParticles = 11;	// the particles start (they end at kGpuMarkSceneEnd)
constexpr u32 kGpuMarkPasses = 14;	// the light passes drawn, the decals start
constexpr u32 kGpuMarkDecals = 15;	// the decals drawn

// Against surfaces shadowing themselves: the receivers look up their position moved along the
// normal by this many texels of their cascade, the casters draw with slope-scaled polygon offset.
constexpr f32 kShadowNormalOffset = 1.5f;
// Shadow cascades mix over this part of the distance before a split (nucleus_lit.fcg).
constexpr f32 kShadowMix = 0.2f;
constexpr f32 kShadowSlope = 1.5f;
constexpr f32 kShadowUnits = 4.0f;

// DeferredSpu: the GPU writes kLabelGBufferReady once the G-buffer copy landed (a job waits
// until it reaches the frame's value, frameIndex + 1); the light job that finishes the frame
// writes kLabelLightsDone + frameIndex % 2, which the GPU waits for exactly. Frame N + 1's jobs
// can finish before the GPU reaches frame N's wait (it draws frame N + 1's G-buffer first), so
// each light buffer has its own.
constexpr u32 kLabelGBufferReady = Renderer::kEngineLabelFirst;
constexpr u32 kLabelLightsDone = Renderer::kEngineLabelFirst + 1;	// + light buffer (frameIndex % 2)
// The light and AO jobs' queue groups, one per frame in flight: a label job in the group waits for
// kLabelGBufferReady, then a barrier, then the jobs. So one SPU waits, not all of them.
constexpr u32 kGroupLights = 5;		// + frameIndex % kLightSets
// A frame's input for the light jobs: the lights, then the shadow maps of the first ones.
constexpr u32 kLightListBytes = NUCLEUS_LIGHT_MAX * sizeof(NucleusLight) +
									NUCLEUS_LIGHT_SHADOWS * sizeof(NucleusSpotShadow);
// The light jobs take tiles until none is left. An SPU keeps up to 3 jobs of the queue, the one it
// runs and 2 more: with 3 for each, every SPU finds one. Side work (Renderer::setSideWork) goes
// between two parts of the tiles, each with its jobs; its place counts this many as one AO job.
constexpr u32 kLightJobsPerSpu = 3;
constexpr u32 kTilesPerStep = 10;
// An AO job's scratch, at most (its band's rows follow): a job has MARS_JOB_LS_MAX (232.5 KB) for
// its program (11 KB), scratch and stack (8 KB). Fewer, taller bands load and shade fewer margin
// rows: 20 jobs of 27 rows at 960 x 1080.
constexpr u32 kAoScratchMax = 200 * 1024;
constexpr u32 kLightJobMaxPolls = 1000000;
// Spot masks: the cone's sides (a polygon around the circle: its radius grows by 1 / cos(pi / n)),
// widest half angle masked (wider spots go unmasked), and a margin on the length.
constexpr u32 kMaskSlices = 16;
constexpr f32 kMaskMaxAngle = 1.3f;
constexpr f32 kMaskMargin = 1.02f;	// about a second: the GPU should be there long before

#ifdef NUCLEUS_PROFILE
// A positive half float's bits (the light job's depth range) as a float; no infinities or NaNs.
f32 halfToFloat(u32 bits)
{
	const u32 e = (bits >> 10) & 31, m = bits & 1023;
	return e ? ldexpf(static_cast<f32>(m | 1024), static_cast<int>(e) - 25) : ldexpf(static_cast<f32>(m), -24);
}
#endif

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

// A light as the shaders take it, in view space.
struct ViewLight {
	Point3 world;		// position
	Vector3 viewPos;
	f32 position[4];	// xyz, w = 1 / range^2
	f32 spot[4];		// see NucleusLight::spot
	bool isSpot;
	Vector3 axis;		// spot lights: world direction (unit), half angle
	f32 outer;
	// The sphere holding what it lights: its own sphere, or for a spot light a smaller one
	// around the cone (the sector of its sphere).
	Point3 boundWorld;
	Vector3 boundView;
	f32 boundRadius;
};

// False when the light is off or what it lights is outside the frustum.
bool viewLight(const PointLight &light, const Matrix4 &view, const Frustum &frustum, ViewLight &out)
{
	if (!light.enabled || light.range <= 0.0f)
		return false;
	out.world = light.position;
	if (light.node)
		out.world = Point3((light.node->worldMatrix() * light.position).getXYZ());
	out.boundWorld = out.world;
	out.boundRadius = light.range;
	out.isSpot = false;
	out.outer = 0.0f;
	setVector(out.spot, Vector3(0.0f), 1.0f);
	const f32 outer = std::min(light.spotAngle, 3.14f);
	Vector3 axis = light.direction;
	if (light.node)
		axis = (light.node->worldMatrix() * Vector4(axis, 0.0f)).getXYZ();
	const f32 length2 = lengthSqr(axis);
	if (outer > 0.0f && length2 > 0.0f) {
		axis /= sqrtf(length2);
		const f32 cosOuter = cosf(outer);
		const f32 cosInner = cosf(outer * (1.0f - std::min(std::max(light.spotSoftness, 0.0f), 1.0f)));
		const f32 a = 1.0f / std::max(cosInner - cosOuter, 1e-4f);
		setVector(out.spot, (view * Vector4(axis, 0.0f)).getXYZ() * a, -cosOuter * a);
		out.isSpot = true;
		out.axis = axis;
		out.outer = outer;
		// The sector (apex, cap of radius range): up to 45 degrees the sphere through the apex
		// and the cap's rim, centre range / (2 cos) along the axis; wider, the one around the rim.
		if (cosOuter >= 0.70710678f) {
			const f32 t = light.range / (2.0f * cosOuter);
			out.boundWorld = out.world + axis * t;
			out.boundRadius = t;
		} else if (cosOuter > 0.0f) {
			out.boundWorld = out.world + axis * (light.range * cosOuter);
			out.boundRadius = light.range * sinf(outer);
		}
	}
	if (!frustum.intersectsSphere(out.boundWorld, out.boundRadius))
		return false;
	out.viewPos = (view * out.world).getXYZ();
	out.boundView = (view * out.boundWorld).getXYZ();
	setVector(out.position, out.viewPos, 1.0f / (light.range * light.range));
	return true;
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

// The same for a decal's box, exactly: its corners, and where its edges cross the near plane; a
// pixel wider on each side.
bool boxScissor(const Decal &decal, const Matrix4 &view, const Matrix4 &projection, f32 zNear, u32 width,
				u32 height, ScissorRect &rect)
{
	Vector3 corners[8];
	for (u32 i = 0; i < 8; ++i) {
		const Vector3 local(i & 1 ? 0.5f : -0.5f, i & 2 ? 0.5f : -0.5f, i & 4 ? 0.5f : -0.5f);
		corners[i] = (view * (decal.position + rotate(decal.orientation, mulPerElem(local, decal.size)))).getXYZ();
	}
	const f32 sx = projection.getCol0().getX(), sy = projection.getCol1().getY();
	f32 x0 = 1.0f, x1 = -1.0f, y0 = 1.0f, y1 = -1.0f;	// the frame's edges when nothing is in front
	const auto add = [&](const Vector3 &p) {
		const f32 d = 1.0f / -static_cast<f32>(p.getZ());
		const f32 x = static_cast<f32>(p.getX()) * sx * d, y = static_cast<f32>(p.getY()) * sy * d;
		x0 = std::min(x0, x);
		x1 = std::max(x1, x);
		y0 = std::min(y0, y);
		y1 = std::max(y1, y);
	};
	for (u32 i = 0; i < 8; ++i) {
		const f32 zi = -static_cast<f32>(corners[i].getZ()) - zNear;	// in front of the near plane: above 0
		if (zi >= 0.0f)
			add(corners[i]);
		for (u32 axis = 1; axis < 8; axis <<= 1) {
			if (i & axis)
				continue;
			const f32 zj = -static_cast<f32>(corners[i | axis].getZ()) - zNear;
			if ((zi < 0.0f) != (zj < 0.0f))
				add(corners[i] + (corners[i | axis] - corners[i]) * (zi / (zi - zj)));
		}
	}
	const f32 w = static_cast<f32>(width), h = static_cast<f32>(height);
	const f32 left = std::max(0.0f, floorf((x0 * 0.5f + 0.5f) * w) - 1.0f);
	const f32 right = std::min(w, ceilf((x1 * 0.5f + 0.5f) * w) + 1.0f);
	const f32 top = std::max(0.0f, floorf((0.5f - y1 * 0.5f) * h) - 1.0f);
	const f32 bottom = std::min(h, ceilf((0.5f - y0 * 0.5f) * h) + 1.0f);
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
	casters_ = static_cast<DrawItem *>(malloc(maxDraws * sizeof(DrawItem)));
	palette_ = maxSkinJoints ? static_cast<Vector4 *>(memalign(kNodeAlignment, maxSkinJoints * 3 * sizeof(Vector4)))
							 : nullptr;
	if (!nodes_ || !draws_ || !casters_ || (maxSkinJoints && !palette_)) {
		free(nodes_);
		free(draws_);
		free(casters_);
		free(palette_);
		nodes_ = nullptr;
		draws_ = nullptr;
		casters_ = nullptr;
		palette_ = nullptr;
		return Result::ErrOutOfMemory;
	}

	const u32 white = 0xffffffffu;
	TextureOptions whiteOptions;
	whiteOptions.mipmaps = false;
	const u32 black = 0;
	const u32 flat = 0xff8080ffu;	// A8R8G8B8: normal (0, 0, 1)
	const u32 red = 0x00ff0000u;	// weights (1, 0, 0, 0)
	Result r = white_.create(&white, 1, 1, whiteOptions);
	if (ok(r))
		r = black_.create(&black, 1, 1, whiteOptions);
	if (ok(r))
		r = flat_.create(&flat, 1, 1, whiteOptions);
	if (ok(r))
		r = red_.create(&red, 1, 1, whiteOptions);
	if (ok(r)) {
		static const u32 blackFace[4 * 4] = {};
		const u32 *const faces[6] = { blackFace, blackFace, blackFace, blackFace, blackFace, blackFace };
		r = blackCube_.createCube(faces, 4, whiteOptions);
	}
	if (!ok(r)) {
		white_.release();
		black_.release();
		flat_.release();
		red_.release();
		blackCube_.release();
		free(nodes_);
		free(draws_);
		free(casters_);
		free(palette_);
		nodes_ = nullptr;
		draws_ = nullptr;
		casters_ = nullptr;
		palette_ = nullptr;
		return r;
	}

	// The spot masks' cone and shader; without them the spots' passes go unmasked.
	maskReady_ = ok(Primitives::createCone(maskCone_, 1.0f, 1.0f, kMaskSlices)) &&
				 ok(BuiltinShaders::load(maskShader_, BuiltinShaders::Id::Unlit));
	if (!maskReady_) {
		maskCone_.release();
		maskShader_.release();
	}
	// The background quad and shader; without them a post-processing scene target is cleared whole.
	{
		Vertex v[4] = {};
		const f32 corners[4][2] = { { -1.0f, -1.0f }, { 1.0f, -1.0f }, { 1.0f, 1.0f }, { -1.0f, 1.0f } };
		for (u32 i = 0; i < 4; ++i) {
			v[i].position[0] = corners[i][0];
			v[i].position[1] = corners[i][1];
		}
		const u16 indices[6] = { 0, 1, 2, 0, 2, 3 };
		backgroundReady_ = ok(backgroundQuad_.create(v, 4, indices, 6)) &&
						   ok(BuiltinShaders::load(backgroundShader_, BuiltinShaders::Id::PostFill));
		if (!backgroundReady_) {
			backgroundQuad_.release();
			backgroundShader_.release();
		}
		skyReady_ = backgroundReady_ && ok(BuiltinShaders::load(skyShader_, BuiltinShaders::Id::Sky));
		if (skyReady_) {
			skyMatrix_ = skyShader_.vertexConst("skyMatrix");
			skyParams_ = skyShader_.vertexConst("skyParams");
			skyUnit_ = skyShader_.textureUnit("skyMap");
			skyReady_ = skyMatrix_ && skyParams_ && skyUnit_ >= 0;
		}
		if (!skyReady_)
			skyShader_.release();
	}
	// The decals' box and shader; without them there are no decals.
	if (!ok(Primitives::createCube(decalBox_)) ||
		!ok(loadDecalShader(decalShader_, static_cast<u32>(BuiltinShaders::Id::Decal)))) {
		decalBox_.release();
		decalShader_.program.release();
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
	decalCount_ = 0;
	particleCount_ = 0;
	for (u32 i = 0; i < kMaxParticleSystems; ++i)
		particles_[i] = nullptr;
	if (!nodes_)
		return;
	for (u32 i = 0; i < capacity_; ++i)
		nodes_[i].~SceneNode();
	free(nodes_);
	free(draws_);
	free(casters_);
	free(palette_);
	for (u32 i = 0; i < oneCascadeCount_; ++i)
		oneCascade_[i].program.release();
	oneCascadeCount_ = 0;
	white_.release();
	black_.release();
	flat_.release();
	red_.release();
	blackCube_.release();
	env_ = nullptr;
	maskCone_.release();
	maskShader_.release();
	maskReady_ = false;
	backgroundQuad_.release();
	backgroundShader_.release();
	backgroundReady_ = false;
	skyShader_.release();
	skyReady_ = false;
	sky_ = nullptr;
	decalBox_.release();
	decalShader_.program.release();
	releaseDeferred();
	releaseShadows();
	releaseSpotShadows();
	casters_ = nullptr;
	casterCount_ = 0;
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

void Scene::collect(const SceneNode *node, const Frustum &frustum, const Frustum *lightFrustum, const Matrix4 &view)
{
	if (!node->visible_)
		return;

	const Mesh *mesh = node->mesh_;
	const Material *mat = node->material_;
	if (mesh && mesh->valid() && mat && mat->shader && mat->shader->valid()) {
		NUCLEUS_STAT(++stats_.candidates);
		const ShaderProgram *base = baseShader(*mat);
		const bool skinned = mesh->skinned() && base->standardParams().skins();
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
		u8 layer;
		switch (mat->blend) {
		case BlendMode::AlphaTest:
			layer = LayerAlphaTest;
			break;
		case BlendMode::AlphaBlend:
		case BlendMode::Additive:
			layer = LayerBlended;
			break;
		default:
			layer = LayerOpaque;
			break;
		}
		const bool caster = mat->castShadows && layer != LayerBlended && casterCount_ < maxDraws_ &&
							((lightFrustum && lightFrustum->intersectsSphere(centre, radius)) ||
							 spotCaster(centre, radius));
		// Written once per frame for a skinned draw, also when it only casts a shadow.
		s32 palette = -1;
		auto writeSkin = [&]() -> bool {
			if (!skinned || palette >= 0)
				return true;
			if (rows > paletteRows_ - paletteUsed_)
				return false;
			palette = static_cast<s32>(paletteUsed_);
			writePalette(node, *mesh, palette_ + paletteUsed_);
			paletteUsed_ += rows;
			return true;
		};
		if (!frustum.intersectsSphere(centre, radius)) {
			NUCLEUS_STAT(++stats_.culled);
		} else if (drawCount_ >= maxDraws_ || !writeSkin()) {
			NUCLEUS_STAT(++stats_.dropped);
		} else {
			// Camera looks down -Z: view-space depth is -z.
			const f32 depth = -static_cast<f32>((view * centre).getZ());
			DrawItem &d = draws_[drawCount_++];
			d.layer = layer;
			d.jointCount = rows / 3;
			d.deferred = deferredFrame_ && d.layer != LayerBlended && base->standardParams().readsLightBuffer();
			d.relief = d.deferred ? underRelief(centre, radius) : 0;
			foreignCount_ += deferredFrame_ && layer != LayerBlended && !d.deferred;
			if (d.relief) {
				// Sorted by the shader it is drawn with.
				base = reliefShader(baseShader(*mat), d);
				NUCLEUS_STAT(++stats_.reliefDraws);
			}
			d.key = d.layer == LayerBlended ? makeBackToFrontKey(depth)
											: makeKey(base->id(), mat->id(), depth);
			d.node = node;
			d.centre[0] = centre.getX();
			d.centre[1] = centre.getY();
			d.centre[2] = centre.getZ();
			d.radius = radius;
			d.palette = palette < 0 ? 0 : static_cast<u32>(palette);
			if (skinned)
				NUCLEUS_STAT(++stats_.skinned; stats_.joints += d.jointCount);
		}
		if (caster && writeSkin()) {
			DrawItem &c = casters_[casterCount_++];
			c.layer = layer;
			c.key = makeKey(static_cast<u16>(skinned ? 1 : 0), mat->id(), 0.0f);
			c.node = node;
			c.centre[0] = centre.getX();
			c.centre[1] = centre.getY();
			c.centre[2] = centre.getZ();
			c.radius = radius;
			c.palette = palette < 0 ? 0 : static_cast<u32>(palette);
			c.jointCount = rows / 3;
			c.deferred = false;
			c.relief = 0;
		}
	}

	for (const SceneNode *c = node->firstChild_; c; c = c->nextSibling_)
		collect(c, frustum, lightFrustum, view);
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
#ifdef NUCLEUS_PROFILE
	stats_.gpuGBufferMs = renderer.gpuMs(kGpuMarkScene, kGpuMarkGBuffer);
	stats_.gpuLightsMs = renderer.gpuMs(kGpuMarkGBuffer, kGpuMarkLights);
	stats_.gpuShadingMs = renderer.gpuMs(kGpuMarkLights, kGpuMarkSceneEnd);
	if (stats_.gpuShadingMs < 0.0f)
		stats_.gpuShadingMs = renderer.gpuMs(kGpuMarkScene, kGpuMarkSceneEnd);
	stats_.gpuTotalMs = renderer.gpuMs(kGpuMarkScene, kGpuMarkSceneEnd);
	stats_.gpuShadowMs = renderer.gpuMs(kGpuMarkLights, kGpuMarkShadows);
	if (stats_.gpuShadowMs < 0.0f)
		stats_.gpuShadowMs = renderer.gpuMs(kGpuMarkScene, kGpuMarkShadows);
	const f32 splitWait = renderer.gpuMs(Renderer::kGpuMarkResume, kGpuMarkLights);
	if (splitWait >= 0.0f) {
		// A split frame: the G-buffer, then (after the next frame's) the wait and the rest.
		stats_.gpuLightsMs = splitWait;
		stats_.gpuTotalMs = stats_.gpuGBufferMs + renderer.gpuMs(Renderer::kGpuMarkResume, kGpuMarkSceneEnd);
	}
	stats_.gpuCopyMs = renderer.gpuMs(kGpuMarkCopy, kGpuMarkGBuffer);
	stats_.gpuLightPassesMs = renderer.gpuMs(kGpuMarkBase, kGpuMarkPasses);
	stats_.gpuDecalsMs = renderer.gpuMs(kGpuMarkPasses, kGpuMarkDecals);
	stats_.gpuParticlesMs = renderer.gpuMs(kGpuMarkParticles, kGpuMarkSceneEnd);
#endif
	renderer.gpuMark(kGpuMarkScene);

	const Matrix4 view = camera.view();
	const Frustum frustum(camera.projection() * view);
	prepareLights(camera, view);
	shadowFrame_ = prepareShadows(camera, view);
	prepareSpotShadows(view, frustum);
	aoFrame_ = false;
	spuFrame_ = lightingMode_ == LightingMode::DeferredSpu && deferred_.spuReady && beginSpuFrame(renderer);
	deferredFrame_ = (lightingMode_ == LightingMode::Deferred && deferred_.ready) || spuFrame_;
	prepareRelief(frustum, camera, renderer);
	// The particles' jobs: short, and done long before the GPU draws them (after the opaque
	// objects). In DeferredSpu they may collide with the frame's G-buffer copy, waiting for it as
	// the light jobs do: then they follow the light and AO jobs (submitted below), which the GPU
	// waits for first; ahead of them, they would hold SPUs the light jobs could have.
	ParticleSystem::SceneDepth particleDepth;
	const bool particlesAfterLights = particleCount_ && spuFrame_ && !spuLightsOnGpu();
	if (particleCount_) {
		ParticleSystem::SceneDepth &depth = particleDepth;
		if (particlesAfterLights) {
			const Texture &host = deferred_.packedHost[renderer.frameIndex() % 2];
			const Matrix4 projection = camera.projection();
			const f32 p22 = projection.getCol2().getZ(), p23 = projection.getCol3().getZ();
			depth.packed = host.data();
			depth.pitch = host.pitch();
			depth.width = host.width();
			depth.height = host.height();
			depth.p00 = projection.getCol0().getX();
			depth.p11 = projection.getCol1().getY();
			depth.zFar = p23 / (p22 + 1.0f);
			depth.readyLabel = renderer.labelAddress(kLabelGBufferReady);
			depth.readyValue = static_cast<u32>(renderer.frameIndex()) + 1;
		}
		for (u32 i = 0; !particlesAfterLights && i < particleCount_; ++i)
			particles_[i]->submit(renderer, camera, nullptr);
	}

	drawCount_ = 0;
	foreignCount_ = 0;
	casterCount_ = 0;
	paletteUsed_ = 0;
	const Frustum lightFrustum(shadows_.bounds);
	for (const SceneNode *n = firstRoot_; n; n = n->nextSibling_)
		collect(n, frustum, shadowFrame_ ? &lightFrustum : nullptr, view);

	std::sort(draws_, draws_ + drawCount_,
			  [](const DrawItem &a, const DrawItem &b) { return a.layer != b.layer ? a.layer < b.layer : a.key < b.key; });
	std::sort(casters_, casters_ + casterCount_, [](const DrawItem &a, const DrawItem &b) { return a.key < b.key; });

	lastLightBuffer_ = nullptr;
	bool split = false;
	lastSpuFrame_ = spuFrame_;
	lastSpuLit_ = false;
	lastAo_ = false;
	// Deferred: the light pass reads the spot shadow maps, so they come first (their time counts
	// into the G-buffer's). Otherwise only the forward passes read them, after the base pass
	// (DeferredSpu: shadowed spots are forward passes; adding them into the SPUs' light buffer in
	// main memory was slower), unless the SPUs light with them, from copies.
	spotShadows_.copied = spotShadows_.onSpus && spuFrame_ && !spuLightsOnGpu() && spotShadows_.count;
	const bool spotMapsFirst = deferredFrame_ && spotShadows_.count && (!spuFrame_ || spotShadows_.copied);
	if (spotMapsFirst)
		drawSpotShadowMaps(renderer);
	if (deferredFrame_) {
		drawGBuffer(renderer, camera);
		renderer.gpuMark(kGpuMarkGBuffer);
		if (spuFrame_ && !spuLightsOnGpu()) {
			// The SPUs light the copied G-buffer. The rest of the frame runs after the next
			// frame's G-buffer, so the GPU draws that while the SPUs work (without a side buffer,
			// it waits for them here).
			const u32 value = static_cast<u32>(renderer.frameIndex()) + 1;
			const u32 buffer = static_cast<u32>(renderer.frameIndex() % 2);
			renderer.gpuWriteLabel(kLabelGBufferReady, value);
			if (submitLightJobs(renderer, camera, frustum, value))
				lastSpuLit_ = true;
			else
				*renderer.labelAddress(kLabelLightsDone + buffer) = value;	// lets the GPU through
			for (u32 i = 0; particlesAfterLights && i < particleCount_; ++i)
				particles_[i]->submit(renderer, camera, &particleDepth);
			lastAo_ = aoFrame_;
			split = renderer.splitFrame();
			renderer.gpuWaitLabel(kLabelLightsDone + buffer, value);
			renderer.invalidateTextureCache();	// the SPUs wrote the light buffer
			lastLightBuffer_ = &deferred_.lightHost[buffer];
		} else if (stats_.gbufferDraws) {
			drawDeferredLights(renderer, camera, frustum);
			lastLightBuffer_ = &deferred_.lightBuffer;
		}
		renderer.gpuMark(kGpuMarkLights);
		// The base pass redraws the G-buffer's surfaces with the same vertex programs: equal
		// depth. A split frame's second part starts with depth cleared.
		if (!split)
			rsxSetDepthFunc(renderer.context(), GCM_LEQUAL);
	}
	// Here, not earlier: a split frame's base pass reads it after the next frame's first part.
	if (shadowFrame_)
		drawShadowMap(renderer);
	const bool spotMapsHere = spotShadows_.count && !spotMapsFirst;
	if (spotMapsHere)
		drawSpotShadowMaps(renderer);
	if (shadowFrame_ || spotMapsHere)
		renderer.gpuMark(kGpuMarkShadows);
	baseDepthFunc_ = deferredFrame_ && !split ? GCM_LEQUAL : GCM_LESS;
	drawQueue(renderer, camera, false);
	NUCLEUS_STAT(stats_.drawn = drawCount_);
	renderer.gpuMark(kGpuMarkBase);
	drawLightPasses(renderer, camera, frustum);
	renderer.gpuMark(kGpuMarkPasses);
	// The surfaces are fully lit: the decals multiply them.
	drawDecals(renderer, camera, frustum);
	renderer.gpuMark(kGpuMarkDecals);
	rsxSetDepthFunc(renderer.context(), static_cast<u16>(baseDepthFunc_));
	drawQueue(renderer, camera, true);
	rsxSetDepthFunc(renderer.context(), GCM_LESS);
	renderer.gpuMark(kGpuMarkSceneEnd);
}

Result Scene::initDeferred(Renderer &renderer, SpuJobs *jobs)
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
	if (ok(r)) r = BuiltinShaders::load(d.gbuffer[4], BuiltinShaders::Id::GBufferNormalMap);
	if (ok(r)) r = BuiltinShaders::load(d.gbuffer[5], BuiltinShaders::Id::GBufferAlphaNormalMap);
	if (ok(r)) r = BuiltinShaders::load(d.gbuffer[6], BuiltinShaders::Id::GBufferSkinnedNormalMap);
	if (ok(r)) r = BuiltinShaders::load(d.gbuffer[7], BuiltinShaders::Id::GBufferAlphaSkinnedNormalMap);
	if (ok(r)) r = loadDecalShader(d.reliefDecal, static_cast<u32>(BuiltinShaders::Id::DecalRelief));
	if (ok(r)) r = loadDecalShader(d.normalsDecal, static_cast<u32>(BuiltinShaders::Id::DecalNormals));
	if (ok(r)) r = BuiltinShaders::load(d.relief[0], BuiltinShaders::Id::LitRelief);
	if (ok(r)) r = BuiltinShaders::load(d.relief[1], BuiltinShaders::Id::LitReliefSkinned);
	if (ok(r)) r = BuiltinShaders::load(d.relief[2], BuiltinShaders::Id::LitEnvRelief);
	if (ok(r)) r = BuiltinShaders::load(d.relief[3], BuiltinShaders::Id::LitEnvReliefSkinned);
	if (ok(r)) r = BuiltinShaders::load(d.lightShader, BuiltinShaders::Id::DeferredLight);
	if (ok(r)) r = BuiltinShaders::load(d.spotShader, BuiltinShaders::Id::DeferredSpot);
	if (ok(r)) r = BuiltinShaders::load(d.spotShadowShader, BuiltinShaders::Id::DeferredSpotShadow);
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
		d.spotShadowUnit = d.spotShadowShader.textureUnit("spotShadowMap");
		if (d.normalUnit < 0 || d.depthUnit < 0 || d.spotShadowUnit < 0)
			r = Result::ErrInvalidData;
		for (const ShaderProgram *s : { &d.spotShader, &d.spotShadowShader })
			if (s->textureUnit("normalBuffer") != d.normalUnit || s->textureUnit("depthBuffer") != d.depthUnit)
				r = Result::ErrInvalidData;
	}
	if (!ok(r)) {
		releaseDeferred();
		return r;
	}
	d.ready = true;

	// DeferredSpu: optional.
	const Result s = initDeferredSpu(renderer, jobs);
	if (!ok(s))
		printf("nucleus: deferred lighting on the SPUs unavailable: %s\n", resultString(s));
	return Result::Ok;
}

Result Scene::initDeferredSpu(Renderer &renderer, SpuJobs *jobs)
{
	Deferred &d = deferred_;
	const u32 w = renderer.width(), h = renderer.height();
	if (!jobs || !jobs->ready())
		return Result::ErrNotInitialized;
	if (w % NUCLEUS_LIGHT_TILE_W || (w * 4) % 128)
		return Result::ErrInvalidArgument;
	// 8 bytes a pixel: a pitch of its own, one the tile unit supports where there is one.
	u32 pitch = gcmGetTiledPitchSize(w * 8);
	if (pitch < w * 8)
		pitch = (w * 8 + 63) & ~63u;
	// Bank 3, as the light buffer: the two are never drawn at the same time.
	Result s = d.packed.createRenderTarget(w, h, pitch, true, 3, TextureFormat::Half4);
	if (ok(s) && !d.packed.tiled())
		printf("nucleus: deferred lighting on the SPUs: packed G-buffer linear (no tile region)\n");
	for (u32 i = 0; i < 2 && ok(s); ++i) {
		s = d.packedHost[i].createInHostMemory(renderer, w, h, TextureFormat::Half4);
		if (ok(s)) s = d.lightHost[i].createInHostMemory(renderer, w, h);
		if (ok(s)) s = d.aoHost[i].createInHostMemory(renderer, w / 2, h / 2);
	}
	if (ok(s)) s = BuiltinShaders::load(d.gbufferPacked[0], BuiltinShaders::Id::GBufferPacked);
	if (ok(s)) s = BuiltinShaders::load(d.gbufferPacked[1], BuiltinShaders::Id::GBufferPackedAlpha);
	if (ok(s)) s = BuiltinShaders::load(d.gbufferPacked[2], BuiltinShaders::Id::GBufferPackedSkinned);
	if (ok(s)) s = BuiltinShaders::load(d.gbufferPacked[3], BuiltinShaders::Id::GBufferPackedAlphaSkinned);
	if (ok(s)) s = BuiltinShaders::load(d.gbufferPacked[4], BuiltinShaders::Id::GBufferPackedNormalMap);
	if (ok(s)) s = BuiltinShaders::load(d.gbufferPacked[5], BuiltinShaders::Id::GBufferPackedAlphaNormalMap);
	if (ok(s)) s = BuiltinShaders::load(d.gbufferPacked[6], BuiltinShaders::Id::GBufferPackedSkinnedNormalMap);
	if (ok(s)) s = BuiltinShaders::load(d.gbufferPacked[7], BuiltinShaders::Id::GBufferPackedAlphaSkinnedNormalMap);
	if (ok(s)) s = BuiltinShaders::load(d.clearPackedShader, BuiltinShaders::Id::GBufferPackedClear);
	if (ok(s)) s = loadDecalShader(d.reliefDecalPacked, static_cast<u32>(BuiltinShaders::Id::DecalReliefPacked));
	if (ok(s)) s = loadDecalShader(d.normalsDecalPacked, static_cast<u32>(BuiltinShaders::Id::DecalNormalsPacked));
	if (ok(s)) s = BuiltinShaders::load(d.reliefPacked[0], BuiltinShaders::Id::LitReliefPacked);
	if (ok(s)) s = BuiltinShaders::load(d.reliefPacked[1], BuiltinShaders::Id::LitReliefPackedSkinned);
	if (ok(s)) s = BuiltinShaders::load(d.reliefPacked[2], BuiltinShaders::Id::LitEnvReliefPacked);
	if (ok(s)) s = BuiltinShaders::load(d.reliefPacked[3], BuiltinShaders::Id::LitEnvReliefPackedSkinned);
	if (ok(s)) s = BuiltinShaders::load(d.reliefSpot[0], BuiltinShaders::Id::LitSpotRelief);
	if (ok(s)) s = BuiltinShaders::load(d.reliefSpot[1], BuiltinShaders::Id::LitSpotReliefSkinned);
#ifdef NUCLEUS_PROFILE
	// setSpuLightsOnGpu: the GPU's light passes on the packed G-buffer.
	if (ok(s)) s = BuiltinShaders::load(d.lightPackedShader, BuiltinShaders::Id::DeferredLightPacked);
	if (ok(s)) s = BuiltinShaders::load(d.spotPackedShader, BuiltinShaders::Id::DeferredSpotPacked);
	if (ok(s)) {
		d.packedUnit = d.lightPackedShader.textureUnit("packedBuffer");
		if (d.packedUnit < 0 || d.spotPackedShader.textureUnit("packedBuffer") != d.packedUnit)
			s = Result::ErrInvalidData;
	}
#endif
	if (ok(s)) s = BuiltinJobs::load(d.lightProgram, BuiltinJobs::Id::Light);
	if (ok(s)) s = BuiltinJobs::load(d.aoProgram, BuiltinJobs::Id::Ao);
	if (ok(s)) s = BuiltinJobs::load(d.gateProgram, BuiltinJobs::Id::Label);
	for (SpuFence &f : d.fences)
		if (ok(s)) s = f.init();
	if (ok(s)) {
		d.tilesX = w / NUCLEUS_LIGHT_TILE_W;
		d.tiles = d.tilesX * ((h + NUCLEUS_LIGHT_TILE_H - 1) / NUCLEUS_LIGHT_TILE_H);
		d.jobsPerPart = kLightJobsPerSpu * jobs->spuCount();
		// AO: as many half-resolution rows a job as its scratch holds, spread evenly.
		const u32 h2 = h / 2;
		const u32 fixed = NUCLEUS_AO_SCRATCH(w, 0), perRow = NUCLEUS_AO_SCRATCH(w, 1) - fixed;
		const u32 fit = kAoScratchMax > fixed + perRow ? (kAoScratchMax - fixed) / perRow : 1;
		d.aoJobsPerFrame = (h2 + fit - 1) / fit;
		d.aoRows = (h2 + d.aoJobsPerFrame - 1) / d.aoJobsPerFrame;
		d.aoScratch = NUCLEUS_AO_SCRATCH(w, d.aoRows);
		constexpr u32 kSets = Deferred::kLightSets;
		const u32 jobCount = kSets * (2 * d.jobsPerPart + d.aoJobsPerFrame + 1);
		const u32 jobBytes = jobCount * sizeof(SpuJob);
		const u32 listBytes = kSets * kLightListBytes;
		d.spuMemory = memalign(128, jobBytes + listBytes +
								kSets * (sizeof(NucleusLightCounters) + sizeof(NucleusLabelReport)));
		if (!d.spuMemory) {
			s = Result::ErrOutOfMemory;
		} else {
			u8 *p = static_cast<u8 *>(d.spuMemory);
			d.lightJobs = reinterpret_cast<SpuJob *>(p);
			for (u32 i = 0; i < jobCount; ++i)
				new (&d.lightJobs[i]) SpuJob();
			d.aoJobs = d.lightJobs + kSets * 2 * d.jobsPerPart;
			d.gateJobs = d.aoJobs + kSets * d.aoJobsPerFrame;
			d.lightLists = p + jobBytes;
			d.counters = reinterpret_cast<NucleusLightCounters *>(p + jobBytes + listBytes);
			memset(d.counters, 0, kSets * sizeof(NucleusLightCounters));
			d.gateReports = reinterpret_cast<NucleusLabelReport *>(d.counters + kSets);
			memset(d.gateReports, 0, kSets * sizeof(NucleusLabelReport));
		}
	}
	if (!ok(s)) {
		releaseDeferredSpu();
		return s;
	}
	// Bits, not colours: read texel for texel (render targets already are).
	for (u32 i = 0; i < 2; ++i) {
		d.packedHost[i].sampler().filter = TextureFilter::Nearest;
		d.lightHost[i].sampler().filter = TextureFilter::Nearest;
		d.aoHost[i].sampler().filter = TextureFilter::Bilinear;	// half the size: blended up
		d.aoHost[i].sampler().wrapU = d.aoHost[i].sampler().wrapV = TextureWrap::Clamp;
		*renderer.labelAddress(kLabelLightsDone + i) = 0;
	}
	*renderer.labelAddress(kLabelGBufferReady) = 0;
	d.jobs = jobs;
	for (bool &used : d.setUsed)
		used = false;
	d.spuReady = true;
	printf("nucleus: deferred lighting on the SPUs: %u tiles of %u x %u, shared out among %u jobs; AO %u jobs of %u rows\n",
		   d.tiles, NUCLEUS_LIGHT_TILE_W, NUCLEUS_LIGHT_TILE_H, d.jobsPerPart, d.aoJobsPerFrame, d.aoRows);
	return Result::Ok;
}

void Scene::releaseDeferredSpu()
{
	Deferred &d = deferred_;
	// Jobs still running would write into what is freed here: then everything is left as it is.
	for (SpuFence &f : d.fences) {
		if (f.valid() && !ok(f.wait(1000000))) {
			printf("nucleus: light jobs did not finish: their memory is not freed\n");
			d.spuReady = false;
			return;
		}
	}
	for (SpuFence &f : d.fences)
		f.release();
	d.lightProgram.release();
	d.aoProgram.release();
	d.gateProgram.release();
	free(d.spuMemory);
	d.spuMemory = nullptr;
	d.lightJobs = nullptr;
	d.aoJobs = nullptr;
	d.gateJobs = nullptr;
	d.lightLists = nullptr;
	d.counters = nullptr;
	d.gateReports = nullptr;
	d.jobs = nullptr;
	d.packed.release();
	for (u32 i = 0; i < 2; ++i) {
		d.packedHost[i].release();
		d.lightHost[i].release();
		d.aoHost[i].release();
	}
	for (ShaderProgram &p : d.gbufferPacked)
		p.release();
	d.clearPackedShader.release();
	d.reliefDecalPacked.program.release();
	d.normalsDecalPacked.program.release();
	for (ShaderProgram &p : d.reliefPacked)
		p.release();
	for (ShaderProgram &p : d.reliefSpot)
		p.release();
	d.lightPackedShader.release();
	d.spotPackedShader.release();
	d.packedUnit = -1;
	d.spuReady = false;
}

void Scene::releaseDeferred()
{
	Deferred &d = deferred_;
	d.normal.release();
	d.lightBuffer.release();
	for (ShaderProgram &s : d.gbuffer)
		s.release();
	d.reliefDecal.program.release();
	d.normalsDecal.program.release();
	for (ShaderProgram &s : d.relief)
		s.release();
	d.lightShader.release();
	d.spotShader.release();
	d.spotShadowShader.release();
	d.spotShadowUnit = -1;
	d.quad.release();
	d.normalUnit = d.depthUnit = -1;
	d.ready = false;
	releaseDeferredSpu();
}

Result Scene::setLightingMode(LightingMode mode)
{
	if ((mode == LightingMode::Deferred && !deferred_.ready) || (mode == LightingMode::DeferredSpu && !deferred_.spuReady))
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
	if (spuFrame_) {
		// Local and tiled: drawing into main memory directly is several times slower, and so is
		// drawing into two targets at once. Every half 1: no surface, drawn (the RSX cannot clear
		// a float target), with depth writes off (the renderer turns dithering off for it).
		Deferred &d = deferred_;
		renderer.setRenderTarget(d.packed);
		rsxSetDepthFunc(ctx, GCM_ALWAYS);
		rsxSetDepthWriteEnable(ctx, GCM_FALSE);
		rsxSetCullFaceEnable(ctx, GCM_FALSE);
		d.clearPackedShader.setFrame(frame);
		d.clearPackedShader.bind(ctx);
		d.quad.draw(renderer);
		rsxSetDepthWriteEnable(ctx, GCM_TRUE);
		rsxSetDepthFunc(ctx, GCM_LESS);
		renderer.setCullMode(renderer.cullMode());
	} else {
		renderer.setRenderTarget(deferred_.normal);
		renderer.clearTarget(0xff808080u);	// normal (0, 0, 0): no surface
	}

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
		// Normal-mapped when the material's own shader is (the same normal in every mode).
		const ShaderProgram *base = mat.shader ? baseShader(mat) : nullptr;
		const bool normalMapped = base && base->standardParams().normalMap >= 0;
		const u32 variant = (item.layer == LayerAlphaTest ? 1 : 0) + (item.jointCount ? 2 : 0) + (normalMapped ? 4 : 0);
		ShaderProgram *shader = spuFrame_ ? &deferred_.gbufferPacked[variant] : &deferred_.gbuffer[variant];
		// The packed target's alpha holds shininess, which rules out the alpha test: its shader
		// discards below alpha 0.5, the alpha scaled so that is below the material's cutoff.
		const f32 cutoff = alphaTestCutoff(mat);
		const f32 alphaScale = spuFrame_ && cutoff > 0.0f ? 0.5f / cutoff : 1.0f;
		applyAlphaTest(renderer, spuFrame_ ? -1.0f : cutoff, state);
		applyCulling(renderer, mat.doubleSided, state);
		if (shader != boundShader) {
			shader->setFrame(frame);
			uploadLights(ctx, *shader);
			shader->bind(ctx);
			boundShader = shader;
			boundMaterial = nullptr;
		}
		drawItem(ctx, *shader, item, view, projection, boundMaterial, renderer, alphaScale);
		++stats_.gbufferDraws;	// always: decides whether the light pass runs
	}
	resetMaterialState(renderer, state);
	if (reliefCount_ && stats_.gbufferDraws)
		drawDecalRelief(renderer, camera);
	renderer.setMainTarget();

	if (spuFrame_) {
		// Into main memory, linear, for the SPUs: the RSX's ROP copies it once it is drawn (its
		// back end runs in order). Copied as A8R8G8B8, two words a texel, in strips the transfer
		// takes (at most kCopyWords wide): a straight copy, bit for bit.
		Deferred &d = deferred_;
		renderer.gpuMark(kGpuMarkCopy);
		constexpr u32 kCopyWords = 1024;
		const Texture &host = d.packedHost[frame % 2];
		const u32 words = d.packed.width() * 2;
		for (u32 x = 0; x < words; x += kCopyWords)
			rsxSetTransferImage(ctx, GCM_TRANSFER_LOCAL_TO_MAIN, host.offset() + x * 4, host.pitch(), 0,
								0, d.packed.offset() + x * 4, d.packed.pitch(), 0, 0, std::min(kCopyWords, words - x),
								d.packed.height(), 4);
	}
}

// Light pass: every point light in view adds its light to the G-buffer's pixels inside its
// screen rectangle whose depth lies within the light sphere's depth range (the depth bounds
// test rejects the rest, sky included, before the fragment program runs). Depth writes off:
// the depth buffer is also read as a texture, and says where each pixel's surface is.
bool Scene::beginSpuFrame(Renderer &renderer)
{
	Deferred &d = deferred_;
	static_assert(Deferred::kLightSets == Renderer::kFramesInFlight, "a set of light jobs per frame in flight");
	const u32 set = static_cast<u32>(renderer.frameIndex() % Deferred::kLightSets);
	// Finished long ago, normally: the renderer has waited for frame N - kLightSets on the GPU,
	// which waited for its light jobs.
	if (!ok(d.fences[set].wait(1000000))) {
		printf("nucleus: light jobs of frame %llu did not finish; deferred lighting on the SPUs given up\n",
			   static_cast<unsigned long long>(renderer.frameIndex() - Deferred::kLightSets));
		d.spuReady = false;
		return false;
	}
#ifdef NUCLEUS_PROFILE
	if (d.setUsed[set]) {
		const NucleusLightCounters &c = d.counters[set];
		constexpr f32 kTicksPerMs = 79800.0f;	// the SPU decrementer: the timebase, 79.8 MHz
		stats_.spuJobs = c.jobs;
		stats_.spuTiles = d.tiles;
		stats_.spuTilesLit = c.tiles_lit;
		stats_.spuTileLights = c.tile_lights;
		const NucleusLabelReport &gate = d.gateReports[set];
		stats_.spuTimeouts = c.timeouts + gate.timeout;
		stats_.spuMs = static_cast<f32>(c.spu_ticks) / kTicksPerMs;
		stats_.spuWaitMs = static_cast<f32>(c.wait_ticks + gate.ticks) / kTicksPerMs;
		stats_.spuAoMs = c.ao_jobs ? static_cast<f32>(c.ao_ticks) / kTicksPerMs : -1.0f;
		// Diagnostics of the light job, for the first frames of the mode and then every 2 s.
		static u32 logged = 0;
		if (logged < 3 || renderer.frameIndex() % 120 == 0) {
			++logged;
			printf("nucleus: light jobs: %u jobs, tiles %u with surface, %u lit; depth / zFar %.4f..%.4f; lights "
				   "culled by depth %u, by side %u, kept %u; ms %.2f = setup %.2f + shade %.2f (rows %.2f) + rest; quads set up %u, "
				   "lit %u\n",
				   c.jobs, c.tiles_surface, c.tiles_lit, halfToFloat(c.d_min ? c.d_min - 1 : 0), halfToFloat(c.d_max),
				   c.culled_depth, c.culled_side, c.tile_lights, c.spu_ticks / kTicksPerMs,
				   c.setup_ticks / kTicksPerMs, c.shade_ticks / kTicksPerMs, c.row_ticks / kTicksPerMs, c.quad_setups,
				   c.quad_lights);
			printf("nucleus: light jobs: groups tested %u, lit %u; lit pixels %u in range %u facing %u; ms rows' lists "
				   "%.2f, output %.2f\n",
				   c.groups_tested, c.quad_lights / 4, c.quad_lights * 4, c.px_window, c.px_facing,
				   c.list_ticks / kTicksPerMs, c.out_ticks / kTicksPerMs);
		}
	}
#endif
	memset(&d.counters[set], 0, sizeof(NucleusLightCounters));
	memset(&d.gateReports[set], 0, sizeof(NucleusLabelReport));
	return true;
}

bool Scene::submitLightJobs(Renderer &renderer, const Camera &camera, const Frustum &frustum, u32 value)
{
	Deferred &d = deferred_;
	const u32 set = static_cast<u32>(renderer.frameIndex() % Deferred::kLightSets);
	const u32 buffer = static_cast<u32>(renderer.frameIndex() % 2);
	const Matrix4 view = camera.view();
	const Matrix4 projection = camera.projection();

	// The frame's lights in view space, as the light pass takes them.
	NucleusLight *list = reinterpret_cast<NucleusLight *>(d.lightLists + set * kLightListBytes);
	u32 count = 0, shadowed = 0;
	static_assert(kMaxPointLights <= NUCLEUS_LIGHT_MAX, "the light job takes every point light");
	static_assert(kMaxSpotShadows <= NUCLEUS_LIGHT_SHADOWS, "the light job takes every spot shadow map");
	const SpotShadows &s = spotShadows_;
	NucleusSpotShadow shadows[kMaxSpotShadows];
	// The shadowed spots first, if the SPUs have their maps (else they are forward passes).
	for (u32 pass = s.copied ? 0 : 1; pass < 2; ++pass) {
		for (u32 li = 0; li < kMaxPointLights; ++li) {
			const PointLight &light = lighting_.points[li];
			const s32 slot = spotShadowSlot_[li];
			ViewLight v;
			if ((slot >= 0) != (pass == 0) || !viewLight(light, view, frustum, v))
				continue;
			NucleusLight &l = list[count++];
			memcpy(l.position, v.position, sizeof(l.position));
			memcpy(l.spot, v.spot, sizeof(l.spot));
			setColor(l.color, light.color, light.intensity * 0.5f);
			l.color[3] = (l.color[0] + l.color[1] + l.color[2]) * (1.0f / 3.0f);
			if (slot < 0)
				continue;
			// The rows give 0..1 across the texture: in texels, from the first one's centre.
			NucleusSpotShadow &m = shadows[shadowed++];
			const f32 width = static_cast<f32>(s.map.width()), height = static_cast<f32>(s.map.height());
			const f32 first = static_cast<f32>(static_cast<u32>(slot) * s.size), size = static_cast<f32>(s.size);
			for (u32 c = 0; c < 4; ++c) {
				const f32 w = s.rows[slot][3][c];
				m.rows[0][c] = width * s.rows[slot][0][c] - 0.5f * w;
				m.rows[1][c] = height * s.rows[slot][1][c] - 0.5f * w;
				m.rows[2][c] = s.rows[slot][2][c];
				m.rows[3][c] = w;
			}
			m.offset = s.params[slot][0];
			m.x0 = first;
			m.x1 = first + size - 1.01f;
			m.y1 = size - 1.01f;
		}
	}
	memcpy(list + count, shadows, shadowed * sizeof(NucleusSpotShadow));
	NUCLEUS_STAT(stats_.deferredLights = count);

	const f32 p22 = projection.getCol2().getZ(), p23 = projection.getCol3().getZ();
	// The AO jobs, if on, count too: the last of all tiles and AO jobs lets the GPU on.
	const bool ao = aoOn_ && d.aoJobsPerFrame;
	// The jobs the frame before's second part waits for go in between (Renderer::setSideWork): between
	// two parts of the light jobs' tiles, or among the AO jobs.
	const u32 aoJobs = ao ? d.aoJobsPerFrame : 0, lightSteps = (d.tiles + kTilesPerStep - 1) / kTilesPerStep;
	const bool work = renderer.hasSideWork();
	const u32 workAt = work ? std::max(1u, static_cast<u32>(renderer.sideWorkAfter() * (lightSteps + aoJobs))) : 0;
	const bool split = work && workAt < lightSteps;
	const u32 partTiles[2] = {split ? workAt * kTilesPerStep : d.tiles, split ? d.tiles - workAt * kTilesPerStep : 0};
	const u32 lightJobs = (split ? 2 : 1) * d.jobsPerPart;
	// One job waits for the G-buffer copy, the others behind a barrier. If either is not queued,
	// each waits for itself. Giving up, it lets them run all the same: the GPU never stalls.
	const u32 group = kGroupLights + set;
	const uintptr_t ready = reinterpret_cast<uintptr_t>(renderer.labelAddress(kLabelGBufferReady));
	bool gated = false;
	SpuJob &gate = d.gateJobs[set];
	gate.reset(d.gateProgram);
	if (NucleusLabelParams *p = gate.params<NucleusLabelParams>()) {
		p->label_ea = ready;
		p->report_ea = reinterpret_cast<uintptr_t>(&d.gateReports[set]);
		p->op = NUCLEUS_LABEL_WAIT;
		p->value = value;
		p->max_polls = kLightJobMaxPolls;
		p->pad = 0;
		gated = gate.valid() && ok(d.jobs->submit(gate, d.fences[set], group)) &&
				ok(d.jobs->barrier(static_cast<u16>(1u << group)));
	}
	const SpuJob *batch[64];
	u32 batched = 0;
	for (u32 j = 0; j < lightJobs; ++j) {
		const u32 part = j / d.jobsPerPart;
		SpuJob &job = d.lightJobs[set * 2 * d.jobsPerPart + j];
		job.reset(d.lightProgram);
		if (count)
			job.addInput(list, count * sizeof(NucleusLight) + shadowed * sizeof(NucleusSpotShadow));
		job.setScratchSize(NUCLEUS_LIGHT_SCRATCH);
		NucleusLightParams *p = job.params<NucleusLightParams>();
		if (!p || !job.valid())
			return false;
		p->packed_ea = reinterpret_cast<uintptr_t>(d.packedHost[buffer].data());
		p->light_ea = reinterpret_cast<uintptr_t>(d.lightHost[buffer].data());
		p->ready_label_ea = gated ? 0 : ready;
		p->done_label_ea = reinterpret_cast<uintptr_t>(renderer.labelAddress(kLabelLightsDone + buffer));
		p->counters_ea = reinterpret_cast<uintptr_t>(&d.counters[set]);
		p->value = value;
		p->total = d.tiles + aoJobs;
		p->pitch = d.lightHost[buffer].pitch();
		p->packed_pitch = d.packedHost[buffer].pitch();
		p->max_polls = kLightJobMaxPolls;
		p->width = static_cast<u16>(d.packedHost[buffer].width());
		p->height = static_cast<u16>(d.packedHost[buffer].height());
		p->tiles_x = static_cast<u16>(d.tilesX);
		p->first_tile = static_cast<u16>(part ? partTiles[0] : 0);
		p->tile_count = static_cast<u16>(partTiles[part]);
		p->light_count = static_cast<u16>(count);
		p->p00 = projection.getCol0().getX();
		p->p11 = projection.getCol1().getY();
		p->z_far = p23 / (p22 + 1.0f);
		p->half_res = halfResLights_ ? 1 : 0;
		p->map_ea = shadowed ? reinterpret_cast<uintptr_t>(s.host[buffer].data()) : 0;
		p->map_pitch = shadowed ? s.host[buffer].pitch() : 0;
		p->shadow_count = shadowed;
		p->part = part;
		batch[batched++] = &job;
		const bool workNext = work && workAt <= lightSteps && j + 1 == d.jobsPerPart;
		if (batched == 64 || j + 1 == lightJobs || workNext) {
			const Result r = d.jobs->submitList(batch, batched, d.fences[set], group);
			if (!ok(r)) {
				printf("nucleus: light jobs not queued: %s; deferred lighting on the SPUs given up\n",
					   resultString(r));
				d.spuReady = false;
				return false;
			}
			batched = 0;
		}
		if (workNext)
			renderer.runSideWork();
	}
	for (u32 j = 0; ao && j < d.aoJobsPerFrame; ++j) {
		SpuJob &job = d.aoJobs[set * d.aoJobsPerFrame + j];
		job.reset(d.aoProgram);
		job.setScratchSize(d.aoScratch);
		NucleusAoParams *p = job.params<NucleusAoParams>();
		if (!p || !job.valid())
			return false;
		const u32 first = j * d.aoRows, h2 = d.packedHost[buffer].height() / 2;
		p->packed_ea = reinterpret_cast<uintptr_t>(d.packedHost[buffer].data());
		p->ao_ea = reinterpret_cast<uintptr_t>(d.aoHost[buffer].data());
		p->ready_label_ea = gated ? 0 : ready;
		p->done_label_ea = reinterpret_cast<uintptr_t>(renderer.labelAddress(kLabelLightsDone + buffer));
		p->counters_ea = reinterpret_cast<uintptr_t>(&d.counters[set]);
		p->value = value;
		p->total = d.tiles + aoJobs;
		p->max_polls = kLightJobMaxPolls;
		p->packed_pitch = d.packedHost[buffer].pitch();
		p->ao_pitch = d.aoHost[buffer].pitch();
		p->width = static_cast<u16>(d.packedHost[buffer].width());
		p->height = static_cast<u16>(d.packedHost[buffer].height());
		p->first_row = static_cast<u16>(first);
		p->rows = static_cast<u16>(std::min(d.aoRows, h2 - first));
		p->p00 = projection.getCol0().getX();
		p->p11 = projection.getCol1().getY();
		p->z_far = p23 / (p22 + 1.0f);
		p->radius = ao_.radius;
		p->strength = ao_.strength;
		p->bias = ao_.bias;
		p->direct = ao_.direct < 0.0f ? 0.0f : ao_.direct > 1.0f ? 1.0f : ao_.direct;
		batch[batched++] = &job;
		const bool workNext = work && lightSteps + j + 1 == workAt;
		if (batched == 64 || j + 1 == d.aoJobsPerFrame || workNext) {
			const Result r = d.jobs->submitList(batch, batched, d.fences[set], group);
			if (!ok(r)) {
				printf("nucleus: AO jobs not queued: %s; deferred lighting on the SPUs given up\n", resultString(r));
				d.spuReady = false;
				return false;
			}
			batched = 0;
		}
		if (workNext)
			renderer.runSideWork();
	}
	aoFrame_ = ao;
	d.setUsed[set] = true;
#ifdef NUCLEUS_PROFILE
	d.lastSet = set;
	d.lastBuffer = buffer;
	d.lastLightCount = count;
	d.lastP00 = projection.getCol0().getX();
	d.lastP11 = projection.getCol1().getY();
	d.lastZFar = p23 / (p22 + 1.0f);
#endif
	return true;
}

#ifdef NUCLEUS_PROFILE
namespace {

bool writeFile(const char *prefix, const char *name, const void *data, u32 bytes)
{
	char path[512];
	snprintf(path, sizeof(path), "%s%s", prefix, name);
	FILE *f = fopen(path, "wb");
	if (!f) {
		printf("nucleus: cannot write %s\n", path);
		return false;
	}
	// In pieces: under ps3run single large writes to the host break off. The buffer sets the size of one
	// request; the default of 512 bytes takes over ten times as long.
	setvbuf(f, nullptr, _IOFBF, 32 * 1024);
	constexpr u32 kPiece = 64 * 1024;
	u32 done = 0;
	while (done < bytes) {
		const u32 piece = std::min(kPiece, bytes - done);
		if (fwrite(static_cast<const u8 *>(data) + done, 1, piece, f) != piece)
			break;
		done += piece;
	}
	const int error = done < bytes ? errno : 0;
	const bool closed = fclose(f) == 0;
	if (done < bytes || !closed)
		printf("nucleus: writing %s stopped at %u of %u bytes (errno %d)\n", path, done, bytes, error);
	return done == bytes && closed;
}

} // namespace
#endif

Result Scene::dumpLighting([[maybe_unused]] Renderer &renderer, [[maybe_unused]] const char *prefix)
{
#ifndef NUCLEUS_PROFILE
	return Result::ErrNotInBuild;
#else
	const Deferred &d = deferred_;
	if (!lastLightBuffer_ || !prefix)
		return Result::ErrInvalidArgument;
	renderer.finish();
	const u32 w = lastLightBuffer_->width(), h = lastLightBuffer_->height();
	void *buffer = malloc(w * h * 8);
	if (!buffer)
		return Result::ErrOutOfMemory;
	bool written = lastLightBuffer_->readTexels(buffer) && writeFile(prefix, "light.argb", buffer, w * h * 4);
	if (written && lastSpuFrame_)
		written = d.packedHost[d.lastBuffer].readTexels(buffer) &&
				  writeFile(prefix, "gbuffer.half4", buffer, w * h * 8);
	if (written && lastAo_)
		written = d.aoHost[d.lastBuffer].readTexels(buffer) &&
				  writeFile(prefix, "ao.argb", buffer, (w / 2) * (h / 2) * 4);
	free(buffer);
	if (written && lastSpuFrame_ && lastSpuLit_) {
		char path[512];
		snprintf(path, sizeof(path), "%slights.txt", prefix);
		FILE *f = fopen(path, "w");
		written = f != nullptr;
		if (f) {
			fprintf(f, "%u %u %.9g %.9g %.9g\n", w, h, d.lastP00, d.lastP11, d.lastZFar);
			const NucleusLight *list = reinterpret_cast<const NucleusLight *>(d.lightLists + d.lastSet * kLightListBytes);
			for (u32 i = 0; i < d.lastLightCount; ++i) {
				const NucleusLight &l = list[i];
				fprintf(f, "%.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n", l.position[0],
						l.position[1], l.position[2], l.position[3], l.color[0], l.color[1], l.color[2], l.color[3],
						l.spot[0], l.spot[1], l.spot[2], l.spot[3]);
			}
			written = fclose(f) == 0;
		}
	}
	return written ? Result::Ok : Result::ErrFileWrite;
#endif
}

Result Scene::dumpShadows([[maybe_unused]] Renderer &renderer, [[maybe_unused]] const char *prefix)
{
#ifndef NUCLEUS_PROFILE
	return Result::ErrNotInBuild;
#else
	if (!shadowFrame_ || !prefix)
		return Result::ErrInvalidArgument;
	renderer.finish();
	const u32 bytes = shadows_.map.width() * shadows_.map.height() * 4;
	void *buffer = malloc(bytes);
	if (!buffer)
		return Result::ErrOutOfMemory;
	bool written = shadows_.map.readTexels(buffer) && writeFile(prefix, "shadow.z24", buffer, bytes);
	free(buffer);
	if (written) {
		char path[512];
		snprintf(path, sizeof(path), "%sshadow.txt", prefix);
		FILE *f = fopen(path, "w");
		written = f != nullptr;
		if (f) {
			const FrameLights &l = frameLights_;
			const f32 *rows[9] = { l.shadowX,		   l.shadowY,			l.shadowZ,
								   l.shadowCascade[0], l.shadowCascade[1], l.shadowCascade[2],
								   l.shadowCascade[3], l.shadowSplits,		l.shadowFade };
			for (const f32 *r : rows)
				fprintf(f, "%.9g %.9g %.9g %.9g\n", r[0], r[1], r[2], r[3]);
			const Matrix4 *m[2] = { &shadows_.view, &shadows_.projection[0] };
			for (const Matrix4 *x : m)
				for (u32 row = 0; row < 4; ++row)
					fprintf(f, "%.9g %.9g %.9g %.9g\n", static_cast<f32>(x->getRow(row).getX()),
							static_cast<f32>(x->getRow(row).getY()), static_cast<f32>(x->getRow(row).getZ()),
							static_cast<f32>(x->getRow(row).getW()));
			fprintf(f, "casters %u\n", casterCount_);
			written = fclose(f) == 0;
		}
	}
	return written ? Result::Ok : Result::ErrFileWrite;
#endif
}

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

	const f32 p22 = projection.getCol2().getZ(), p23 = projection.getCol3().getZ();
	const f32 viewScale[4] = {1.0f / projection.getCol0().getX(), 1.0f / projection.getCol1().getY(), 0.0f, 0.0f};
	// The point lights, then the spot lights with their shader (same texture units), then the
	// shadowed spot lights (not in DeferredSpu: there they are forward passes).
	for (u32 pass = 0; pass < 3; ++pass) {
		if (pass == 2 && (spuFrame_ || !spotShadows_.count))
			break;
		ShaderProgram &shader = pass == 0	? (spuFrame_ ? d.lightPackedShader : d.lightShader)
								: pass == 1 ? (spuFrame_ ? d.spotPackedShader : d.spotShader)
											: d.spotShadowShader;
		const ShaderProgram::StandardParams &p = shader.standardParams();
		bool bound = false;
		for (u32 li = 0; li < kMaxPointLights; ++li) {
			const PointLight &light = lighting_.points[li];
			ViewLight v;
			const s32 slot = spotShadowSlot_[li];
			if ((slot >= 0) != (pass == 2) || !viewLight(light, view, frustum, v) || (pass < 2 && v.isSpot != (pass == 1)))
				continue;
			ScissorRect rect;
			if (!lightScissor(v.boundView, v.boundRadius, projection, camera.zNear(), renderer.width(),
							  renderer.height(), rect))
				continue;
			if (!bound) {
				shader.setFrame(renderer.frameIndex());
				uploadLights(ctx, shader);
				shader.bind(ctx);
				if (spuFrame_) {
					d.packed.bind(renderer, static_cast<u32>(d.packedUnit));
				} else {
					d.normal.bind(renderer, static_cast<u32>(d.normalUnit));
					renderer.bindDepthTexture(static_cast<u32>(d.depthUnit));
				}
				if (pass == 2)
					spotShadowMap(renderer).bind(renderer, static_cast<u32>(d.spotShadowUnit));
				bound = true;
			}
			if (pass == 2) {
				for (u32 r = 0; r < 4; ++r)
					shader.setVertexConst(ctx, p.spotShadow[r], spotShadows_.rows[slot][r]);
				shader.setVertexConst(ctx, p.spotShadowParams, spotShadows_.params[slot]);
			}
			f32 color[4];
			setColor(color, light.color, light.intensity);
			shader.setVertexConst(ctx, p.lightPosition, v.position);
			shader.setVertexConst(ctx, p.lightColor, color);
			shader.setVertexConst(ctx, p.lightSpot, v.spot);
			shader.setVertexConst(ctx, p.viewScale, viewScale);
			// Depth buffer values of the bounding sphere's nearest and farthest view z (nearest
			// clamped to the near plane): d(z) = 0.5 * (P22 * z + P23) / -z + 0.5.
			const f32 zNear = fminf(v.boundView.getZ() + v.boundRadius, -camera.zNear());
			const f32 zFar = v.boundView.getZ() - v.boundRadius;
			const f32 dNear = 0.5f * (p22 * zNear + p23) / -zNear + 0.5f;
			const f32 dFar = fminf(0.5f * (p22 * zFar + p23) / -zFar + 0.5f, 1.0f);
			rsxSetDepthBounds(ctx, fmaxf(dNear, 0.0f), dFar);
			renderer.setScissor(rect.x, rect.y, rect.w, rect.h);
			d.quad.draw(renderer);
			NUCLEUS_STAT(++stats_.deferredLights);
		}
	}

	rsxSetBlendEnable(ctx, GCM_FALSE);
	rsxSetDepthBoundsTestEnable(ctx, GCM_FALSE);
	rsxSetDepthWriteEnable(ctx, GCM_TRUE);
	rsxSetDepthFunc(ctx, GCM_LESS);
	renderer.setCullMode(renderer.cullMode());
	renderer.resetScissor();
	renderer.setMainTarget();
	renderer.invalidateTextureCache();	// the light buffer was just drawn
}

Result Scene::initShadows(Renderer &renderer, u32 size, u32 cascades)
{
	if (!nodes_ || !renderer.initialized())
		return Result::ErrNotInitialized;
	if (shadows_.ready)
		return Result::Ok;
	if (size < 64 || cascades < 1 || cascades > kMaxShadowCascades || size * cascades > Texture::kMaxSize)
		return Result::ErrInvalidArgument;
	const u32 width = size * cascades;
	u32 pitch = gcmGetTiledPitchSize(width * 4);
	if (pitch < width * 4)
		pitch = (width * 4 + 63) & ~63u;
	// Bank 1, as the deferred normal target: the two are never drawn at the same time.
	Result r = shadows_.map.createRenderTarget(width, size, pitch, true, 1, TextureFormat::Depth24);
	if (ok(r)) r = BuiltinShaders::load(shadows_.caster[0], BuiltinShaders::Id::Unlit);
	if (ok(r)) r = BuiltinShaders::load(shadows_.caster[1], BuiltinShaders::Id::UnlitSkinned);
	if (!ok(r)) {
		releaseShadows();
		return r;
	}
	shadows_.map.sampler().filter = TextureFilter::Bilinear;	// 4 compares blended: soft edges
	shadows_.size = size;
	shadows_.cascades = cascades;
	shadows_.ready = true;
	printf("nucleus: shadows, %u cascades of %u x %u, %s\n", cascades, size, size,
		   shadows_.map.tiled() ? "tiled" : "linear");
	return Result::Ok;
}

void Scene::releaseShadows()
{
	shadows_.map.release();
	for (ShaderProgram &s : shadows_.caster)
		s.release();
	shadows_.ready = false;
	shadowFrame_ = false;
}

namespace {

// The bounding sphere of the camera's view between distances a and b: its centre on the view
// axis at distance c, its radius r. spread: 1 / P00^2 + 1 / P11^2.
void sliceSphere(f32 a, f32 b, f32 spread, f32 &c, f32 &r)
{
	const f32 a2 = a * a * spread, b2 = b * b * spread;
	c = std::min(b, std::max(a, (b * b + b2 - a * a - a2) / (2.0f * (b - a))));
	r = sqrtf(std::max((c - a) * (c - a) + a2, (b - c) * (b - c) + b2));
}

} // namespace

// The directional light's views for this frame's shadow maps. The view up to shadowDistance
// is split into the cascades (shadowSplit between even and logarithmic); each gets an
// orthographic box around its slice's bounding sphere, the centre snapped to whole texels (the
// map then moves in texel steps, so the edges of shadows keep still). All share the light's
// orientation and depth range, reaching towards the light far enough for casters outside the
// view, so the receivers need one transform and a scale and offset per cascade.
bool Scene::prepareShadows(const Camera &camera, const Matrix4 &view)
{
	FrameLights &f = frameLights_;
	memset(f.shadowX, 0, sizeof(f.shadowX));
	memset(f.shadowY, 0, sizeof(f.shadowY));
	memset(f.shadowZ, 0, sizeof(f.shadowZ));
	memset(f.shadowCascade, 0, sizeof(f.shadowCascade));
	memset(f.shadowSplits, 0, sizeof(f.shadowSplits));
	memset(f.shadowStep, 0, sizeof(f.shadowStep));
	memset(f.shadowDistances, 0, sizeof(f.shadowDistances));
	memset(f.shadowFade, 0, sizeof(f.shadowFade));
	mixFrame_ = false;
	const DirectionalLight &d = lighting_.directional;
	if (!shadows_.ready || !d.enabled || !d.castShadows || lengthSqr(d.direction) < 1e-12f)
		return false;

	const Matrix4 projection = camera.projection();
	const f32 p00 = projection.getCol0().getX(), p11 = projection.getCol1().getY();
	const f32 spread = 1.0f / (p00 * p00) + 1.0f / (p11 * p11);
	const f32 n = camera.zNear();
	const f32 dist = std::min(camera.zFar(), std::max(d.shadowDistance, n * 2.0f));
	const u32 count = shadows_.cascades;
	mixFrame_ = d.mixCascades && count > 1;
	// Without: a line, for shaders that mix all the same (a game's own).
	const f32 mix = mixFrame_ ? kShadowMix : 0.001f;
	const f32 lambda = std::min(1.0f, std::max(0.0f, d.shadowSplit));
	f32 split[kMaxShadowCascades + 1];
	split[0] = n;
	for (u32 i = 1; i <= count; ++i) {
		const f32 t = static_cast<f32>(i) / static_cast<f32>(count);
		split[i] = lambda * n * powf(dist / n, t) + (1.0f - lambda) * (n + (dist - n) * t);
	}
	split[count] = dist;

	const Matrix4 invView = orthoInverse(view);
	const Vector3 dir = normalize(d.direction);
	const Vector3 up = fabsf(dir.getY()) < 0.99f ? Vector3::yAxis() : Vector3::xAxis();
	const Matrix4 lightView = Matrix4::lookAt(Point3(0.0f), Point3(dir), up);
	f32 cx[kMaxShadowCascades], cy[kMaxShadowCascades], cr[kMaxShadowCascades];
	f32 nearest = 1e30f, farthest = -1e30f;	// light-space distances along the light
	f32 minX = 1e30f, maxX = -1e30f, minY = 1e30f, maxY = -1e30f;
	for (u32 i = 0; i < count; ++i) {
		f32 c, r;
		sliceSphere(i ? split[i] * (1.0f - mix) : split[i], split[i + 1], spread, c, r);
		const Point3 centre((invView * Point3(0.0f, 0.0f, -c)).getXYZ());
		const Vector4 lc = lightView * centre;
		const f32 texel = 2.0f * r / static_cast<f32>(shadows_.size);
		cx[i] = floorf(lc.getX() / texel + 0.5f) * texel;
		cy[i] = floorf(lc.getY() / texel + 0.5f) * texel;
		cr[i] = r;
		nearest = std::min(nearest, -lc.getZ() - r);
		farthest = std::max(farthest, -lc.getZ() + r);
		minX = std::min(minX, cx[i] - r);
		maxX = std::max(maxX, cx[i] + r);
		minY = std::min(minY, cy[i] - r);
		maxY = std::max(maxY, cy[i] + r);
	}
	nearest -= d.shadowDistance;	// casters this far beyond the view towards the light
	const f32 range = farthest - nearest;
	shadows_.view = lightView;
	for (u32 i = 0; i < count; ++i)
		shadows_.projection[i] =
			Matrix4::orthographic(cx[i] - cr[i], cx[i] + cr[i], cy[i] - cr[i], cy[i] + cr[i], nearest, farthest);
	shadows_.bounds = Matrix4::orthographic(minX, maxX, minY, maxY, nearest, farthest) * lightView;

	// View space -> light space: x / count, -y (rows top down), depth (-z - nearest) / range.
	const Matrix4 m = lightView * invView;
	const f32 inv = 1.0f / static_cast<f32>(count);
	for (u32 c = 0; c < 4; ++c) {
		const Vector4 col = m.getCol(c);
		f.shadowX[c] = col.getX() * inv;
		f.shadowY[c] = -col.getY();
		f.shadowZ[c] = (-col.getZ() - (c == 3 ? nearest : 0.0f)) / range;
	}
	// Cascade i, its map at x = i / count in the atlas: u = (i + (x - (cx - r)) / 2r) / count,
	// v = (-y + (cy + r)) / 2r; the normal offset in view units. The shader reads cascade 0 or
	// 2 and 1 or 3: constants 2 and 3 hold the change from two cascades before, of the normal offset
	// from the one before.
	f32 all[kMaxShadowCascades][4];
	for (u32 i = 0; i < kMaxShadowCascades; ++i) {
		const u32 k = std::min(i, count - 1);
		const f32 scale = 0.5f / cr[k];
		const f32 cur[4] = { scale, (static_cast<f32>(k) + (cr[k] - cx[k]) * scale) * inv, (cy[k] + cr[k]) * scale,
							 kShadowNormalOffset * 2.0f * cr[k] / static_cast<f32>(shadows_.size) };
		for (u32 j = 0; j < 4; ++j) {
			const u32 step = j == 3 ? 1 : 2;
			all[i][j] = cur[j];
			f.shadowCascade[i][j] = i < step ? cur[j] : cur[j] - all[i - step][j];
			if (i)
				f.shadowStep[i - 1][j] = cur[j] - all[i - 1][j];
		}
	}
	for (u32 i = 0; i < 3; ++i) {
		f.shadowSplits[i] = i + 1 < count ? 1.0f / (mix * split[i + 1]) : 0.0f;
		f.shadowDistances[i] = i + 1 < count ? split[i + 1] : 1e30f;
	}
	f.shadowSplits[3] = 1.0f - 1.0f / mix;
	// 1 up to 90 % of the distance, 0 at it.
	f.shadowFade[0] = -10.0f / dist;
	f.shadowFade[1] = 10.0f;
	return true;
}

// Depth only, from the light: the casters with the Unlit shaders (their alpha for the alpha
// test), with slope-scaled polygon offset.
void Scene::drawShadowMap(Renderer &renderer)
{
	gcmContextData *ctx = renderer.context();
	const u64 frame = renderer.frameIndex();
	renderer.setDepthTarget(shadows_.map);
	renderer.clearDepth();
	rsxSetPolygonOffsetFillEnable(ctx, GCM_TRUE);
	rsxSetPolygonOffset(ctx, kShadowSlope, kShadowUnits);

	const ShaderProgram *boundShader = nullptr;
	const Material *boundMaterial = nullptr;
	MaterialState state;
	u32 drawn = 0;
	for (u32 c = 0; c < shadows_.cascades; ++c) {
		renderer.setViewport(c * shadows_.size, 0, shadows_.size, shadows_.size);
		const Frustum frustum(shadows_.projection[c] * shadows_.view);
		for (u32 i = 0; i < casterCount_; ++i) {
			const DrawItem &item = casters_[i];
			if (!frustum.intersectsSphere(Point3(item.centre[0], item.centre[1], item.centre[2]), item.radius))
				continue;
			const Material &mat = *item.node->material_;
			ShaderProgram *shader = &shadows_.caster[item.jointCount ? 1 : 0];
			applyAlphaTest(renderer, alphaTestCutoff(mat), state);
			applyCulling(renderer, mat.doubleSided, state);
			if (shader != boundShader) {
				shader->setFrame(frame);
				shader->bind(ctx);
				boundShader = shader;
				boundMaterial = nullptr;
			}
			drawItem(ctx, *shader, item, shadows_.view, shadows_.projection[c], boundMaterial, renderer);
			++drawn;
		}
	}
	resetMaterialState(renderer, state);
	rsxSetPolygonOffsetFillEnable(ctx, GCM_FALSE);
	NUCLEUS_STAT(stats_.shadowCasters = drawn);
	renderer.setMainTarget();
	renderer.invalidateTextureCache();
}

Result Scene::initSpotShadows(Renderer &renderer, u32 size, u32 maps)
{
	if (!nodes_ || !renderer.initialized())
		return Result::ErrNotInitialized;
	if (spotShadows_.ready)
		return Result::Ok;
	if (size < 64 || maps < 1 || maps > kMaxSpotShadows || size * maps > Texture::kMaxSize)
		return Result::ErrInvalidArgument;
	const u32 width = size * maps;
	u32 pitch = gcmGetTiledPitchSize(width * 4);
	if (pitch < width * 4)
		pitch = (width * 4 + 63) & ~63u;
	Result r = spotShadows_.map.createRenderTarget(width, size, pitch, true, 2, TextureFormat::Depth24);
	if (ok(r)) r = BuiltinShaders::load(spotShadows_.caster[0], BuiltinShaders::Id::Unlit);
	if (ok(r)) r = BuiltinShaders::load(spotShadows_.caster[1], BuiltinShaders::Id::UnlitSkinned);
	if (!ok(r)) {
		releaseSpotShadows();
		return r;
	}
	spotShadows_.map.sampler().filter = TextureFilter::Bilinear;	// 4 compares blended: soft edges
	spotShadows_.size = size;
	spotShadows_.maps = maps;
	spotShadows_.ready = true;
	printf("nucleus: spot shadows, %u maps of %u x %u, %s\n", maps, size, size,
		   spotShadows_.map.tiled() ? "tiled" : "linear");
	return Result::Ok;
}

void Scene::releaseSpotShadows()
{
	spotShadows_.map.release();
	spotShadows_.odd.release();
	for (Texture &t : spotShadows_.host)
		t.release();
	spotShadows_.onSpus = spotShadows_.copied = false;
	for (ShaderProgram &s : spotShadows_.caster)
		s.release();
	spotShadows_.ready = false;
	spotShadows_.count = 0;
}

Result Scene::setSpotShadowsOnSpus(Renderer &renderer, bool on)
{
	SpotShadows &s = spotShadows_;
	if (!on) {
		s.onSpus = false;
		return Result::Ok;
	}
	if (!s.ready || !deferred_.spuReady)
		return Result::ErrNotInitialized;
	if (!s.odd.valid()) {
		Result r = s.odd.createRenderTarget(s.map.width(), s.map.height(), s.map.pitch(), true, 2, TextureFormat::Depth24);
		for (Texture &t : s.host)
			if (ok(r)) r = t.createInHostMemory(renderer, s.map.width(), s.map.height());
		if (!ok(r)) {
			s.odd.release();
			for (Texture &t : s.host)
				t.release();
			return r;
		}
		s.odd.sampler() = s.map.sampler();
	}
	s.onSpus = true;
	return Result::Ok;
}

// Copied maps are drawn before the G-buffer: in a split frame the forward passes of the frame
// before still read theirs then, so the frames take turns.
const Texture &Scene::spotShadowMap(const Renderer &renderer) const
{
	return spotShadows_.copied && renderer.frameIndex() % 2 ? spotShadows_.odd : spotShadows_.map;
}

// Gives the shadow-casting spot lights in view that cover the most of the screen a map each
// (by the sphere around the cone: its radius over its distance from the camera; a camera
// inside it first). The map: a perspective view down the cone (a little wider than it, so the soft edge of the lookup stays inside), from 1 % of the
// range to the range. The receivers get the rows from view space into their map in the atlas
// (projective) and the normal offset per unit of distance (about a texel's size there).
void Scene::prepareSpotShadows(const Matrix4 &view, const Frustum &frustum)
{
	memset(spotShadowSlot_, -1, sizeof(spotShadowSlot_));
	SpotShadows &s = spotShadows_;
	s.count = 0;
	if (!s.ready)
		return;
	const Matrix4 invView = orthoInverse(view);
	const f32 inv = 1.0f / static_cast<f32>(s.maps);
	// The candidates and their size on screen; the largest s.maps of them.
	struct Candidate {
		u16 light;
		f32 size;
	};
	Candidate candidates[kMaxPointLights];
	u32 found = 0;
	for (u32 li = 0; li < kMaxPointLights; ++li) {
		const PointLight &light = lighting_.points[li];
		if (!light.castShadows || light.spotAngle <= 0.0f || light.spotAngle > degToRad(80.0f))
			continue;
		ViewLight v;
		if (!viewLight(light, view, frustum, v) || !v.isSpot)
			continue;
		const f32 gap = length(v.boundView) - v.boundRadius;	// < 0: the camera is inside
		candidates[found++] = { static_cast<u16>(li), gap <= 0.0f ? 1e30f : v.boundRadius / gap };
	}
	const u32 chosen = std::min(found, s.maps);
	std::partial_sort(candidates, candidates + chosen, candidates + found,
					  [](const Candidate &a, const Candidate &b) { return a.size > b.size; });
	for (u32 c = 0; c < chosen; ++c) {
		const u32 li = candidates[c].light;
		const PointLight &light = lighting_.points[li];
		ViewLight v;
		viewLight(light, view, frustum, v);
		Vector3 axis = light.direction;
		if (light.node)
			axis = (light.node->worldMatrix() * Vector4(axis, 0.0f)).getXYZ();
		axis = normalize(axis);
		const u32 k = s.count++;
		spotShadowSlot_[li] = static_cast<s8>(k);
		const f32 fovy = 2.0f * light.spotAngle + degToRad(4.0f);
		const Vector3 up = fabsf(axis.getY()) < 0.99f ? Vector3::yAxis() : Vector3::xAxis();
		s.view[k] = Matrix4::lookAt(v.world, v.world + axis, up);
		s.projection[k] = Matrix4::perspective(fovy, 1.0f, light.range * 0.01f, light.range);
		s.centre[k][0] = v.boundWorld.getX();
		s.centre[k][1] = v.boundWorld.getY();
		s.centre[k][2] = v.boundWorld.getZ();
		s.centre[k][3] = v.boundRadius;
		// Clip -> the map: u = (k + 0.5 x / w + 0.5) / maps, v = 0.5 - 0.5 y / w, depth
		// 0.5 z / w + 0.5, each times w.
		const Matrix4 m = s.projection[k] * s.view[k] * invView;
		for (u32 c = 0; c < 4; ++c) {
			const Vector4 col = m.getCol(c);
			const f32 x = col.getX(), y = col.getY(), z = col.getZ(), w = col.getW();
			s.rows[k][0][c] = 0.5f * inv * x + (static_cast<f32>(k) + 0.5f) * inv * w;
			s.rows[k][1][c] = -0.5f * y + 0.5f * w;
			s.rows[k][2][c] = 0.5f * z + 0.5f * w;
			s.rows[k][3][c] = w;
		}
		s.params[k][0] = kShadowNormalOffset * 2.0f * tanf(0.5f * fovy) / static_cast<f32>(s.size);
		s.params[k][1] = s.params[k][2] = s.params[k][3] = 0.0f;
	}
	NUCLEUS_STAT(stats_.spotShadows = s.count);
}

bool Scene::spotCaster(const Point3 &centre, f32 radius) const
{
	for (u32 k = 0; k < spotShadows_.count; ++k) {
		const f32 *c = spotShadows_.centre[k];
		const f32 dx = centre.getX() - c[0], dy = centre.getY() - c[1], dz = centre.getZ() - c[2];
		const f32 reach = c[3] + radius;
		if (dx * dx + dy * dy + dz * dz < reach * reach)
			return true;
	}
	return false;
}

// As drawShadowMap, one map per shadowed spot light.
void Scene::drawSpotShadowMaps(Renderer &renderer)
{
	gcmContextData *ctx = renderer.context();
	const u64 frame = renderer.frameIndex();
	SpotShadows &s = spotShadows_;
	const Texture &map = spotShadowMap(renderer);
	renderer.setDepthTarget(map);
	renderer.clearDepth();
	rsxSetPolygonOffsetFillEnable(ctx, GCM_TRUE);
	rsxSetPolygonOffset(ctx, kShadowSlope, kShadowUnits);

	const ShaderProgram *boundShader = nullptr;
	const Material *boundMaterial = nullptr;
	MaterialState state;
	u32 drawn = 0;
	for (u32 k = 0; k < s.count; ++k) {
		renderer.setViewport(k * s.size, 0, s.size, s.size);
		const Frustum frustum(s.projection[k] * s.view[k]);
		for (u32 i = 0; i < casterCount_; ++i) {
			const DrawItem &item = casters_[i];
			if (!frustum.intersectsSphere(Point3(item.centre[0], item.centre[1], item.centre[2]), item.radius))
				continue;
			const Material &mat = *item.node->material_;
			ShaderProgram *shader = &s.caster[item.jointCount ? 1 : 0];
			applyAlphaTest(renderer, alphaTestCutoff(mat), state);
			applyCulling(renderer, mat.doubleSided, state);
			if (shader != boundShader) {
				shader->setFrame(frame);
				shader->bind(ctx);
				boundShader = shader;
				boundMaterial = nullptr;
			}
			drawItem(ctx, *shader, item, s.view[k], s.projection[k], boundMaterial, renderer);
			++drawn;
		}
	}
	resetMaterialState(renderer, state);
	rsxSetPolygonOffsetFillEnable(ctx, GCM_FALSE);
	NUCLEUS_STAT(stats_.spotShadowCasters = drawn);
	renderer.setMainTarget();
	if (s.copied) {
		// As the G-buffer's copy: the RSX's back end copies them once they are drawn.
		const Texture &host = s.host[frame % 2];
		for (u32 k = 0; k < s.count; ++k)
			rsxSetTransferImage(ctx, GCM_TRANSFER_LOCAL_TO_MAIN, host.offset() + k * s.size * 4, host.pitch(), 0, 0,
								map.offset() + k * s.size * 4, map.pitch(), 0, 0, s.size, s.size, 4);
	}
	renderer.invalidateTextureCache();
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
	const Color &above = lighting_.ambient, &below = lighting_.ambientGround;
	setColor(f.ambient, above, 1.0f);
	setColor(f.ambientMean, Color((above.r + below.r) * 0.5f, (above.g + below.g) * 0.5f, (above.b + below.b) * 0.5f),
			 1.0f);
	setColor(f.ambientUp, Color((above.r - below.r) * 0.5f, (above.g - below.g) * 0.5f, (above.b - below.b) * 0.5f),
			 1.0f);
	// Rows from view space into world space: the columns of the view's rotation.
	const Matrix3 rotation = view.getUpper3x3();
	setVector(f.env[0], rotation.getCol0(), env_ ? envStrength_ : 0.0f);
	setVector(f.env[1], rotation.getCol1(), 0.0f);
	setVector(f.env[2], rotation.getCol2(), 0.0f);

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
	shader.setFragmentConst(ctx, p.ambientColor, p.ambientUp ? f.ambientMean : f.ambient);
	shader.setFragmentConst(ctx, p.ambientUp, f.ambientUp);
	for (u32 i = 0; i < 3; ++i)
		shader.setFragmentConst(ctx, p.env[i], f.env[i]);
	shader.setFragmentConst(ctx, p.dirLightDirection, f.dirDirection);
	shader.setFragmentConst(ctx, p.dirLightColor, f.dirColor);
	shader.setFragmentConst(ctx, p.deferredParams, f.deferredParams);
	shader.setFragmentConst(ctx, p.shadowX, f.shadowX);
	shader.setFragmentConst(ctx, p.shadowY, f.shadowY);
	shader.setFragmentConst(ctx, p.shadowZ, f.shadowZ);
	for (u32 i = 0; i < kMaxShadowCascades; ++i)
		shader.setFragmentConst(ctx, p.shadowCascade[i], f.shadowCascade[i]);
	shader.setFragmentConst(ctx, p.shadowSplits, f.shadowSplits);
	for (u32 i = 0; i < kMaxShadowCascades - 1; ++i)
		shader.setFragmentConst(ctx, p.shadowStep[i], f.shadowStep[i]);
	shader.setFragmentConst(ctx, p.shadowDistances, f.shadowDistances);
	shader.setFragmentConst(ctx, p.shadowFade, f.shadowFade);
}

void Scene::drawItem(gcmContextData *ctx, ShaderProgram &shader, const DrawItem &item, const Matrix4 &view,
					 const Matrix4 &projection, const Material *&boundMaterial, Renderer &renderer,
					 f32 alphaScale, bool drawMesh) const
{
	const SceneNode *node = item.node;
	const Material *mat = node->material_;
	const ShaderProgram::StandardParams &p = shader.standardParams();
	if (mat != boundMaterial) {
		const Color &d = mat->diffuse;
		const Color &s = mat->specular;
		shader.setVertexConst(ctx, p.materialDiffuse, Vector4(d.r, d.g, d.b, d.a * alphaScale));
		shader.setVertexConst(ctx, p.materialSpecular, Vector4(s.r, s.g, s.b, mat->shininess));
		if (p.uvTransform)
			shader.setVertexConst(ctx, p.uvTransform, mat->uvTransform);
		if (p.diffuseMap >= 0) {
			const Texture *map = mat->diffuseMap && mat->diffuseMap->valid() ? mat->diffuseMap : &white_;
			map->bind(renderer, static_cast<u32>(p.diffuseMap));
		}
		if (p.normalMap >= 0) {
			const Texture *map = mat->normalMap && mat->normalMap->valid() ? mat->normalMap : &flat_;
			map->bind(renderer, static_cast<u32>(p.normalMap), true);
		}
		if (p.weightMap >= 0) {
			const Texture *map = mat->weightMap && mat->weightMap->valid() ? mat->weightMap : &red_;
			map->bind(renderer, static_cast<u32>(p.weightMap));
		}
		for (u32 i = 0; i < 3; ++i) {
			if (p.layerMap[i] >= 0) {
				const Texture *map = mat->layerMaps[i] && mat->layerMaps[i]->valid() ? mat->layerMaps[i] : &white_;
				map->bind(renderer, static_cast<u32>(p.layerMap[i]));
			}
		}
		if (p.shadowMap >= 0)
			(shadowFrame_ ? shadows_.map : white_).bind(renderer, static_cast<u32>(p.shadowMap));
		if (p.lightBuffer >= 0)
			(item.deferred ? (spuFrame_ && !spuLightsOnGpu() ? deferred_.lightHost[renderer.frameIndex() % 2]
															: deferred_.lightBuffer)
						   : black_)
				.bind(renderer, static_cast<u32>(p.lightBuffer));
		if (p.aoBuffer >= 0)
			(item.deferred && aoFrame_ ? deferred_.aoHost[renderer.frameIndex() % 2] : white_)
				.bind(renderer, static_cast<u32>(p.aoBuffer));
		if (p.normalBuffer >= 0)
			gbufferNormals(renderer).bind(renderer, static_cast<u32>(p.normalBuffer));
		if (p.envMap >= 0)
			(env_ ? *env_ : blackCube_).bind(renderer, static_cast<u32>(p.envMap));
		if (p.envLod)
			shader.setVertexConst(ctx, p.envLod, Vector4(envLod(mat->shininess), 0.0f, 0.0f, 0.0f));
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

	if (drawMesh)
		node->mesh_->draw(renderer);
}

void Scene::drawQueue(Renderer &renderer, const Camera &camera, bool blended)
{
	gcmContextData *ctx = renderer.context();
	const Matrix4 view = camera.view();
	const Matrix4 projection = camera.projection();

	const u64 frame = renderer.frameIndex();
	const ShaderProgram *boundShader = nullptr;
	const Material *boundMaterial = nullptr;
	MaterialState state;

	for (u32 i = 0; i < drawCount_; ++i) {
		if ((draws_[i].layer == LayerBlended) != blended)
			continue;
		const Material &mat = *draws_[i].node->material_;
		ShaderProgram *const material = baseShader(mat);
		ShaderProgram *const own = sunShader(material);
		ShaderProgram *shader = draws_[i].relief ? sunShader(reliefShader(material, draws_[i])) : own;

		if (mat.blend != state.blend) {
			applyBlend(ctx, mat.blend);
			state.blend = mat.blend;
		}
		applyAlphaTest(renderer, alphaTestCutoff(mat), state);
		applyCulling(renderer, mat.doubleSided, state);

		// Draws are sorted by shader, so each shader is bound about once per frame: patch its
		// per-frame fragment constants into this frame's ucode copy, then load it.
		const auto draw = [&](ShaderProgram *s, bool mesh = true) {
			if (s != boundShader) {
				s->setFrame(frame);
				if (s->standardParams().usesLighting())
					uploadLights(ctx, *s);
				s->bind(ctx);
				boundShader = s;
				boundMaterial = nullptr;	// constants are per program: re-send the material
			}
			drawItem(ctx, *s, draws_[i], view, projection, boundMaterial, renderer, 1.0f, mesh);
		};
		// Relief in part of the object: its shader there, the object's own around it. (Deferred
		// lost 0.13 ms by it: its relief shaders cost little more than the object's own.)
		PixelRect part;
		if (shader != own && spuFrame_ && reliefPart(draws_[i], view, projection, renderer, part)) {
			renderer.setScissor(part.x, part.y, part.w, part.h);
			draw(shader);
			draw(own, false);
			drawAround(renderer, *draws_[i].node->mesh_, { 0, 0, renderer.width(), renderer.height() }, part);
			renderer.resetScissor();
		} else {
			draw(shader);
		}
	}
	if (blended) {
		renderer.gpuMark(kGpuMarkParticles);
		if (particleCount_)
			drawParticles(renderer, state, view, projection);
	} else {
		// Here, not after the light passes: behind them (the spot masks clear the stencil) the full
		// screen quad cost 0.24 ms more (camera_demo, row view).
		drawBackground(renderer, state, view, projection);
	}
	resetMaterialState(renderer, state);
}

void Scene::drawParticles(Renderer &renderer, MaterialState &state, const Matrix4 &view, const Matrix4 &projection)
{
	gcmContextData *ctx = renderer.context();
	const Matrix4 viewProj = projection * view;
	// Soft particles: view distance = w / (depth + z), as the fog's (PostProcess).
	const f32 depthZ = (projection.getCol2().getZ() - 1.0f) * 0.5f;
	const f32 depthW = projection.getCol3().getZ() * 0.5f;
	bool depthFresh = false;
	for (u32 i = 0; i < particleCount_; ++i) {
		const ParticleSystem &ps = *particles_[i];
		const Material *mat = ps.material();
		ShaderProgram *shader = mat ? sunShader(baseShader(*mat)) : nullptr;
		if (!shader || !shader->valid())
			continue;
		if (mat->blend != state.blend) {
			applyBlend(ctx, mat->blend);
			state.blend = mat->blend;
		}
		applyAlphaTest(renderer, alphaTestCutoff(*mat), state);
		applyCulling(renderer, mat->doubleSided, state);
		shader->setFrame(renderer.frameIndex());
		if (shader->standardParams().usesLighting())
			uploadLights(ctx, *shader);
		shader->bind(ctx);

		// The quads are in world space: the identity model matrix.
		const ShaderProgram::StandardParams &p = shader->standardParams();
		const Color &d = mat->diffuse;
		const Color &s = mat->specular;
		shader->setVertexConst(ctx, p.materialDiffuse, Vector4(d.r, d.g, d.b, d.a));
		shader->setVertexConst(ctx, p.materialSpecular, Vector4(s.r, s.g, s.b, mat->shininess));
		if (p.uvTransform)
			shader->setVertexConst(ctx, p.uvTransform, mat->uvTransform);
		if (p.diffuseMap >= 0) {
			const Texture *map = mat->diffuseMap && mat->diffuseMap->valid() ? mat->diffuseMap : &white_;
			map->bind(renderer, static_cast<u32>(p.diffuseMap));
		}
		shader->setVertexConst(ctx, p.modelViewProj, viewProj);
		if (p.modelView)
			shader->setVertexConst(ctx, p.modelView, view);
		if (p.model)
			shader->setVertexConst(ctx, p.model, Matrix4::identity());
		if (p.normalMatrix)
			shader->setVertexConst(ctx, p.normalMatrix, Matrix4(view.getUpper3x3(), Vector3(0.0f)));
		rsxProgramConst *softParams = shader->vertexConst("softParams");
		const s32 depthUnit = shader->textureUnit("depthBuffer");
		if (softParams && depthUnit >= 0) {
			if (!depthFresh) {
				renderer.invalidateTextureCache();	// the depth buffer was just drawn
				depthFresh = true;
			}
			renderer.bindDepthTexture(static_cast<u32>(depthUnit));
			const bool soft = ps.softness() > 0.0f;
			shader->setVertexConst(ctx, softParams,
								   Vector4(soft ? 1.0f / ps.softness() : 0.0f, soft ? 0.0f : 1.0f, depthZ, depthW));
		}
		ps.draw(renderer);
	}
}

Result Scene::loadDecalShader(DecalShader &shader, u32 id)
{
	const Result r = BuiltinShaders::load(shader.program, static_cast<BuiltinShaders::Id>(id));
	if (!ok(r))
		return r;
	static const char *const kNames[4] = { "decalSize", "decalCamera", "decalScale", "decalFade" };
	for (u32 i = 0; i < 4; ++i)
		shader.consts[i] = shader.program.vertexConst(kNames[i]);
	static const char *const kAxes[3] = { "decalAxisX", "decalAxisY", "decalAxisZ" };
	for (u32 i = 0; i < 3; ++i)
		shader.axes[i] = shader.program.vertexConst(kAxes[i]);
	shader.depthUnit = shader.program.textureUnit("depthBuffer");
	return shader.depthUnit >= 0 ? Result::Ok : Result::ErrInvalidData;
}

// The state for the decals' boxes, their shader and the depth buffer as its texture.
void Scene::beginDecals(Renderer &renderer, DecalShader &shader)
{
	gcmContextData *ctx = renderer.context();
	rsxSetDepthWriteEnable(ctx, GCM_FALSE);
	// The back faces, where the surface lies in front of them: right with the camera inside
	// the box too. Depth cull would drop just those pixels.
	rsxSetCullFace(ctx, GCM_CULL_FRONT);
	rsxSetCullFaceEnable(ctx, GCM_TRUE);
	rsxSetDepthFunc(ctx, GCM_GEQUAL);
	renderer.setZCull(false, false);
	renderer.invalidateTextureCache();	// the depth buffer was just drawn
	shader.program.setFrame(renderer.frameIndex());
	shader.program.bind(ctx);
	renderer.bindDepthTexture(static_cast<u32>(shader.depthUnit));
}

void Scene::endDecals(Renderer &renderer)
{
	gcmContextData *ctx = renderer.context();
	rsxSetDepthWriteEnable(ctx, GCM_TRUE);
	rsxSetDepthFunc(ctx, GCM_LESS);
	renderer.setCullMode(renderer.cullMode());
	renderer.setZCull(true, false);
}

// The constants both decal shaders take (nucleus_decal.vcg).
void Scene::setDecal(gcmContextData *ctx, const DecalShader &shader, const Decal &decal, const Camera &camera) const
{
	const ShaderProgram &program = shader.program;
	const ShaderProgram::StandardParams &p = program.standardParams();
	const Matrix4 projection = camera.projection();
	const f32 depthZ = (projection.getCol2().getZ() - 1.0f) * 0.5f;
	const f32 depthW = projection.getCol3().getZ() * 0.5f;
	const f32 sx = decal.size.getX(), sy = decal.size.getY(), sz = decal.size.getZ();
	const Matrix4 model = Matrix4::translation(Vector3(decal.position)) * Matrix4::rotation(decal.orientation) *
						  Matrix4::scale(decal.size);
	const Vector3 eye = rotate(conj(decal.orientation), camera.position() - decal.position);
	const f32 cosStart = cosf(decal.fadeStart), cosEnd = cosf(decal.fadeEnd);
	const f32 slope = 1.0f / std::max(cosStart - cosEnd, 1e-3f);
	program.setVertexConst(ctx, p.modelViewProj, projection * camera.view() * model);
	program.setVertexConst(ctx, p.materialDiffuse,
						   Vector4(decal.color.r, decal.color.g, decal.color.b, decal.color.a));
	program.setVertexConst(ctx, p.uvTransform, decal.uvTransform);
	program.setVertexConst(ctx, shader.consts[0], Vector4(decal.size, 0.0f));
	program.setVertexConst(ctx, shader.consts[1], Vector4(eye, depthZ));
	program.setVertexConst(ctx, shader.consts[2], Vector4(2.0f / sx, 2.0f / sy, 2.0f / sz, depthW));
	program.setVertexConst(ctx, shader.consts[3],
						   Vector4(1.0f / std::max(decal.edgeFade, 1e-3f), slope, -cosEnd * slope, 0.0f));
}

// After the light passes, in their colour target: dst * src, no depth writes.
void Scene::drawDecals(Renderer &renderer, const Camera &camera, const Frustum &frustum)
{
	if (!decalCount_ || !decalShader_.program.valid())
		return;
	gcmContextData *ctx = renderer.context();
	const DecalShader *bound = nullptr;
	u32 drawn = 0;
	for (u32 i = 0; i < decalCount_; ++i) {
		const Decal &decal = *decals_[i];
		if (!decal.visible || !decal.texture || !decal.texture->valid() ||
			!frustum.intersectsSphere(decal.position, static_cast<f32>(length(decal.size)) * 0.5f))
			continue;
		DecalShader *const shader = deferredFrame_ && decal.cleanEdges && normalsUnder(decal)
										? (spuFrame_ ? &deferred_.normalsDecalPacked : &deferred_.normalsDecal)
										: &decalShader_;
		if (drawn++ == 0) {
			rsxSetBlendFunc(ctx, GCM_DST_COLOR, GCM_ZERO, GCM_ZERO, GCM_ONE);
			rsxSetBlendEquation(ctx, GCM_FUNC_ADD, GCM_FUNC_ADD);
			rsxSetBlendEnable(ctx, GCM_TRUE);
		}
		if (shader != bound) {
			beginDecals(renderer, *shader);
			if (shader != &decalShader_)
				gbufferNormals(renderer).bind(renderer, static_cast<u32>(shader->program.standardParams().normalBuffer));
			bound = shader;
		}
		setDecal(ctx, *shader, decal, camera);
		if (shader != &decalShader_) {
			const Matrix3 toView = camera.view().getUpper3x3() * Matrix3(decal.orientation);
			// Texels per unit along the box's x and z, and twice a pixel's larger side at view distance 1
			// in texels: the shader works out the mip level itself.
			const f32 texelsX = fabsf(decal.uvTransform.getX()) * static_cast<f32>(decal.texture->width()) /
								static_cast<f32>(decal.size.getX());
			const f32 texelsZ = fabsf(decal.uvTransform.getY()) * static_cast<f32>(decal.texture->height()) /
								static_cast<f32>(decal.size.getZ());
			const Matrix4 projection = camera.projection();
			const f32 pixel = 2.0f * std::max(2.0f / (projection.getCol0().getX() * static_cast<f32>(renderer.width())),
											  2.0f / (projection.getCol1().getY() * static_cast<f32>(renderer.height())));
			const f32 w[3] = { texelsX, pixel * std::max(texelsX, texelsZ), texelsZ };
			for (u32 a = 0; a < 3; ++a)
				shader->program.setVertexConst(ctx, shader->axes[a], Vector4(toView.getCol(a), w[a]));
		}
		decal.texture->bind(renderer, static_cast<u32>(shader->program.standardParams().diffuseMap));
		decalBox_.draw(renderer);
	}
	if (!drawn)
		return;
	NUCLEUS_STAT(stats_.decals = drawn);
	rsxSetBlendEnable(ctx, GCM_FALSE);
	endDecals(renderer);
}

// The frame's decals with relief: none in forward lighting, which stores no normals.
void Scene::prepareRelief(const Frustum &frustum, const Camera &camera, const Renderer &renderer)
{
	reliefCount_ = 0;
	if (!deferredFrame_ || !decalBox_.valid())
		return;
	for (u32 i = 0; i < decalCount_; ++i) {
		const Decal &d = *decals_[i];
		if (d.visible && d.normalMap && d.normalMap->valid() && d.relief != 0.0f && d.color.a > 0.0f &&
			frustum.intersectsSphere(d.position, static_cast<f32>(length(d.size)) * 0.5f)) {
			ScissorRect r;
			if (!boxScissor(d, camera.view(), camera.projection(), camera.zNear(), renderer.width(),
							renderer.height(), r))
				continue;
			reliefRects_[reliefCount_] = { r.x, r.y, r.w, r.h };
			relief_[reliefCount_++] = &d;
		}
	}
	NUCLEUS_STAT(stats_.reliefDecals = reliefCount_);
}

// Whether a sphere reaches into a decal's box.
static bool reaches(const Decal &d, const Point3 &centre, f32 radius)
{
	const Vector3 local = rotate(conj(d.orientation), centre - d.position);
	const Vector3 outside = maxPerElem(absPerElem(local) - d.size * 0.5f, Vector3(0.0f));
	return lengthSqr(outside) < radius * radius;
}

// Whether the G-buffer holds the normals of every surface in the decal's box: not those of
// materials with shaders of their own.
bool Scene::normalsUnder(const Decal &decal) const
{
	for (u32 i = 0, left = foreignCount_; left && i < drawCount_; ++i) {
		const DrawItem &item = draws_[i];
		if (item.layer == LayerBlended || item.deferred)
			continue;
		--left;
		if (reaches(decal, Point3(item.centre[0], item.centre[1], item.centre[2]), item.radius))
			return false;
	}
	return true;
}

// The G-buffer for the passes after it. DeferredSpu: a split frame's own copy, as the next frame's
// G-buffer was drawn over the target.
const Texture &Scene::gbufferNormals(const Renderer &renderer) const
{
	return !spuFrame_		  ? deferred_.normal
		   : spuLightsOnGpu() ? deferred_.packed
							  : deferred_.packedHost[renderer.frameIndex() % 2];
}

// Those whose box a sphere reaches into, a bit each.
u64 Scene::underRelief(const Point3 &centre, f32 radius) const
{
	u64 decals = 0;
	for (u32 i = 0; i < reliefCount_; ++i)
		if (reaches(*relief_[i], centre, radius))
			decals |= 1ull << i;
	return decals;
}

// The rectangle around the item's decals; false when that is half the pixels the item may cover or
// more, so that drawing the rest apart (drawAround()) does not pay off.
bool Scene::reliefPart(const DrawItem &item, const Matrix4 &view, const Matrix4 &projection, const Renderer &renderer,
					   PixelRect &part) const
{
	const Vector3 centre = (view * Point3(item.centre[0], item.centre[1], item.centre[2])).getXYZ();
	const f32 zNear = projection.getCol3().getZ() / (projection.getCol2().getZ() - 1.0f);
	ScissorRect whole;
	if (!lightScissor(centre, item.radius, projection, zNear, renderer.width(), renderer.height(), whole))
		return false;
	u32 x0 = renderer.width(), y0 = renderer.height(), x1 = 0, y1 = 0;
	for (u32 i = 0; i < reliefCount_; ++i) {
		if (!(item.relief >> i & 1))
			continue;
		const PixelRect &r = reliefRects_[i];
		x0 = std::min(x0, r.x);
		y0 = std::min(y0, r.y);
		x1 = std::max(x1, r.x + r.w);
		y1 = std::max(y1, r.y + r.h);
	}
	if (x0 >= x1 || y0 >= y1)
		return false;
	part = { x0, y0, x1 - x0, y1 - y0 };
	return part.w * part.h * 2 < whole.w * whole.h;
}

// The mesh in whole but not in part, which lies in it: up to four strips, so that no pixel is
// shaded twice. (Drawing all of it and leaving part to the depth or stencil test was slower than
// the relief shader everywhere: such pixels are shaded before they are dropped.) Leaves the
// scissor changed.
void Scene::drawAround(Renderer &renderer, const Mesh &mesh, const PixelRect &whole, const PixelRect &part)
{
	const u32 right = part.x + part.w, bottom = part.y + part.h;
	const PixelRect strips[4] = {
		{ whole.x, whole.y, whole.w, part.y - whole.y },
		{ whole.x, bottom, whole.w, whole.y + whole.h - bottom },
		{ whole.x, part.y, part.x - whole.x, part.h },
		{ right, part.y, whole.x + whole.w - right, part.h },
	};
	for (const PixelRect &s : strips) {
		if (!s.w || !s.h)
			continue;
		renderer.setScissor(s.x, s.y, s.w, s.h);
		mesh.draw(renderer);
	}
}

// In the G-buffer pass, after the objects: the decals tilt the normals just stored, in the
// target they read (nucleus_decal_relief.fcg).
void Scene::drawDecalRelief(Renderer &renderer, const Camera &camera)
{
	gcmContextData *ctx = renderer.context();
	DecalShader &shader = spuFrame_ ? deferred_.reliefDecalPacked : deferred_.reliefDecal;
	const Texture &target = spuFrame_ ? deferred_.packed : deferred_.normal;
	const ShaderProgram::StandardParams &p = shader.program.standardParams();
	const Matrix3 view = camera.view().getUpper3x3();
	beginDecals(renderer, shader);
	target.bind(renderer, static_cast<u32>(p.normalBuffer));
	for (u32 i = 0; i < reliefCount_; ++i) {
		const Decal &decal = *relief_[i];
		// What the objects and the decals before drew must be in memory before it is read back.
		rsxSetWaitForIdle(ctx);
		renderer.invalidateTextureCache();
		setDecal(ctx, shader, decal, camera);
		shader.program.setVertexConst(ctx, shader.axes[0], Vector4(view * rotate(decal.orientation, Vector3::xAxis()), decal.relief));
		shader.program.setVertexConst(ctx, shader.axes[2], Vector4(view * rotate(decal.orientation, Vector3::zAxis()), 0.0f));
		decal.normalMap->bind(renderer, static_cast<u32>(p.normalMap), true);
		decalBox_.draw(renderer);
	}
	endDecals(renderer);
}

// The shader that lights the item with the G-buffer's normal instead; shader itself when it is
// not one of the built-in Lit shaders.
ShaderProgram *Scene::reliefShader(ShaderProgram *shader, const DrawItem &item)
{
	const u32 skinned = item.jointCount ? 1 : 0;
	ShaderProgram *twin = nullptr;
	switch (BuiltinShaders::reliefTwin(*shader)) {
	case BuiltinShaders::ReliefTwin::Lit:
		twin = &(spuFrame_ ? deferred_.reliefPacked : deferred_.relief)[skinned];
		break;
	case BuiltinShaders::ReliefTwin::LitEnv:
		twin = &(spuFrame_ ? deferred_.reliefPacked : deferred_.relief)[2 + skinned];
		break;
	case BuiltinShaders::ReliefTwin::LitSpot:
		twin = spuFrame_ ? &deferred_.reliefSpot[skinned] : nullptr;
		break;
	case BuiltinShaders::ReliefTwin::None:
		break;
	}
	return twin && twin->valid() ? twin : shader;
}

// The shader that looks up one shadow cascade a pixel instead, in frames that mix none (without
// sun shadows too); shader itself when it is not one of the built-in Lit shaders.
ShaderProgram *Scene::sunShader(ShaderProgram *shader)
{
	if (mixFrame_ || !shader || !shader->valid())
		return shader;
	const void *fragment = BuiltinShaders::oneCascadeTwin(*shader), *vertex = shader->vertexProgram();
	if (!fragment)
		return shader;
	u32 i = 0;
	while (i < oneCascadeCount_ && (oneCascade_[i].vertex != vertex || oneCascade_[i].fragment != fragment))
		++i;
	if (i == kMaxOneCascade)
		return shader;
	OneCascade &twin = oneCascade_[i];
	if (i == oneCascadeCount_) {
		++oneCascadeCount_;
		twin.vertex = vertex;
		twin.fragment = fragment;
		const Result r = twin.program.load("lit_one", vertex, fragment);
		if (!ok(r))	// drawn with its own from now on: right, but slower
			printf("nucleus: shader for one shadow cascade not loaded: %s\n", resultString(r));
	}
	return twin.program.valid() ? &twin.program : shader;
}

bool Scene::addDecal(const Decal *decal)
{
	if (!decal || decalCount_ == kMaxDecals)
		return false;
	for (u32 i = 0; i < decalCount_; ++i)
		if (decals_[i] == decal)
			return false;
	decals_[decalCount_++] = decal;
	return true;
}

void Scene::removeDecal(const Decal *decal)
{
	for (u32 i = 0; i < decalCount_; ++i) {
		if (decals_[i] == decal) {
			for (u32 k = i + 1; k < decalCount_; ++k)
				decals_[k - 1] = decals_[k];
			decals_[--decalCount_] = nullptr;
			return;
		}
	}
}

bool Scene::addParticles(ParticleSystem *system)
{
	if (!system || particleCount_ == kMaxParticleSystems)
		return false;
	for (u32 i = 0; i < particleCount_; ++i)
		if (particles_[i] == system)
			return false;
	particles_[particleCount_++] = system;
	return true;
}

void Scene::removeParticles(ParticleSystem *system)
{
	for (u32 i = 0; i < particleCount_; ++i) {
		if (particles_[i] == system) {
			for (u32 k = i + 1; k < particleCount_; ++k)
				particles_[k - 1] = particles_[k];
			particles_[--particleCount_] = nullptr;
			return;
		}
	}
}

void Scene::setSky(const Texture *cubeMap, f32 intensity)
{
	sky_ = cubeMap && cubeMap->cube() ? cubeMap : nullptr;
	skyIntensity_ = intensity > 0.0f ? intensity : 0.0f;
}

void Scene::setEnvironment(const Texture *cubeMap, f32 strength)
{
	env_ = cubeMap && cubeMap->cube() ? cubeMap : nullptr;
	envStrength_ = strength > 0.0f ? strength : 0.0f;
}

void Scene::setAmbientOcclusion(const AmbientOcclusion *ao)
{
	aoOn_ = ao && ao->radius > 0.0f;
	if (aoOn_)
		ao_ = *ao;
}

// A Blinn-Phong highlight of exponent s is about sqrt(2 / s) radians wide; a level-0 texel of a
// cube map size texels wide spans about (pi / 2) / size. The level whose texels match:
// log2(size * sqrt(2 / s) * 2 / pi) = log2(size) - 0.15 - log2(s) / 2, no blurrier than 2 x 2
// texels a face (1 x 1 would make each face one flat colour).
f32 Scene::envLod(f32 shininess) const
{
	if (!env_)
		return 0.0f;
	const f32 size = static_cast<f32>(env_->width());
	f32 maxLod = log2f(size) - 1.0f;
	if (maxLod > static_cast<f32>(env_->levels() - 1))
		maxLod = static_cast<f32>(env_->levels() - 1);
	f32 lod = log2f(size) - 0.15f - 0.5f * log2f(shininess > 1.0f ? shininess : 1.0f);
	lod = lod > maxLod ? maxLod : lod;
	return lod > 0.0f ? lod : 0.0f;
}

// Where nothing was drawn the depth buffer still holds the far plane: a quad there, depth test
// LEQUAL, fills exactly those pixels (Zcull drops the covered tiles before they are shaded):
// with the sky, or on a scene target (no clear command) with the clear colour.
void Scene::drawBackground(Renderer &renderer, MaterialState &state, const Matrix4 &view,
						   const Matrix4 &projection)
{
	const bool sky = sky_ && skyReady_;
	if (!backgroundReady_ || (!sky && !renderer.sceneTarget()))
		return;
	gcmContextData *ctx = renderer.context();
	resetMaterialState(renderer, state);
	rsxSetCullFaceEnable(ctx, GCM_FALSE);
	rsxSetDepthWriteEnable(ctx, GCM_FALSE);
	rsxSetDepthFunc(ctx, GCM_LEQUAL);
	if (sky) {
		const Matrix4 rotation(view.getUpper3x3(), Vector3(0.0f));
		const f32 params[4] = { skyIntensity_, 0.0f, 0.0f, 0.0f };
		skyShader_.setFrame(renderer.frameIndex());
		skyShader_.bind(ctx);
		skyShader_.setVertexConst(ctx, skyMatrix_, inverse(projection * rotation));
		skyShader_.setVertexConst(ctx, skyParams_, params);
		sky_->bind(renderer, static_cast<u32>(skyUnit_));
	} else {
		const u32 argb = renderer.clearColor();
		const f32 color[4] = { ((argb >> 16) & 0xff) / 255.0f, ((argb >> 8) & 0xff) / 255.0f,
							   (argb & 0xff) / 255.0f, (argb >> 24) / 255.0f };
		const f32 farPlane[4] = { 0.0f, 0.0f, 1.0f, 0.0f };	// texelSize.z: the quad's depth
		backgroundShader_.setFrame(renderer.frameIndex());
		backgroundShader_.bind(ctx);
		backgroundShader_.setVertexConst(ctx, backgroundShader_.vertexConst("texelSize"), farPlane);
		backgroundShader_.setVertexConst(ctx, backgroundShader_.vertexConst("postParams"), color);
	}
	backgroundQuad_.draw(renderer);
	rsxSetDepthFunc(ctx, baseDepthFunc_);
	rsxSetDepthWriteEnable(ctx, GCM_TRUE);
	renderer.setCullMode(renderer.cullMode());
	renderer.setSceneTargetCovered();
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
// The reference value is in the target's format: 8 bits, or a half float on a float target (the
// RSX compares the fragment's alpha as the target stores it; 8 bits there let nearly every
// fragment through).
void Scene::applyAlphaTest(Renderer &renderer, f32 cutoff, MaterialState &state)
{
	gcmContextData *ctx = renderer.context();
	u32 ref = 0;	// the reference + 1, and bit 16 on a float target; 0: test off
	if (cutoff >= 0.0f) {
		const f32 c = cutoff > 1.0f ? 1.0f : cutoff;
		ref = renderer.floatTarget() ? (halfBits(c) | 0x10000u) + 1 : static_cast<u32>(c * 255.0f + 0.5f) + 1;
	}
	if (ref == state.alphaRef)
		return;
	if (ref == 0) {
		rsxSetAlphaTestEnable(ctx, GCM_FALSE);
	} else {
		rsxSetAlphaFunc(ctx, GCM_GEQUAL, (ref - 1) & 0xffffu);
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
	applyAlphaTest(renderer, -1.0f, state);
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
	const Matrix4 viewProj = projection * view;

	for (u32 li = 0; li < kMaxPointLights; ++li) {
		const PointLight &light = lighting_.points[li];
		ViewLight v;
		if (!viewLight(light, view, frustum, v))
			continue;
		ScissorRect rect;
		if (!lightScissor(v.boundView, v.boundRadius, projection, camera.zNear(), renderer.width(),
						  renderer.height(), rect))
			continue;

		f32 color[4];
		setColor(color, light.color, light.intensity);
		const f32 lx = v.boundWorld.getX(), ly = v.boundWorld.getY(), lz = v.boundWorld.getZ();
		// A shadowed spot: its map, and in DeferredSpu it lights the deferred objects too, unless the
		// SPUs have its map. Other spots look up a white texture at (0, 0, 0, 1).
		const s32 slot = spotShadowSlot_[li];
		static const f32 kNoShadow[4][4] = { { 0, 0, 0, 0 }, { 0, 0, 0, 0 }, { 0, 0, 0, 0 }, { 0, 0, 0, 1 } };
		const f32(*shadowRows)[4] = slot >= 0 ? spotShadows_.rows[slot] : kNoShadow;
		const f32 *shadowParams = slot >= 0 ? spotShadows_.params[slot] : kNoShadow[0];
		const Texture &shadowMap = slot >= 0 ? spotShadowMap(renderer) : white_;

		const ShaderProgram *boundShader = nullptr;
		const Material *boundMaterial = nullptr;
		u32 lightDraws = 0;
		// Spot lights: only the pixels inside the cone (stencil), masked before the first draw.
		const bool masked = v.isSpot && spotMasks() && v.outer <= kMaskMaxAngle;
		for (u32 i = 0; i < drawCount_; ++i) {
			const DrawItem &item = draws_[i];
			if (item.layer == LayerBlended)
				break;	// sorted last; blended objects get no point light passes
			if (item.deferred && !(slot >= 0 && spuFrame_ && !spotShadows_.copied))
				continue;	// lit from the light buffer
			const Material &material = *item.node->material_;
			ShaderProgram *shader = v.isSpot && material.spotShader ? material.spotShader : material.lightShader;
			ShaderProgram *const own = shader;
			if (shader && item.relief)
				shader = reliefShader(shader, item);
			if (!shader || !shader->valid() || !shader->standardParams().usesPointLight())
				continue;
			const f32 dx = item.centre[0] - lx, dy = item.centre[1] - ly, dz = item.centre[2] - lz;
			const f32 reach = v.boundRadius + item.radius;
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
			if (lightDraws == 0) {
				renderer.setScissor(rect.x, rect.y, rect.w, rect.h);
				if (masked) {
					beginSpotMask(renderer, viewProj, v.world, v.axis, v.outer, light.range, state);
					boundShader = nullptr;
					boundMaterial = nullptr;
				}
			}
			applyAlphaTest(renderer, alphaTestCutoff(*item.node->material_), state);
			applyCulling(renderer, item.node->material_->doubleSided, state);
			const auto draw = [&](ShaderProgram *s, bool mesh = true) {
				if (s != boundShader) {
					// Constant registers are per program layout: set the light after each load.
					s->setFrame(frame);
					s->bind(ctx);
					const ShaderProgram::StandardParams &p = s->standardParams();
					s->setVertexConst(ctx, p.lightPosition, v.position);
					s->setVertexConst(ctx, p.lightColor, color);
					s->setVertexConst(ctx, p.lightSpot, v.spot);
					for (u32 r = 0; r < 4; ++r)
						s->setVertexConst(ctx, p.spotShadow[r], shadowRows[r]);
					s->setVertexConst(ctx, p.spotShadowParams, shadowParams);
					if (p.spotShadowMap >= 0)
						shadowMap.bind(renderer, static_cast<u32>(p.spotShadowMap));
					boundShader = s;
					boundMaterial = nullptr;
				}
				drawItem(ctx, *s, item, view, projection, boundMaterial, renderer, 1.0f, mesh);
			};
			// Relief in part of the object, as in the base pass (drawQueue()).
			PixelRect part;
			if (shader != own && reliefPart(item, view, projection, renderer, part)) {
				const u32 x1 = std::min(part.x + part.w, rect.x + rect.w), y1 = std::min(part.y + part.h, rect.y + rect.h);
				part.x = std::max(part.x, rect.x);
				part.y = std::max(part.y, rect.y);
				if (part.x < x1 && part.y < y1) {
					part.w = x1 - part.x;
					part.h = y1 - part.y;
					renderer.setScissor(part.x, part.y, part.w, part.h);
					draw(shader);
					draw(own, false);
					drawAround(renderer, *item.node->mesh_, { rect.x, rect.y, rect.w, rect.h }, part);
					renderer.setScissor(rect.x, rect.y, rect.w, rect.h);
				} else {
					draw(own);	// the light does not reach the part
				}
			} else {
				draw(shader);
			}
			++lightDraws;
		}
		if (lightDraws) {
			NUCLEUS_STAT(++stats_.lightPasses; stats_.lightDraws += lightDraws);
			if (masked)
				endSpotMask(renderer);
		}
	}

	if (passState) {
		applyAlphaTest(renderer, -1.0f, state);
		applyCulling(renderer, false, state);
		rsxSetBlendEnable(ctx, GCM_FALSE);
		rsxSetDepthWriteEnable(ctx, GCM_TRUE);
		rsxSetDepthFunc(ctx, GCM_LESS);
		renderer.resetScissor();
	}
}

// Inside the light passes' state (additive blend, no depth writes, depth LEQUAL), which it leaves
// as it found it, with the stencil test and the stencil cull set for the passes.
void Scene::beginSpotMask(Renderer &renderer, const Matrix4 &viewProj, const Point3 &world, const Vector3 &axis,
						  f32 outer, f32 range, MaterialState &state)
{
	gcmContextData *ctx = renderer.context();
	const f32 length = range * kMaskMargin;
	const f32 radius = length * tanf(outer) / cosf(kPi / static_cast<f32>(kMaskSlices));
	// The cone mesh points down (-y) from its apex: turned onto the axis.
	const Vector3 down(0.0f, -1.0f, 0.0f);
	const Quat turn = dot(down, axis) < -0.9999f ? Quat::rotationX(kPi) : Quat::rotation(down, axis);
	const Matrix4 model = Matrix4::translation(Vector3(world)) * Matrix4::rotation(turn) *
						  Matrix4::scale(Vector3(radius, length, radius)) *
						  Matrix4::translation(Vector3(0.0f, -0.5f, 0.0f));

	// The stencil from zero, and the stencil cull reset: it then marks the tiles where the mask
	// writes a value passing its function (here: not zero). Only both clears together make it
	// cull (measured: with the stencil clear alone it culled nothing).
	rsxSetSCullControl(ctx, GCM_SCULL_SFUNC_NOTEQUAL, 0, 0xff);
	rsxClearSurface(ctx, GCM_CLEAR_S);
	rsxSetClearZCullSurface(ctx, GCM_FALSE, GCM_TRUE);

	// Z-fail, both sides: behind a visible surface, back faces count up and front faces down;
	// what is left non-zero has the surface between them, inside the cone. Without depth cull,
	// which would drop the fragments that count.
	applyAlphaTest(renderer, -1.0f, state);
	applyCulling(renderer, true, state);
	rsxSetColorMask(ctx, 0);
	rsxSetDepthFunc(ctx, GCM_LESS);
	renderer.setZCull(false, true);
	rsxSetStencilTestEnable(ctx, GCM_TRUE);
	rsxSetTwoSidedStencilTestEnable(ctx, GCM_TRUE);
	rsxSetStencilMask(ctx, 0xff);
	rsxSetBackStencilMask(ctx, 0xff);
	rsxSetStencilFunc(ctx, GCM_ALWAYS, 0, 0xff);
	rsxSetBackStencilFunc(ctx, GCM_ALWAYS, 0, 0xff);
	rsxSetStencilOp(ctx, GCM_KEEP, GCM_DECR_WRAP, GCM_KEEP);
	rsxSetBackStencilOp(ctx, GCM_KEEP, GCM_INCR_WRAP, GCM_KEEP);

	maskShader_.setFrame(renderer.frameIndex());
	maskShader_.bind(ctx);
	const ShaderProgram::StandardParams &p = maskShader_.standardParams();
	maskShader_.setVertexConst(ctx, p.modelViewProj, viewProj * model);
	if (p.diffuseMap >= 0)
		white_.bind(renderer, static_cast<u32>(p.diffuseMap));
	maskCone_.draw(renderer);

	// The passes: where the count is not zero; tiles without such a pixel are culled unshaded.
	rsxSetTwoSidedStencilTestEnable(ctx, GCM_FALSE);
	rsxSetStencilFunc(ctx, GCM_NOTEQUAL, 0, 0xff);
	rsxSetStencilOp(ctx, GCM_KEEP, GCM_KEEP, GCM_KEEP);
	rsxSetDepthFunc(ctx, GCM_LEQUAL);
	rsxSetColorMask(ctx, GCM_COLOR_MASK_B | GCM_COLOR_MASK_G | GCM_COLOR_MASK_R | GCM_COLOR_MASK_A);
	renderer.setZCull(true, true);
}

// The stencil test and cull off again (the next mask clears the stencil).
void Scene::endSpotMask(Renderer &renderer)
{
	rsxSetStencilTestEnable(renderer.context(), GCM_FALSE);
	renderer.setZCull(true, false);
}

} // namespace nucleus
