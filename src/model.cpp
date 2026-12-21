#include <nucleus/model.hpp>

#include <new>

#include <stdint.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <nucleus/scene.hpp>

namespace nucleus {

namespace {

// tools/nmdlconv.py writes the format; it documents the layout. The PS3 is big-endian, like
// the file, so fields are read as they are.
constexpr char kMagic[4] = {'N', 'M', 'D', 'L'};
constexpr u32 kVersion = 5;
constexpr u32 kHeaderSize = 32;
constexpr u32 kMaterialSize = 80;
constexpr u32 kTextureSize = 16;
constexpr u32 kNodeSize = 96;
constexpr u32 kAnimationSize = 48;
constexpr u32 kChannelSize = 16;
constexpr u32 kMeshSize = 32;
constexpr u32 kJointSize = 64;
constexpr u32 kMaxFileSize = 256u << 20;

struct FileHeader {
	char magic[4];
	u32 version;
	u32 meshCount;
	u32 materialCount;
	u32 textureCount;
	u32 nodeCount;
	u32 animationCount;
	u32 channelCount;
};
static_assert(sizeof(FileHeader) == kHeaderSize, "nmdl header");

struct FileMaterial {
	f32 diffuse[4];
	f32 specular[3];
	f32 shininess;
	s32 texture;
	u32 blend;
	f32 alphaCutoff;
	u32 flags;
	f32 uvTransform[4];
	s32 normalTexture;	// -1: none
	u32 reserved[3];
};
static_assert(sizeof(FileMaterial) == kMaterialSize, "nmdl material");

struct FileTexture {
	u32 offset;
	u32 size;
	u8 filter;
	u8 wrapU;
	u8 wrapV;
	u8 pad;
	u32 reserved;
};
static_assert(sizeof(FileTexture) == kTextureSize, "nmdl texture");

struct FileNode {
	s32 parent;
	u32 firstMesh;
	u32 meshCount;
	f32 translation[3];
	f32 rotation[4];
	f32 scale[3];
	u32 reserved[3];
	char name[32];
};
static_assert(sizeof(FileNode) == kNodeSize, "nmdl node");

struct FileAnimation {
	char name[32];
	f32 duration;
	u32 firstChannel;
	u32 channelCount;
	u32 reserved;
};
static_assert(sizeof(FileAnimation) == kAnimationSize, "nmdl animation");

struct FileChannel {
	u32 node;
	u8 path;
	u8 interpolation;
	u16 reserved;
	u32 keyCount;
	u32 offset;
};
static_assert(sizeof(FileChannel) == kChannelSize, "nmdl channel");

constexpr u8 kPathTranslation = 0;
constexpr u8 kPathRotation = 1;
constexpr u8 kPathScale = 2;
constexpr u8 kInterpolationStep = 1;

u32 channelComponents(u8 path) { return path == kPathRotation ? 4 : 3; }

struct FileMesh {
	u32 material;
	u32 vertexCount;
	u32 indexCount;
	u32 offset;
	u32 jointCount;		// 0: not skinned
	u32 jointsOffset;	// FileJoint[jointCount]
	u32 skinOffset;		// SkinVertex[vertexCount]
	u32 tangentsOffset;	// TangentVertex[vertexCount]; 0: none
};
static_assert(sizeof(FileMesh) == kMeshSize, "nmdl mesh");

struct FileJoint {
	u32 node;
	f32 radius;
	u32 reserved[2];
	f32 inverseBind[12];	// rows 0-2 of the matrix
};
static_assert(sizeof(FileJoint) == kJointSize, "nmdl joint");
static_assert(sizeof(SkinVertex) == 8, "nmdl skin vertex");

constexpr u32 kFileBlendOpaque = 0;
constexpr u32 kFileBlendAlphaTest = 1;
constexpr u32 kFileBlendAlphaBlend = 2;
constexpr u32 kFlagDoubleSided = 1;
constexpr u32 kFlagUnlit = 2;
constexpr u32 kFlagSkinned = 4;
constexpr u8 kFileFilterTrilinear = 2;
constexpr u8 kFileWrapClamp = 2;

TextureFilter fileFilter(u8 f)
{
	return f == 0 ? TextureFilter::Nearest : f == 1 ? TextureFilter::Bilinear : TextureFilter::Trilinear;
}

TextureWrap fileWrap(u8 w)
{
	return w == 0 ? TextureWrap::Repeat : w == 1 ? TextureWrap::Mirror : TextureWrap::Clamp;
}

u32 align16(u32 v) { return (v + 15) & ~15u; }

// True when [offset, offset + length) lies inside size bytes, without overflow.
bool inside(u32 offset, u64 length, u32 size)
{
	return offset <= size && length <= size - offset;
}

Result bad(const char *what)
{
	printf("nucleus: Model: %s\n", what);
	return Result::ErrInvalidData;
}

} // namespace

Model::~Model()
{
	release();
}

void Model::release()
{
	delete[] meshes_;
	delete[] meshMaterial_;
	delete[] materials_;
	delete[] textures_;
	delete[] nodes_;
	delete[] animations_;
	delete[] channels_;
	delete[] keys_;
	animations_ = nullptr;
	channels_ = nullptr;
	keys_ = nullptr;
	animationCount_ = channelCount_ = 0;
	meshes_ = nullptr;
	meshMaterial_ = nullptr;
	materials_ = nullptr;
	textures_ = nullptr;
	nodes_ = nullptr;
	meshCount_ = materialCount_ = textureCount_ = nodeCount_ = 0;
}

Result Model::load(const void *data, u32 size, const ModelOptions &options)
{
	release();
	if (!data || !options.shader)
		return Result::ErrInvalidArgument;
	if (reinterpret_cast<uintptr_t>(data) & 3)
		return bad("data is not 4-byte aligned");
	const u8 *base = static_cast<const u8 *>(data);

	FileHeader header;
	if (size < kHeaderSize)
		return bad("not an nmdl file");
	memcpy(&header, base, kHeaderSize);
	if (memcmp(header.magic, kMagic, 4) != 0)
		return bad("not an nmdl file");
	if (header.version != kVersion) {
		printf("nucleus: Model: version %u, expected %u (convert the model again)\n", header.version, kVersion);
		return Result::ErrInvalidData;
	}
	if (header.meshCount == 0 || header.meshCount > kMaxMeshes || header.materialCount == 0 ||
		header.materialCount > kMaxMaterials || header.textureCount > header.materialCount ||
		header.nodeCount == 0 || header.nodeCount > kMaxNodes || header.animationCount > kMaxAnimations ||
		header.channelCount > kMaxChannels)
		return bad("bad counts");

	const u32 materialsAt = align16(kHeaderSize);
	const u32 texturesAt = materialsAt + align16(header.materialCount * kMaterialSize);
	const u32 nodesAt = texturesAt + align16(header.textureCount * kTextureSize);
	const u32 animationsAt = nodesAt + align16(header.nodeCount * kNodeSize);
	const u32 channelsAt = animationsAt + align16(header.animationCount * kAnimationSize);
	const u32 meshesAt = channelsAt + align16(header.channelCount * kChannelSize);
	if (!inside(meshesAt, u64(header.meshCount) * kMeshSize, size))
		return bad("truncated");
	const FileMaterial *fileMaterials = reinterpret_cast<const FileMaterial *>(base + materialsAt);
	const FileTexture *fileTextures = reinterpret_cast<const FileTexture *>(base + texturesAt);
	const FileNode *fileNodes = reinterpret_cast<const FileNode *>(base + nodesAt);
	const FileAnimation *fileAnimations = reinterpret_cast<const FileAnimation *>(base + animationsAt);
	const FileChannel *fileChannels = reinterpret_cast<const FileChannel *>(base + channelsAt);
	const FileMesh *fileMeshes = reinterpret_cast<const FileMesh *>(base + meshesAt);

	// Validate everything before allocating.
	for (u32 i = 0; i < header.textureCount; ++i) {
		const FileTexture &t = fileTextures[i];
		if (t.size == 0 || !inside(t.offset, t.size, size))
			return bad("texture outside the file");
		if (t.filter > kFileFilterTrilinear || t.wrapU > kFileWrapClamp || t.wrapV > kFileWrapClamp)
			return bad("bad texture sampler");
	}
	for (u32 i = 0; i < header.materialCount; ++i) {
		const FileMaterial &m = fileMaterials[i];
		if (m.texture < -1 || m.texture >= static_cast<s32>(header.textureCount) || m.blend > kFileBlendAlphaBlend ||
			m.normalTexture < -1 || m.normalTexture >= static_cast<s32>(header.textureCount))
			return bad("bad material");
	}
	for (u32 i = 0; i < header.nodeCount; ++i) {
		const FileNode &n = fileNodes[i];
		if (n.parent < -1 || n.parent >= static_cast<s32>(i) || n.firstMesh > header.meshCount ||
			n.meshCount > header.meshCount - n.firstMesh)
			return bad("bad node");
	}
	for (u32 i = 0; i < header.animationCount; ++i) {
		const FileAnimation &a = fileAnimations[i];
		if (!(a.duration >= 0.0f && a.duration < 1.0e9f) || a.firstChannel > header.channelCount ||
			a.channelCount > header.channelCount - a.firstChannel)
			return bad("bad animation");
	}
	u64 keyFloats = 0;
	for (u32 i = 0; i < header.channelCount; ++i) {
		const FileChannel &c = fileChannels[i];
		if (c.node >= header.nodeCount || c.path > kPathScale || c.interpolation > kInterpolationStep ||
			c.keyCount == 0 || (c.offset & 3) != 0)
			return bad("bad animation channel");
		const u64 floats = u64(c.keyCount) * (1 + channelComponents(c.path));
		if (!inside(c.offset, floats * sizeof(f32), size))
			return bad("animation keys outside the file");
		const f32 *times = reinterpret_cast<const f32 *>(base + c.offset);
		for (u32 k = 0; k + 1 < c.keyCount; ++k) {
			if (!(times[k] <= times[k + 1]))
				return bad("animation key times not ascending");
		}
		keyFloats += floats;
	}
	for (u32 i = 0; i < header.meshCount; ++i) {
		const FileMesh &m = fileMeshes[i];
		if (m.material >= header.materialCount || m.vertexCount == 0 || m.vertexCount > 65536 ||
			m.indexCount == 0 || m.indexCount % 3 != 0 || (m.offset & 3) != 0 ||
			!inside(m.offset, u64(m.vertexCount) * sizeof(Vertex) + u64(m.indexCount) * sizeof(u16), size))
			return bad("bad mesh");
		if (m.tangentsOffset != 0 &&
			((m.tangentsOffset & 3) != 0 || !inside(m.tangentsOffset, u64(m.vertexCount) * sizeof(TangentVertex), size)))
			return bad("bad mesh tangents");
		if (m.jointCount == 0)
			continue;
		if (m.jointCount > Mesh::kMaxJoints || (m.jointsOffset & 3) != 0 || (m.skinOffset & 3) != 0 ||
			!inside(m.jointsOffset, u64(m.jointCount) * kJointSize, size) ||
			!inside(m.skinOffset, u64(m.vertexCount) * sizeof(SkinVertex), size))
			return bad("bad skinned mesh");
		const FileJoint *joints = reinterpret_cast<const FileJoint *>(base + m.jointsOffset);
		for (u32 k = 0; k < m.jointCount; ++k) {
			if (joints[k].node >= header.nodeCount || !(joints[k].radius >= 0.0f && joints[k].radius < 1.0e9f))
				return bad("bad joint");
		}
		const SkinVertex *skin = reinterpret_cast<const SkinVertex *>(base + m.skinOffset);
		for (u32 v = 0; v < m.vertexCount; ++v) {
			const SkinVertex &s = skin[v];
			if (s.joints[0] >= m.jointCount || s.joints[1] >= m.jointCount || s.joints[2] >= m.jointCount ||
				s.joints[3] >= m.jointCount)
				return bad("bad skin vertex");
		}
	}

	meshes_ = new (std::nothrow) Mesh[header.meshCount];
	meshMaterial_ = new (std::nothrow) u32[header.meshCount];
	materials_ = new (std::nothrow) Material[header.materialCount];
	textures_ = header.textureCount ? new (std::nothrow) Texture[header.textureCount] : nullptr;
	nodes_ = new (std::nothrow) Node[header.nodeCount];
	MeshJoint *joints = new (std::nothrow) MeshJoint[Mesh::kMaxJoints];	// while loading
	animations_ = header.animationCount ? new (std::nothrow) Animation[header.animationCount] : nullptr;
	channels_ = header.channelCount ? new (std::nothrow) Channel[header.channelCount] : nullptr;
	keys_ = keyFloats ? new (std::nothrow) f32[keyFloats] : nullptr;
	if (!meshes_ || !meshMaterial_ || !materials_ || (header.textureCount && !textures_) || !nodes_ ||
		(header.animationCount && !animations_) || (header.channelCount && !channels_) || (keyFloats && !keys_) ||
		!joints) {
		release();
		delete[] joints;
		return Result::ErrOutOfMemory;
	}
	meshCount_ = header.meshCount;
	materialCount_ = header.materialCount;
	textureCount_ = header.textureCount;
	nodeCount_ = header.nodeCount;
	animationCount_ = header.animationCount;
	channelCount_ = header.channelCount;

	Result r = Result::Ok;
	for (u32 i = 0; i < textureCount_ && ok(r); ++i) {
		const FileTexture &f = fileTextures[i];
		TextureOptions textureOptions = options.textureOptions;
		textureOptions.sampler.filter = fileFilter(f.filter);
		textureOptions.sampler.wrapU = fileWrap(f.wrapU);
		textureOptions.sampler.wrapV = fileWrap(f.wrapV);
		r = Textures::load(textures_[i], base + f.offset, f.size, textureOptions);
		if (!ok(r))
			printf("nucleus: Model: texture %u: %s\n", i, resultString(r));
	}

	for (u32 i = 0; i < materialCount_; ++i) {
		const FileMaterial &f = fileMaterials[i];
		Material &m = materials_[i];
		const bool skinned = (f.flags & kFlagSkinned) && options.skinnedShader;
		ShaderProgram *unlit = skinned ? options.skinnedUnlitShader : options.unlitShader;
		ShaderProgram *normalMapped = skinned ? options.skinnedNormalMapShader : options.normalMapShader;
		if ((f.flags & kFlagUnlit) && unlit) {
			m.shader = unlit;
			m.lightShader = nullptr;
			m.spotShader = nullptr;
		} else if (f.normalTexture >= 0 && normalMapped) {
			m.shader = normalMapped;
			m.lightShader = skinned ? options.skinnedNormalMapLightShader : options.normalMapLightShader;
			m.spotShader = skinned ? options.skinnedNormalMapSpotShader : options.normalMapSpotShader;
			m.normalMap = &textures_[f.normalTexture];
		} else {
			m.shader = skinned ? options.skinnedShader : options.shader;
			m.lightShader = skinned ? options.skinnedLightShader : options.lightShader;
			m.spotShader = skinned ? options.skinnedSpotShader : options.spotShader;
		}
		m.diffuse = Color(f.diffuse[0], f.diffuse[1], f.diffuse[2], f.diffuse[3]);
		m.specular = Color(f.specular[0], f.specular[1], f.specular[2]);
		m.shininess = f.shininess;
		m.diffuseMap = f.texture >= 0 ? &textures_[f.texture] : nullptr;
		m.uvTransform = Vector4(f.uvTransform[0], f.uvTransform[1], f.uvTransform[2], f.uvTransform[3]);
		m.blend = f.blend == kFileBlendAlphaTest	? BlendMode::AlphaTest
				  : f.blend == kFileBlendAlphaBlend ? BlendMode::AlphaBlend
													: BlendMode::Opaque;
		m.alphaCutoff = f.alphaCutoff;
		m.doubleSided = (f.flags & kFlagDoubleSided) != 0;
	}

	for (u32 i = 0; i < nodeCount_; ++i) {
		const FileNode &f = fileNodes[i];
		Node &n = nodes_[i];
		n.parent = f.parent;
		n.firstMesh = f.firstMesh;
		n.meshCount = f.meshCount;
		memcpy(n.translation, f.translation, sizeof(n.translation));
		memcpy(n.rotation, f.rotation, sizeof(n.rotation));
		memcpy(n.scale, f.scale, sizeof(n.scale));
		memcpy(n.name, f.name, kMaxNameLength);
		n.name[kMaxNameLength] = '\0';
	}

	for (u32 i = 0; i < animationCount_; ++i) {
		const FileAnimation &f = fileAnimations[i];
		Animation &a = animations_[i];
		memcpy(a.name, f.name, kMaxNameLength);
		a.name[kMaxNameLength] = '\0';
		a.duration = f.duration;
		a.firstChannel = f.firstChannel;
		a.channelCount = f.channelCount;
	}
	f32 *key = keys_;
	for (u32 i = 0; i < channelCount_; ++i) {
		const FileChannel &f = fileChannels[i];
		Channel &c = channels_[i];
		const u32 floats = f.keyCount * (1 + channelComponents(f.path));
		memcpy(key, base + f.offset, floats * sizeof(f32));
		c.node = f.node;
		c.path = f.path;
		c.interpolation = f.interpolation;
		c.keyCount = f.keyCount;
		c.times = key;
		c.values = key + f.keyCount;
		key += floats;
	}

	for (u32 i = 0; i < meshCount_ && ok(r); ++i) {
		const FileMesh &f = fileMeshes[i];
		const Vertex *vertices = reinterpret_cast<const Vertex *>(base + f.offset);
		const u16 *indices = reinterpret_cast<const u16 *>(base + f.offset + f.vertexCount * sizeof(Vertex));
		const TangentVertex *tangents =
			f.tangentsOffset ? reinterpret_cast<const TangentVertex *>(base + f.tangentsOffset) : nullptr;
		meshMaterial_[i] = f.material;
		if (f.jointCount == 0) {
			r = meshes_[i].create(vertices, f.vertexCount, indices, f.indexCount, tangents);
			continue;
		}
		const FileJoint *fileJoints = reinterpret_cast<const FileJoint *>(base + f.jointsOffset);
		for (u32 k = 0; k < f.jointCount; ++k) {
			const f32 *m = fileJoints[k].inverseBind;
			joints[k].inverseBind = transpose(Matrix4(Vector4(m[0], m[1], m[2], m[3]), Vector4(m[4], m[5], m[6], m[7]),
													  Vector4(m[8], m[9], m[10], m[11]), Vector4(0.0f, 0.0f, 0.0f, 1.0f)));
			joints[k].node = fileJoints[k].node;
			joints[k].radius = fileJoints[k].radius;
		}
		const SkinVertex *skin = reinterpret_cast<const SkinVertex *>(base + f.skinOffset);
		r = meshes_[i].create(vertices, skin, f.vertexCount, indices, f.indexCount, joints, f.jointCount, tangents);
	}
	delete[] joints;

	if (!ok(r))
		release();
	return r;
}

Result Model::loadFile(const char *path, const ModelOptions &options)
{
	release();
	if (!path)
		return Result::ErrInvalidArgument;
	FILE *f = fopen(path, "rb");
	if (!f) {
		printf("nucleus: cannot open %s\n", path);
		return Result::ErrFileRead;
	}
	Result r = Result::ErrFileRead;
	void *data = nullptr;
	long size = -1;
	if (fseek(f, 0, SEEK_END) == 0)
		size = ftell(f);
	if (size > 0 && static_cast<unsigned long>(size) <= kMaxFileSize && fseek(f, 0, SEEK_SET) == 0) {
		data = malloc(static_cast<size_t>(size));	// malloc aligns to 16
		if (!data)
			r = Result::ErrOutOfMemory;
		else if (fread(data, 1, static_cast<size_t>(size), f) == static_cast<size_t>(size))
			r = Result::Ok;
	}
	fclose(f);
	if (ok(r))
		r = load(data, static_cast<u32>(size), options);
	else
		printf("nucleus: cannot read %s\n", path);
	free(data);
	return r;
}

u32 Model::vertexCount() const
{
	u32 n = 0;
	for (u32 i = 0; i < meshCount_; ++i)
		n += meshes_[i].vertexCount();
	return n;
}

u32 Model::triangleCount() const
{
	u32 n = 0;
	for (u32 i = 0; i < meshCount_; ++i)
		n += meshes_[i].triangleCount();
	return n;
}

s32 Model::findNode(const char *name) const
{
	if (!name)
		return -1;
	for (u32 i = 0; i < nodeCount_; ++i) {
		if (strcmp(nodes_[i].name, name) == 0)
			return static_cast<s32>(i);
	}
	return -1;
}

s32 Model::findAnimation(const char *name) const
{
	if (!name)
		return -1;
	for (u32 i = 0; i < animationCount_; ++i) {
		if (strcmp(animations_[i].name, name) == 0)
			return static_cast<s32>(i);
	}
	return -1;
}

void Model::applyAnimation(u32 animation, f32 time, SceneNode *const *nodes) const
{
	if (animation >= animationCount_ || !nodes)
		return;
	const Animation &a = animations_[animation];
	for (u32 i = a.firstChannel; i < a.firstChannel + a.channelCount; ++i) {
		const Channel &c = channels_[i];
		SceneNode *node = nodes[c.node];
		if (!node)
			continue;
		const u32 n = channelComponents(c.path);
		// The keys around time: k0 = the last key at or before it, k1 the one after.
		u32 k0 = 0, k1 = 0;
		f32 f = 0.0f;
		if (time >= c.times[c.keyCount - 1]) {
			k0 = k1 = c.keyCount - 1;
		} else if (time > c.times[0]) {
			u32 lo = 0, hi = c.keyCount - 1;	// times[lo] <= time < times[hi]
			while (hi - lo > 1) {
				const u32 mid = (lo + hi) / 2;
				if (c.times[mid] <= time)
					lo = mid;
				else
					hi = mid;
			}
			k0 = lo;
			k1 = c.interpolation == kInterpolationStep ? lo : hi;
			const f32 span = c.times[hi] - c.times[lo];
			f = span > 0.0f ? (time - c.times[lo]) / span : 0.0f;
		}
		const f32 *v0 = c.values + k0 * n;
		const f32 *v1 = c.values + k1 * n;
		if (c.path == kPathRotation) {
			const Quat q0(v0[0], v0[1], v0[2], v0[3]);
			const Quat q1(v1[0], v1[1], v1[2], v1[3]);
			node->setRotation(k0 == k1 ? q0 : slerp(f, q0, q1));	// setRotation normalizes
			continue;
		}
		const Vector3 p0(v0[0], v0[1], v0[2]);
		const Vector3 value = k0 == k1 ? p0 : lerp(f, p0, Vector3(v1[0], v1[1], v1[2]));
		if (c.path == kPathTranslation)
			node->setPosition(value);
		else
			node->setScale(value);
	}
}

SceneNode *Model::instantiate(Scene &scene, SceneNode *parent, SceneNode **nodes) const
{
	if (!valid())
		return nullptr;
	// Parents come first, so their scene nodes exist when a child needs them.
	SceneNode **made = nodes ? nodes : new (std::nothrow) SceneNode *[nodeCount_];
	if (!made)
		return nullptr;
	SceneNode *root = scene.createNode(parent);
	bool full = root == nullptr;
	for (u32 i = 0; i < nodeCount_ && !full; ++i) {
		const Node &n = nodes_[i];
		SceneNode *s = scene.createNode(n.parent < 0 ? root : made[n.parent]);
		made[i] = s;
		if (!s) {
			full = true;
			break;
		}
		s->setPosition(Vector3(n.translation[0], n.translation[1], n.translation[2]));
		s->setRotation(Quat(n.rotation[0], n.rotation[1], n.rotation[2], n.rotation[3]));
		s->setScale(Vector3(n.scale[0], n.scale[1], n.scale[2]));
		if (n.meshCount == 1) {
			s->setRenderable(&meshes_[n.firstMesh], &materials_[meshMaterial_[n.firstMesh]]);
			if (meshes_[n.firstMesh].skinned())
				s->setSkin(nodes);
			continue;
		}
		for (u32 m = n.firstMesh; m < n.firstMesh + n.meshCount; ++m) {
			SceneNode *c = scene.createNode(s);
			if (!c) {
				full = true;
				break;
			}
			c->setRenderable(&meshes_[m], &materials_[meshMaterial_[m]]);
			if (meshes_[m].skinned())
				c->setSkin(nodes);
		}
	}
	if (full && root) {
		scene.destroyNode(root);
		root = nullptr;
	}
	if (!root && nodes) {
		for (u32 i = 0; i < nodeCount_; ++i)
			nodes[i] = nullptr;
	}
	if (made != nodes)
		delete[] made;
	return root;
}

} // namespace nucleus
