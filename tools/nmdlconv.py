#!/usr/bin/env python3
"""Convert a glTF 2.0 model (.gltf with its buffers and images, or .glb) into a nucleus .nmdl file.

The .nmdl file is what nucleus::Model loads on the PS3: the node hierarchy of the glTF scene,
vertices in the engine's Vertex layout and 16-bit indices, big-endian, ready to copy into RSX
memory, plus materials and their textures (the PNG / JPEG files embedded as they are, decoded on
the console). Only the Python 3 standard library is needed.

    nmdlconv.py model.gltf|model.glb model.nmdl [--scale S] [--max-vertices N] [--compress]

What it converts:
  - the scene: glTF "scene" (else the first one); its nodes keep their hierarchy, names and
    translation / rotation / scale (a node matrix is split into these). Nodes outside the
    scene, and meshes and materials no scene node uses, are left out.
  - animations: every channel that moves a scene node's translation, rotation or scale, with
    its key times and values. LINEAR and STEP keys are kept as they are; CUBICSPLINE curves
    are sampled into linear keys at 30 per second (and at every original key).
  - meshes: every triangle primitive (also strips and fans) becomes a mesh; one with more than
    --max-vertices (65536) vertices is split into several, so 16-bit indices always suffice.
    POSITION, NORMAL, TEXCOORD_0 and COLOR_0 are read (float, or normalized integers; sparse
    accessors too). Without NORMAL the primitive gets flat normals, as glTF specifies.
    Primitives whose material has a normal map get tangents: TANGENT when given (with NORMAL),
    else computed from the uvs (as nucleus::computeTangents does).
  - skins: a primitive with JOINTS_0 / WEIGHTS_0 on a node with a skin becomes a skinned mesh:
    up to 4 joints per vertex, weights normalized and stored as bytes summing to 255. Each
    mesh lists the joints it uses (with their inverse bind matrices); a mesh that would use
    more than 128 is split. A glTF mesh used with two skins is converted once per skin, and
    skinned meshes get materials of their own (marked skinned).
  - materials: baseColorFactor -> diffuse, baseColorTexture -> diffuse map (with its sampler,
    and KHR_texture_transform offset / scale -> uvTransform), normalTexture -> normal map (its
    scale ignored; same uvs as the diffuse map), alphaMode / alphaCutoff -> blend
    mode, doubleSided, KHR_materials_unlit -> unlit flag. Metallic / roughness factors are
    approximated with Blinn-Phong: roughness sets the shininess and the specular strength,
    metallic tints the specular with the base colour and darkens the diffuse (unlit
    materials keep the base colour). Primitives without a material get a white one.
  - ignored, with a warning: morph targets (and their weight animations), joint influences
    beyond 4 (JOINTS_1), cameras, lights, occlusion / emissive / metallic-roughness
    textures, texture coordinates other than TEXCOORD_0, points and lines. Images other than
    PNG and JPEG are dropped.
  - with --compress, base colour images are stored DXT-compressed (DXT1, or DXT5 when they
    have alpha) as DDS files with every mip level, made by ddsconv.py (needs Pillow): a
    quarter to an eighth of the RSX memory, and nothing to decode on the console. Normal
    maps stay PNG / JPEG.

glTF and the engine agree on the conventions (right-handed, +Y up, counter-clockwise front
faces, uv (0, 0) at the top left of the image), so nothing is flipped.

The format (version 5), all values big-endian, every block 16-byte aligned:
  header    char magic[4] "NMDL"; u32 version, meshCount, materialCount, textureCount,
            nodeCount, animationCount, channelCount                               (32 bytes)
  materials f32 diffuse[4], specular[3], shininess; s32 texture (-1: none); u32 blend
            (0 opaque, 1 alpha test, 2 alpha blend); f32 alphaCutoff; u32 flags (1: double
            sided, 2: unlit, 4: skinned); f32 uvTransform[4] (uv * xy + zw); s32 normal
            texture (-1: none); u32 0[3]                                       (80 bytes each)
  textures  u32 offset, size: an embedded PNG, JPEG or DDS file (textures may share one);
            u8 filter (0 nearest, 1 bilinear, 2 trilinear), wrapU, wrapV (0 repeat, 1 mirror,
            2 clamp), 0; u32 0                                                 (16 bytes each)
  nodes     s32 parent (-1: a root; always a lower index); u32 firstMesh, meshCount;
            f32 translation[3], rotation[4] (quaternion x, y, z, w), scale[3]; u32 0[3];
            char name[32] (zero-terminated, cut to 31 bytes)                   (96 bytes each)
  animations char name[32]; f32 duration (seconds, the last key time); u32 firstChannel,
            channelCount; u32 0                                                (48 bytes each)
  channels  u32 node; u8 path (0 translation, 1 rotation, 2 scale), interpolation (0 linear,
            1 step); u16 0; u32 keyCount, offset: keyCount f32 times (seconds, ascending),
            then keyCount values (f32 x, y, z; rotations x, y, z, w)           (16 bytes each)
  meshes    u32 material, vertexCount, indexCount, offset: vertexCount vertices
            (f32 position[3], normal[3], uv[2]; u8 rgba[4]: 36 bytes), then the u16 indices;
            u32 jointCount (0: not skinned, else 1..128), jointsOffset: jointCount joints, then
            skinOffset: vertexCount skin vertices (u8 joints[4], weights[4]);
            tangentsOffset (0: none): vertexCount f32 tangent[4] (xyz, w handedness)
                                                                               (32 bytes each)
  joints    u32 node; f32 radius (farthest vertex that follows the joint, in its bind space);
            u32 0[2]; f32 inverseBind[12] (rows 0-2 of the inverse bind matrix) (64 bytes each)
"""

import argparse
import base64
import binascii
import json
import math
import os
import struct
import sys
import urllib.parse

sys.dont_write_bytecode = True  # no __pycache__ in the tools directory
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ddsconv  # noqa: E402  (beside this file)

MAGIC = b"NMDL"
VERSION = 5
BLEND_OPAQUE, BLEND_ALPHA_TEST, BLEND_ALPHA_BLEND = 0, 1, 2
FLAG_DOUBLE_SIDED, FLAG_UNLIT, FLAG_SKINNED = 1, 2, 4
MAX_JOINTS = 128  # Mesh::kMaxJoints
FILTER_NEAREST, FILTER_BILINEAR, FILTER_TRILINEAR = 0, 1, 2
WRAP_REPEAT, WRAP_MIRROR, WRAP_CLAMP = 0, 1, 2
MAX_SIZE = 4096  # Texture::kMaxSize
NAME_SIZE = 32
PATHS = {"translation": (0, 3), "rotation": (1, 4), "scale": (2, 3)}  # path: (code, components)
INTERP_LINEAR, INTERP_STEP = 0, 1
CUBIC_RATE = 30.0  # keys per second a CUBICSPLINE curve is sampled at

COMPONENTS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}
COMPONENT_TYPES = {  # componentType: struct format, size, normalization divisor (signed: negative)
    5120: ("b", 1, -127.0), 5121: ("B", 1, 255.0), 5122: ("h", 2, -32767.0),
    5123: ("H", 2, 65535.0), 5125: ("I", 4, None), 5126: ("f", 4, None),
}
WRAPS = {10497: WRAP_REPEAT, 33648: WRAP_MIRROR, 33071: WRAP_CLAMP}
NEAREST, LINEAR = 9728, 9729
NEAREST_MIPMAP_NEAREST, LINEAR_MIPMAP_NEAREST = 9984, 9985

warned = set()


def fail(message):
    sys.exit(f"nmdlconv: {message}")


def warn(message):
    if message not in warned:
        warned.add(message)
        print(f"nmdlconv: warning: {message}", file=sys.stderr)


def read_file(path, what):
    try:
        with open(path, "rb") as f:
            return f.read()
    except OSError as e:
        fail(f"{what}: cannot read {path}: {e.strerror}")


class Gltf:
    def __init__(self, path):
        self.base = os.path.dirname(os.path.abspath(path))
        data = read_file(path, "model")
        self.bin = None
        if data[:4] == b"glTF":
            if len(data) < 20:
                fail(f"{path}: truncated .glb")
            version, length = struct.unpack("<II", data[4:12])
            if version != 2:
                fail(f"{path}: .glb version {version}, only 2 is supported")
            at, text = 12, None
            while at + 8 <= min(length, len(data)):
                size, kind = struct.unpack("<II", data[at:at + 8])
                chunk = data[at + 8:at + 8 + size]
                if len(chunk) != size:
                    fail(f"{path}: truncated .glb chunk")
                if kind == 0x4E4F534A and text is None:
                    text = chunk
                elif kind == 0x004E4942 and self.bin is None:
                    self.bin = chunk
                at += 8 + ((size + 3) & ~3)
            if text is None:
                fail(f"{path}: .glb without a JSON chunk")
        else:
            text = data
        try:
            self.json = json.loads(text.decode("utf-8-sig"))
        except (UnicodeDecodeError, ValueError) as e:
            fail(f"{path}: not glTF JSON: {e}")
        if not isinstance(self.json, dict):
            fail(f"{path}: not glTF JSON")
        version = str(self.json.get("asset", {}).get("version", ""))
        if not version.startswith("2."):
            fail(f"{path}: glTF version {version or '?'}, only 2.x is supported")
        supported = {"KHR_texture_transform", "KHR_materials_unlit"}
        for ext in self.json.get("extensionsRequired", []):
            if ext not in supported:
                fail(f"{path}: requires the unsupported extension {ext}")
        self.buffers = {}

    def array(self, key):
        return self.json.get(key, [])

    def item(self, key, index):
        items = self.array(key)
        if not isinstance(index, int) or not 0 <= index < len(items):
            fail(f"{key}[{index}] does not exist")
        return items[index]

    def uri_data(self, uri, what):
        if uri.startswith("data:"):
            header, _, payload = uri.partition(",")
            if not header.endswith(";base64"):
                fail(f"{what}: only base64 data URIs are supported")
            try:
                return base64.b64decode(payload)
            except (ValueError, binascii.Error):
                fail(f"{what}: bad base64 data")
        return read_file(os.path.join(self.base, urllib.parse.unquote(uri)), what)

    def buffer(self, index):
        if index not in self.buffers:
            b = self.item("buffers", index)
            if "uri" in b:
                data = self.uri_data(b["uri"], f"buffer {index}")
            elif index == 0 and self.bin is not None:
                data = self.bin
            else:
                fail(f"buffer {index} has no data")
            if len(data) < b.get("byteLength", 0):
                fail(f"buffer {index}: {len(data)} bytes, byteLength says {b['byteLength']}")
            self.buffers[index] = data
        return self.buffers[index]

    def view(self, index):
        v = self.item("bufferViews", index)
        data = self.buffer(v.get("buffer"))
        start = v.get("byteOffset", 0)
        end = start + v.get("byteLength", 0)
        if end > len(data):
            fail(f"bufferView {index} lies outside its buffer")
        return data, start, end, v.get("byteStride")

    def read_raw(self, view, offset, count, comps, ctype, what):
        fmt, size, _ = COMPONENT_TYPES[ctype]
        data, start, end, stride = self.view(view)
        element = comps * size
        stride = stride or element
        first = start + offset
        if count and first + stride * (count - 1) + element > end:
            fail(f"{what}: data lies outside its bufferView")
        if stride == element:
            return list(struct.iter_unpack(f"<{comps}{fmt}", data[first:first + element * count]))
        return [struct.unpack_from(f"<{comps}{fmt}", data, first + i * stride) for i in range(count)]

    def accessor(self, index, what):
        a = self.item("accessors", index)
        what = f"{what} (accessor {index})"
        ctype = a.get("componentType")
        if ctype not in COMPONENT_TYPES:
            fail(f"{what}: component type {ctype} is not supported")
        comps = COMPONENTS.get(a.get("type"))
        if comps is None:
            fail(f"{what}: type {a.get('type')} is not supported")
        count = a.get("count", 0)
        if "bufferView" in a:
            values = self.read_raw(a["bufferView"], a.get("byteOffset", 0), count, comps, ctype, what)
        else:
            values = [(0,) * comps] * count
        sparse = a.get("sparse")
        if sparse:
            n = sparse.get("count", 0)
            si, sv = sparse.get("indices", {}), sparse.get("values", {})
            if si.get("componentType") not in (5121, 5123, 5125):
                fail(f"{what}: bad sparse index type")
            indices = self.read_raw(si.get("bufferView"), si.get("byteOffset", 0), n, 1, si["componentType"], what)
            replaced = self.read_raw(sv.get("bufferView"), sv.get("byteOffset", 0), n, comps, ctype, what)
            values = list(values)
            for (i,), v in zip(indices, replaced):
                if i >= count:
                    fail(f"{what}: sparse index {i} out of range")
                values[i] = v
        divisor = COMPONENT_TYPES[ctype][2]
        if a.get("normalized") and divisor:
            if divisor > 0:
                values = [tuple(x / divisor for x in v) for v in values]
            else:
                values = [tuple(max(x / -divisor, -1.0) for x in v) for v in values]
        return values


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def normalized(v, fallback=(0.0, 1.0, 0.0)):
    length = math.sqrt(dot(v, v))
    return (v[0] / length, v[1] / length, v[2] / length) if length > 1e-20 else fallback


def compute_tangents(corners, indices):
    """Tangents (x, y, z, handedness) for vertices [(position, normal, uv)] and a triangle
    list, as nucleus::computeTangents (src/mesh.cpp) does."""
    tu = [[0.0, 0.0, 0.0] for _ in corners]
    tv = [[0.0, 0.0, 0.0] for _ in corners]
    for t in range(0, len(indices) - 2, 3):
        i0, i1, i2 = indices[t:t + 3]
        (pa, _, ua), (pb, _, ub), (pc, _, uc) = corners[i0], corners[i1], corners[i2]
        e1, e2 = sub(pb, pa), sub(pc, pa)
        du1, dv1 = ub[0] - ua[0], ub[1] - ua[1]
        du2, dv2 = uc[0] - ua[0], uc[1] - ua[1]
        sign = -1.0 if du1 * dv2 - du2 * dv1 < 0.0 else 1.0
        u_dir = [(e1[k] * dv2 - e2[k] * dv1) * sign for k in range(3)]
        v_up = [(e1[k] * du2 - e2[k] * du1) * sign for k in range(3)]  # up the image
        for i in (i0, i1, i2):
            for k in range(3):
                tu[i][k] += u_dir[k]
                tv[i][k] += v_up[k]
    out = []
    for (_, n, _), t, b in zip(corners, tu, tv):
        d = dot(n, t)
        t = sub(t, (n[0] * d, n[1] * d, n[2] * d))
        if dot(t, t) < 1e-12:
            t = cross(n, (1.0, 0.0, 0.0) if abs(n[0]) < 0.9 else (0.0, 1.0, 0.0))
        t = normalized(t, (1.0, 0.0, 0.0))
        out.append(t + (-1.0 if dot(cross(n, t), b) < 0.0 else 1.0,))
    return out


def triangle_list(mode, indices):
    if mode == 4:
        return indices[:len(indices) - len(indices) % 3]
    out = []
    if mode == 5:  # strip: every other triangle is wound the other way
        for i in range(len(indices) - 2):
            a, b, c = indices[i:i + 3]
            out += (a, b, c) if i % 2 == 0 else (b, a, c)
    else:  # 6, fan
        for i in range(1, len(indices) - 1):
            out += (indices[0], indices[i], indices[i + 1])
    return out


def color_byte(x):
    return max(0, min(255, int(round(x * 255.0))))


def transform_point(m, p):
    """Column-major 4x4 times point (affine)."""
    return (m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12],
            m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
            m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14])


def skin_influences(joints, weights, joint_count, what):
    """One vertex: [(skin joint, byte weight)], weights > 0 summing to 255."""
    pairs = [(int(j), max(0.0, float(w))) for j, w in zip(joints, weights) if w > 0.0]
    if any(j >= joint_count for j, _ in pairs):
        fail(f"{what}: joint index out of range of the skin")
    total = sum(w for _, w in pairs)
    if total <= 0.0:
        warn(f"{what}: vertices without joint weights follow the skin's first joint")
        return [(0, 255)]
    merged = {}
    for j, w in pairs:  # the same joint twice: one influence
        merged[j] = merged.get(j, 0.0) + w / total
    out = [[j, int(round(w * 255.0))] for j, w in merged.items()]
    out.sort(key=lambda x: -x[1])
    out[0][1] += 255 - sum(w for _, w in out)
    return [(j, w) for j, w in out if w > 0]


def convert_primitive(gltf, prim, what, max_vertices, skin=None, tangents=False):
    """Returns a list of (vertex bytes, index list, vertex count, skin bytes, joints, tangent
    bytes) meshes; skin bytes and joints ([(skin joint, radius)]) are None unless the mesh is
    skinned, tangent bytes None unless tangents (the material has a normal map).
    skin: (joint count, inverse bind matrices) of the node's skin, or None."""
    mode = prim.get("mode", 4)
    if mode not in (4, 5, 6):
        warn(f"{what}: points and lines are not supported, skipped")
        return []
    attributes = prim.get("attributes", {})
    if "POSITION" not in attributes:
        warn(f"{what}: no POSITION, skipped")
        return []
    if prim.get("targets"):
        warn(f"{what}: morph targets are ignored")
    skinned = skin is not None and "JOINTS_0" in attributes and "WEIGHTS_0" in attributes
    if "JOINTS_0" in attributes and skin is None:
        warn(f"{what}: has joints but its node has no skin: drawn unskinned")
    if skinned and "JOINTS_1" in attributes:
        warn(f"{what}: more than 4 joints per vertex: JOINTS_1 / WEIGHTS_1 ignored")
    positions = gltf.accessor(attributes["POSITION"], f"{what} POSITION")
    count = len(positions)
    if positions and len(positions[0]) != 3:
        fail(f"{what}: POSITION must be VEC3")

    def optional(name, comps):
        if name not in attributes:
            return None
        values = gltf.accessor(attributes[name], f"{what} {name}")
        if len(values) != count:
            fail(f"{what}: {name} has {len(values)} values, POSITION {count}")
        if values and len(values[0]) < comps:
            fail(f"{what}: {name} has too few components")
        return values

    normals = optional("NORMAL", 3)
    uvs = optional("TEXCOORD_0", 2)
    colors = optional("COLOR_0", 3)
    given_tangents = optional("TANGENT", 4) if tangents and normals else None
    if tangents and not uvs and not given_tangents:
        warn(f"{what}: normal map without TEXCOORD_0")
    influences = None
    if skinned:
        joint_count, inverse_binds = skin
        joints = optional("JOINTS_0", 4)
        weights = optional("WEIGHTS_0", 4)
        influences = [skin_influences(j, w, joint_count, what) for j, w in zip(joints, weights)]

    if "indices" in prim:
        indices = [i for (i,) in gltf.accessor(prim["indices"], f"{what} indices")]
        if any(i >= count for i in indices):
            fail(f"{what}: index out of range")
    else:
        indices = list(range(count))
    indices = triangle_list(mode, indices)

    def vertex(i, normal):
        p = positions[i]
        n = normalized(normals[i]) if normals else normal
        u, v = uvs[i][:2] if uvs else (0.0, 0.0)
        if colors:
            c = colors[i]
            rgba = (color_byte(c[0]), color_byte(c[1]), color_byte(c[2]), color_byte(c[3]) if len(c) > 3 else 255)
        else:
            rgba = (255, 255, 255, 255)
        corners.append((tuple(p[:3]), n, (u, v)))
        if given_tangents:
            t = given_tangents[i]
            tangent_list.append((*normalized(t[:3], (1.0, 0.0, 0.0)), -1.0 if t[3] < 0.0 else 1.0))
        return struct.pack(">8f4B", p[0], p[1], p[2], n[0], n[1], n[2], u, v, *rgba)

    # Corners are keys into the vertex cache. With normals a corner is a glTF vertex; without,
    # the flat normal belongs to the triangle, so every corner is a vertex of its own.
    # A skinned mesh also collects the skin joints its vertices use (palette: skin joint ->
    # index in the mesh) and how far each one's vertices reach from it in its bind space.
    meshes, remap, vertices, out = [], {}, [], []
    skin_bytes, palette, radius = [], {}, []
    corners, tangent_list = [], []  # per vertex: (position, normal, uv); given tangents

    def skin_vertex(i):
        p = positions[i]
        local = []
        for j, w in influences[i]:
            if j not in palette:
                palette[j] = len(palette)
                radius.append(0.0)
            k = palette[j]
            q = transform_point(inverse_binds[j], p)
            radius[k] = max(radius[k], math.sqrt(dot(q, q)))
            local.append((k, w))
        local += [(local[0][0], 0)] * (4 - len(local))
        return struct.pack(">8B", *(k for k, _ in local), *(w for _, w in local))

    def flush():
        if out:
            joints = None
            if skinned:
                joints = [(j, radius[k]) for j, k in sorted(palette.items(), key=lambda x: x[1])]
            tangent_bytes = None
            if tangents:
                values = tangent_list if given_tangents else compute_tangents(corners, out)
                tangent_bytes = b"".join(struct.pack(">4f", *t) for t in values)
            meshes.append((b"".join(vertices), list(out), len(vertices),
                           b"".join(skin_bytes) if skinned else None, joints, tangent_bytes))
        remap.clear()
        corners.clear()
        tangent_list.clear()
        vertices.clear()
        out.clear()
        skin_bytes.clear()
        palette.clear()
        radius.clear()

    for t in range(0, len(indices), 3):
        tri = indices[t:t + 3]
        if normals:
            keys, face = tri, None
        else:
            keys = [(t, k) for k in range(3)]
            a, b, c = (positions[i] for i in tri)
            face = normalized(cross(sub(b, a), sub(c, a)))
        new = [i for k, i in zip(keys, tri) if k not in remap]
        full = len(vertices) + len(new) > max_vertices
        if skinned and not full:
            joints = {j for i in new for j, _ in influences[i] if j not in palette}
            full = len(palette) + len(joints) > MAX_JOINTS
        if full:
            flush()
        for key, i in zip(keys, tri):
            index = remap.get(key)
            if index is None:
                index = len(vertices)
                remap[key] = index
                vertices.append(vertex(i, face))
                if skinned:
                    skin_bytes.append(skin_vertex(i))
            out.append(index)
    flush()
    return meshes


def image_size(what, data):
    """(width, height) of a PNG or JPEG file, None for any other format."""
    if data[:8] == b"\x89PNG\r\n\x1a\n":
        return struct.unpack(">II", data[16:24])
    if data[:3] == b"\xff\xd8\xff":
        i = 2
        while i + 9 < len(data):
            if data[i] != 0xFF:
                i += 1
                continue
            marker = data[i + 1]
            length = struct.unpack(">H", data[i + 2:i + 4])[0]
            if marker in (0xC0, 0xC1, 0xC2):
                h, w = struct.unpack(">HH", data[i + 5:i + 9])
                return w, h
            i += 2 + length
        fail(f"{what}: no JPEG frame header")
    return None


def sampler_values(gltf, index):
    if index is None:
        return FILTER_TRILINEAR, WRAP_REPEAT, WRAP_REPEAT
    s = gltf.item("samplers", index)
    mag, minf = s.get("magFilter"), s.get("minFilter")
    if mag == NEAREST and minf in (None, NEAREST, NEAREST_MIPMAP_NEAREST):
        filt = FILTER_NEAREST
    elif minf in (NEAREST, LINEAR, NEAREST_MIPMAP_NEAREST, LINEAR_MIPMAP_NEAREST):
        filt = FILTER_BILINEAR
    else:
        filt = FILTER_TRILINEAR
    wraps = []
    for key in ("wrapS", "wrapT"):
        value = s.get(key, 10497)
        if value not in WRAPS:
            warn(f"sampler {index}: unknown {key} {value}, using repeat")
        wraps.append(WRAPS.get(value, WRAP_REPEAT))
    return filt, wraps[0], wraps[1]


class Converter:
    def __init__(self, gltf, max_vertices, compress=False):
        self.gltf = gltf
        self.max_vertices = max_vertices
        self.compress = compress  # base colour images as DDS (DXT1 / DXT5)
        # (material index, vertex bytes, indices, vertex count, skin bytes or None,
        #  joints [(glTF node, radius, inverse bind)] or None, tangent bytes or None)
        self.meshes = []
        self.mesh_ranges = {}    # (glTF mesh, skin) -> (first, count)
        self.materials = []      # packed records
        self.material_index = {}  # (glTF material (None: the default one), skinned) -> index
        self.skins = {}          # glTF skin -> (joint nodes, inverse bind matrices)
        self.images = []         # embedded image data
        self.image_index = {}    # (glTF image, compressed) -> index into images, or None (unusable)
        self.textures = []       # (image index, filter, wrapU, wrapV)
        self.texture_index = {}  # (glTF texture, compressed) -> index into textures, or None
        self.compressed = 0      # images stored as DDS

    def image(self, index, compress=False):
        if (index, compress) not in self.image_index:
            img = self.gltf.item("images", index)
            what = f"image {index}" + (f" ({img['name']})" if "name" in img else "")
            if "uri" in img:
                data = self.gltf.uri_data(img["uri"], what)
            elif "bufferView" in img:
                buf, start, end, _ = self.gltf.view(img["bufferView"])
                data = buf[start:end]
            else:
                fail(f"{what}: no data")
            size = image_size(what, data)
            if size is None:
                warn(f"{what}: not PNG or JPEG (only these are decoded on the console), dropped")
                self.image_index[index, compress] = None
            else:
                if size[0] > MAX_SIZE or size[1] > MAX_SIZE:
                    fail(f"{what}: {size[0]}x{size[1]} is larger than {MAX_SIZE}x{MAX_SIZE}")
                if compress:
                    import io
                    try:
                        pixels, w, h = ddsconv.load_pixels(io.BytesIO(data))
                    except ImportError:
                        fail("--compress needs Pillow (python3-pil) to decode the images")
                    data = ddsconv.dds(pixels, w, h)
                    self.compressed += 1
                self.image_index[index, compress] = len(self.images)
                self.images.append(data)
        return self.image_index[index, compress]

    def texture(self, index, compress=False):
        if (index, compress) not in self.texture_index:
            t = self.gltf.item("textures", index)
            result = None
            if "source" in t:
                image = self.image(t["source"], compress)
                if image is not None:
                    result = len(self.textures)
                    self.textures.append((image,) + sampler_values(self.gltf, t.get("sampler")))
            else:
                warn(f"texture {index}: no PNG / JPEG source, dropped")
            self.texture_index[index, compress] = result
        return self.texture_index[index, compress]

    def material(self, index, skinned=False):
        if (index, skinned) in self.material_index:
            return self.material_index[index, skinned]
        if index is None:
            diffuse, specular, shininess = (1.0, 1.0, 1.0, 1.0), (0.1, 0.1, 0.1), 16.0
            texture, blend, cutoff, flags, uv = -1, BLEND_OPAQUE, 0.5, 0, (1.0, 1.0, 0.0, 0.0)
            normal_texture = -1
        else:
            m = self.gltf.item("materials", index)
            what = f"material {index}" + (f" ({m['name']})" if "name" in m else "")
            pbr = m.get("pbrMetallicRoughness", {})
            base = list(pbr.get("baseColorFactor", [1.0, 1.0, 1.0, 1.0]))
            metallic = float(pbr.get("metallicFactor", 1.0))
            roughness = float(pbr.get("roughnessFactor", 1.0))
            if "metallicRoughnessTexture" in pbr:
                # The texture usually carries the real values and the factors stay at 1:
                # assume a dielectric rather than a rough metal.
                warn(f"{what}: metallicRoughnessTexture ignored, treated as non-metal")
                metallic = 0.0
            for key in ("occlusionTexture", "emissiveTexture"):
                if key in m:
                    warn(f"{what}: {key} ignored")
            if any(x > 0.0 for x in m.get("emissiveFactor", [0.0, 0.0, 0.0])):
                warn(f"{what}: emissive ignored")
            metallic = max(0.0, min(metallic, 1.0))
            roughness = max(0.0, min(roughness, 1.0))
            diffuse = tuple(x * (1.0 - 0.5 * metallic) for x in base[:3]) + (base[3],)
            strength = (1.0 - roughness) ** 2
            specular = tuple((0.2 + (x - 0.2) * metallic) * strength for x in base[:3])
            shininess = max(2.0, min(2.0 / max(roughness ** 4, 1e-4) - 2.0, 512.0))
            unlit = "KHR_materials_unlit" in m.get("extensions", {})
            if unlit:
                diffuse, specular = tuple(base[:4]), (0.0, 0.0, 0.0)

            texture, uv = -1, (1.0, 1.0, 0.0, 0.0)
            info = pbr.get("baseColorTexture")
            if info is not None:
                t = self.texture(info.get("index"), self.compress)
                texcoord = info.get("texCoord", 0)
                transform = info.get("extensions", {}).get("KHR_texture_transform")
                if transform:
                    texcoord = transform.get("texCoord", texcoord)
                    if transform.get("rotation", 0.0) != 0.0:
                        warn(f"{what}: KHR_texture_transform rotation ignored")
                    scale = transform.get("scale", [1.0, 1.0])
                    offset = transform.get("offset", [0.0, 0.0])
                    uv = (scale[0], scale[1], offset[0], offset[1])
                if texcoord != 0:
                    warn(f"{what}: base colour texture uses TEXCOORD_{texcoord}, dropped")
                elif t is not None:
                    texture = t

            normal_texture = self.normal_texture(index)
            info = m.get("normalTexture")
            if normal_texture >= 0 and float(info.get("scale", 1.0)) != 1.0:
                warn(f"{what}: normalTexture scale ignored")

            mode = m.get("alphaMode", "OPAQUE")
            blend = {"MASK": BLEND_ALPHA_TEST, "BLEND": BLEND_ALPHA_BLEND}.get(mode, BLEND_OPAQUE)
            cutoff = float(m.get("alphaCutoff", 0.5))
            flags = FLAG_DOUBLE_SIDED if m.get("doubleSided") else 0
            if unlit:
                flags |= FLAG_UNLIT
        if skinned:
            flags |= FLAG_SKINNED
        record = struct.pack(">4f3ffiIfI4fi3I", *diffuse, *specular, shininess, texture, blend, cutoff, flags, *uv,
                             normal_texture, 0, 0, 0)
        self.material_index[index, skinned] = len(self.materials)
        self.materials.append(record)
        return self.material_index[index, skinned]

    def normal_texture(self, index):
        """The normal map of glTF material index (None: the default material), -1 for none."""
        if index is None:
            return -1
        m = self.gltf.item("materials", index)
        info = m.get("normalTexture")
        if info is None:
            return -1
        what = f"material {index}" + (f" ({m['name']})" if "name" in m else "")
        texcoord = info.get("extensions", {}).get("KHR_texture_transform", {}).get("texCoord",
                                                                                  info.get("texCoord", 0))
        if texcoord != 0:
            warn(f"{what}: normal texture uses TEXCOORD_{texcoord}, dropped")
            return -1
        t = self.texture(info.get("index"))
        return -1 if t is None else t

    def skin(self, index):
        if index not in self.skins:
            s = self.gltf.item("skins", index)
            what = f"skin {index}" + (f" ({s['name']})" if "name" in s else "")
            joints = list(s.get("joints", []))
            if not joints:
                fail(f"{what}: no joints")
            identity = (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
            if "inverseBindMatrices" in s:
                binds = self.gltf.accessor(s["inverseBindMatrices"], f"{what} inverseBindMatrices")
                if len(binds) < len(joints) or (binds and len(binds[0]) != 16):
                    fail(f"{what}: needs one MAT4 inverse bind matrix per joint")
            else:
                binds = [identity] * len(joints)
            self.skins[index] = (joints, [tuple(float(x) for x in m) for m in binds[:len(joints)]])
        return self.skins[index]

    def mesh(self, index, skin=None):
        if (index, skin) not in self.mesh_ranges:
            m = self.gltf.item("meshes", index)
            name = m.get("name")
            first = len(self.meshes)
            joint_nodes, binds = self.skin(skin) if skin is not None else (None, None)
            for p, prim in enumerate(m.get("primitives", [])):
                what = f"mesh {index}" + (f" ({name})" if name else "") + f" primitive {p}"
                parts = convert_primitive(self.gltf, prim, what, self.max_vertices,
                                          (len(joint_nodes), binds) if skin is not None else None,
                                          self.normal_texture(prim.get("material")) >= 0)
                for vertex_bytes, indices, count, skin_bytes, joints, tangent_bytes in parts:
                    material = self.material(prim.get("material"), joints is not None)
                    if joints is not None:
                        joints = [(joint_nodes[j], r, binds[j]) for j, r in joints]
                    self.meshes.append((material, vertex_bytes, indices, count, skin_bytes, joints, tangent_bytes))
            self.mesh_ranges[index, skin] = (first, len(self.meshes) - first)
        return self.mesh_ranges[index, skin]


def matrix_to_trs(m, what):
    """Column-major 4x4 -> translation, rotation (x, y, z, w), scale."""
    if len(m) != 16:
        fail(f"{what}: matrix needs 16 numbers")
    columns = [m[0:3], m[4:7], m[8:11]]
    translation = tuple(m[12:15])
    scale = [math.sqrt(dot(c, c)) for c in columns]
    if min(scale) < 1e-12:
        warn(f"{what}: degenerate matrix, using no rotation")
        return translation, (0.0, 0.0, 0.0, 1.0), tuple(scale)
    if dot(cross(columns[0], columns[1]), columns[2]) < 0:
        scale[0] = -scale[0]
    if abs(dot(columns[0], columns[1])) + abs(dot(columns[0], columns[2])) + abs(dot(columns[1], columns[2])) > \
            1e-4 * max(abs(s) for s in scale) ** 2:
        warn(f"{what}: matrix with shear, the shear is lost")
    r = [[columns[c][row] / scale[c] for c in range(3)] for row in range(3)]  # r[row][column]
    trace = r[0][0] + r[1][1] + r[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        q = ((r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s, 0.25 * s)
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2
        q = (0.25 * s, (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s, (r[2][1] - r[1][2]) / s)
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2
        q = ((r[0][1] + r[1][0]) / s, 0.25 * s, (r[1][2] + r[2][1]) / s, (r[0][2] - r[2][0]) / s)
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2
        q = ((r[0][2] + r[2][0]) / s, (r[1][2] + r[2][1]) / s, 0.25 * s, (r[1][0] - r[0][1]) / s)
    return translation, q, tuple(scale)


def hermite(v0, b0, v1, a1, dt, s):
    """glTF cubic spline between keys: value v0 with out-tangent b0 to v1 with in-tangent a1."""
    s2, s3 = s * s, s * s * s
    h00, h10, h01, h11 = 2 * s3 - 3 * s2 + 1, s3 - 2 * s2 + s, -2 * s3 + 3 * s2, s3 - s2
    return tuple(h00 * v0[k] + h10 * dt * b0[k] + h01 * v1[k] + h11 * dt * a1[k] for k in range(len(v0)))


def normalized4(q):
    length = math.sqrt(sum(x * x for x in q))
    return tuple(x / length for x in q) if length > 1e-20 else (0.0, 0.0, 0.0, 1.0)


def convert_animations(gltf, node_map, scale):
    """Returns (animations, channels): (name, duration, first channel, channel count) and
    (node, path code, interpolation, times, values) tuples."""
    animations, channels = [], []
    for ai, a in enumerate(gltf.array("animations")):
        what = f"animation {ai}" + (f" ({a['name']})" if "name" in a else "")
        samplers = a.get("samplers", [])
        first, duration = len(channels), 0.0
        for ci, ch in enumerate(a.get("channels", [])):
            cwhat = f"{what} channel {ci}"
            target = ch.get("target", {})
            path, node = target.get("path"), target.get("node")
            if path == "weights":
                warn(f"{what}: morph target weights are ignored")
                continue
            if path not in PATHS:
                warn(f"{cwhat}: path {path!r} is not supported, skipped")
                continue
            if node not in node_map:
                warn(f"{cwhat}: its node is not in the scene, skipped")
                continue
            sampler_index = ch.get("sampler")
            if not isinstance(sampler_index, int) or not 0 <= sampler_index < len(samplers):
                fail(f"{cwhat}: sampler {sampler_index} does not exist")
            sampler = samplers[sampler_index]
            code, comps = PATHS[path]
            times = [float(t) for (t, *_) in gltf.accessor(sampler.get("input"), f"{cwhat} times")]
            values = [tuple(float(x) for x in v) for v in gltf.accessor(sampler.get("output"), f"{cwhat} values")]
            if not times:
                warn(f"{cwhat}: no keys, skipped")
                continue
            if any(times[i + 1] < times[i] for i in range(len(times) - 1)) or times[0] < 0.0:
                fail(f"{cwhat}: key times must be ascending and not negative")
            if values and len(values[0]) != comps:
                fail(f"{cwhat}: {path} values need {comps} components")
            mode = sampler.get("interpolation", "LINEAR")
            if mode == "CUBICSPLINE":
                if len(values) != 3 * len(times):
                    fail(f"{cwhat}: a cubic spline needs 3 values per key")
                tangents_in, keys, tangents_out = values[0::3], values[1::3], values[2::3]
                new_times, new_values = [], []
                for k in range(len(times) - 1):
                    t0, t1 = times[k], times[k + 1]
                    steps = max(1, math.ceil((t1 - t0) * CUBIC_RATE))
                    for j in range(steps):
                        f = j / steps
                        new_times.append(t0 + f * (t1 - t0))
                        new_values.append(hermite(keys[k], tangents_out[k], keys[k + 1], tangents_in[k + 1],
                                                  t1 - t0, f))
                new_times.append(times[-1])
                new_values.append(keys[-1])
                times, values, interp = new_times, new_values, INTERP_LINEAR
            elif mode in ("LINEAR", "STEP"):
                if len(values) != len(times):
                    fail(f"{cwhat}: {len(values)} values for {len(times)} keys")
                interp = INTERP_STEP if mode == "STEP" else INTERP_LINEAR
            else:
                fail(f"{cwhat}: interpolation {mode} is not supported")
            index, is_root = node_map[node]
            if code == 1:
                values = [normalized4(q) for q in values]
            elif is_root and scale != 1.0:
                # As for the node's own transform: the model's scale goes onto its roots.
                values = [tuple(x * scale for x in v) for v in values]
            channels.append((index, code, interp, times, values))
            duration = max(duration, times[-1])
        if len(channels) > first:
            name = a.get("name", f"animation{ai}")
            animations.append((name, duration, first, len(channels) - first))
        else:
            warn(f"{what}: nothing it moves is converted, left out")
    return animations, channels


def build(args):
    gltf = Gltf(args.input)
    conv = Converter(gltf, args.max_vertices, args.compress)

    if not gltf.array("scenes"):
        fail(f"{args.input}: no scene")
    scene = gltf.item("scenes", gltf.json.get("scene", 0))
    if gltf.array("cameras"):
        warn("cameras are ignored")
    if "KHR_lights_punctual" in gltf.json.get("extensions", {}):
        warn("lights are ignored")

    # Depth first, so a parent always comes before its children.
    nodes = []  # packed records
    node_map = {}  # glTF node -> (index in nodes, is a root)
    seen = set()
    mirrored = False

    def visit(index, parent):
        nonlocal mirrored
        if index in seen:
            fail(f"node {index} appears twice in the scene (not a tree)")
        seen.add(index)
        n = gltf.item("nodes", index)
        what = f"node {index}" + (f" ({n['name']})" if "name" in n else "")
        if "matrix" in n:
            translation, rotation, scale = matrix_to_trs([float(x) for x in n["matrix"]], what)
        else:
            translation = tuple(float(x) for x in n.get("translation", (0.0, 0.0, 0.0)))
            rotation = tuple(float(x) for x in n.get("rotation", (0.0, 0.0, 0.0, 1.0)))
            scale = tuple(float(x) for x in n.get("scale", (1.0, 1.0, 1.0)))
        if parent < 0 and args.scale != 1.0:
            # The model's scale goes onto its root nodes: S * (T R S_n) = (S T) R (S S_n).
            translation = tuple(x * args.scale for x in translation)
            scale = tuple(x * args.scale for x in scale)
        if scale[0] * scale[1] * scale[2] < 0:
            mirrored = True
        first, count = conv.mesh(n["mesh"], n.get("skin")) if "mesh" in n else (0, 0)
        name = n.get("name", "").encode("utf-8")[:NAME_SIZE - 1]
        mine = len(nodes)
        node_map[index] = (mine, parent < 0)
        nodes.append(struct.pack(">iII3f4f3f3I32s", parent, first, count, *translation, *rotation, *scale,
                                 0, 0, 0, name))
        for child in n.get("children", []):
            visit(child, mine)

    for root in scene.get("nodes", []):
        visit(root, -1)
    if mirrored:
        warn("mirrored nodes (negative scale) are drawn inside out unless their material is double-sided")
    if not conv.meshes:
        fail(f"{args.input}: the scene has no triangles")
    animations, channels = convert_animations(gltf, node_map, args.scale)

    def align(n):
        return (n + 15) & ~15

    offset = align(32) + align(80 * len(conv.materials)) + align(16 * len(conv.textures)) + \
        align(96 * len(nodes)) + align(48 * len(animations)) + align(16 * len(channels)) + \
        align(32 * len(conv.meshes))
    image_offsets, blobs = [], []
    for data in conv.images:
        image_offsets.append(offset)
        blobs.append(data)
        offset = align(offset + len(data))
    texture_records = [struct.pack(">IIBBBxI", image_offsets[image], len(conv.images[image]), filt, wrap_u, wrap_v, 0)
                       for image, filt, wrap_u, wrap_v in conv.textures]
    mesh_records = []
    for material, vertex_bytes, indices, count, skin_bytes, joints, tangent_bytes in conv.meshes:
        blob = vertex_bytes + struct.pack(f">{len(indices)}H", *indices)
        at = offset
        blobs.append(blob)
        offset = align(offset + len(blob))
        joints_at = skin_at = 0
        if joints:
            records = []
            for node, radius, m in joints:
                if node not in node_map:
                    fail(f"skin joint node {node} is not in the scene")
                rows = [m[c * 4 + r] for r in range(3) for c in range(4)]  # column-major -> rows 0-2
                records.append(struct.pack(">IfII12f", node_map[node][0], radius, 0, 0, *rows))
            joints_at = offset
            blobs.append(b"".join(records))
            offset = align(offset + 64 * len(records))
            skin_at = offset
            blobs.append(skin_bytes)
            offset = align(offset + len(skin_bytes))
        tangents_at = 0
        if tangent_bytes:
            tangents_at = offset
            blobs.append(tangent_bytes)
            offset = align(offset + len(tangent_bytes))
        mesh_records.append(struct.pack(">8I", material, count, len(indices), at, len(joints or ()), joints_at,
                                        skin_at, tangents_at))
    channel_records = []
    for node, code, interp, times, values in channels:
        blob = struct.pack(f">{len(times)}f", *times) + b"".join(struct.pack(f">{len(v)}f", *v) for v in values)
        channel_records.append(struct.pack(">IBBHII", node, code, interp, 0, len(times), offset))
        blobs.append(blob)
        offset = align(offset + len(blob))
    animation_records = [struct.pack(">32sfIII", name.encode("utf-8")[:NAME_SIZE - 1], duration, first, count, 0)
                         for name, duration, first, count in animations]

    def padded(chunks):
        data = b"".join(chunks)
        return data + b"\0" * (align(len(data)) - len(data))

    out = padded([struct.pack(">4sIIIIIII", MAGIC, VERSION, len(conv.meshes), len(conv.materials),
                              len(conv.textures), len(nodes), len(animations), len(channels))])
    out += padded(conv.materials) + padded(texture_records) + padded(nodes) + padded(animation_records) + \
        padded(channel_records) + padded(mesh_records)
    for blob in blobs:
        out += padded([blob])
    with open(args.output, "wb") as f:
        f.write(out)

    vertices = sum(m[3] for m in conv.meshes)
    triangles = sum(len(m[2]) for m in conv.meshes) // 3
    skinned = sum(1 for m in conv.meshes if m[5])
    tangents = sum(1 for m in conv.meshes if m[6])
    print(f"nmdlconv: {os.path.basename(args.output)}: {len(nodes)} nodes, {len(conv.meshes)} meshes "
          f"({skinned} skinned, {tangents} with tangents), "
          f"{vertices} vertices, {triangles} triangles, {len(conv.materials)} materials, "
          f"{len(conv.textures)} textures ({conv.compressed} compressed), {len(animations)} animations, "
          f"{len(out)} bytes")


def main():
    parser = argparse.ArgumentParser(description="Convert a glTF 2.0 model into a nucleus .nmdl file.")
    parser.add_argument("input", help="the .gltf (its buffers and images are found next to it) or .glb file")
    parser.add_argument("output", help="the .nmdl file to write")
    parser.add_argument("--scale", type=float, default=1.0, help="scale the whole model by this factor")
    parser.add_argument("--max-vertices", type=int, default=65536,
                        help="split meshes above this many vertices (3..65536, default 65536)")
    parser.add_argument("--compress", action="store_true",
                        help="store base colour images DXT-compressed (DDS, with mip levels; needs Pillow)")
    args = parser.parse_args()
    if not 3 <= args.max_vertices <= 65536:
        fail("--max-vertices must be 3..65536")
    if args.scale <= 0.0:
        fail("--scale must be positive")
    build(args)


if __name__ == "__main__":
    main()
