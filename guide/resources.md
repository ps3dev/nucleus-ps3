# Meshes, shaders and textures {#guide_resources}

Reference: [Mesh](@ref nucleus::Mesh), [Primitives](@ref nucleus::Primitives), [ShaderProgram](@ref nucleus::ShaderProgram), [BuiltinShaders](@ref nucleus::BuiltinShaders), [Texture](@ref nucleus::Texture), [Textures](@ref nucleus::Textures), [Image](@ref nucleus::Image).

- `Mesh` is a static indexed triangle list in RSX memory, with a bounding sphere for culling.
  - Vertices carry position, normal, uv and RGBA; indices are 16-bit.
  - An optional tangent stream (xyz, w = handedness) serves normal maps; `computeTangents()`
    makes one from the uvs.
  - Skinned meshes add up to 4 joints per vertex, and up to 128 joints.
  - `Primitives::createCube`, `Plane`, `Sphere`, `Capsule`, `Cylinder`, `Cone` and
    `Torus` make shapes, with tangents.
- `ShaderProgram` is a Cg vertex and fragment pair.
  - `BuiltinShaders::load()` loads the built-ins: `Unlit`, `Normals`, `Lit` (ambient +
    directional), `LitEnv` (+ sky ambient and the environment's reflection), `LitPoint` (one
    point light), `LitSpot` (one spot light), `LitNormalMap`, `LitPointNormalMap`,
    `LitSpotNormalMap` and `LitEnvNormalMap` (with a tangent-space normal map), and their
    `*Skinned` variants; `LitGround`, `LitEnvGround`, `LitPointGround` and `LitSpotGround` mix
    four textures for the ground.
  - `load(name, vpo, fpo)` loads programs compiled with `rsx-cgc -bin`; `compile()` compiles Cg
    source on the console.
- `Texture` is a 2D texture up to 4096x4096, with mip chains: swizzled for power-of-two sizes,
  else linear.
  - `sampler()` sets filter (up to trilinear and 16x anisotropic) and wrap modes.
  - `Image` and `Textures::load()` decode PNG (every colour type) and JPEG.
  - DXT1, DXT3 and DXT5 take 1/8 or 1/4 of the memory of A8R8G8B8.
    `TextureOptions::compression` compresses as a texture is created (DXT1, DXT5, or by
    alpha); `Textures::load()` (from memory) and `loadFile()` (from the file system) also read
    DDS files, made offline by `tools/ddsconv.py`. In camera_demo (`--dxt`) compression
    changes no GPU time: its textures fit the texture cache.
  - `Textures::createNormalMap()` makes a normal map from a height field (green up, as glTF).
  - `createInHostMemory()` makes a linear texture in main memory that the PPU or SPUs write.
  - `createCube()` makes a cube map from six square faces (A8R8G8B8 or DXT), `createCubeHalf()`
    from float texels (half floats: values beyond 1). The faces are laid out as OpenGL's;
    shaders sample them with `texCUBE`.
- Release textures and meshes only when the GPU is done with them: in `onShutdown()`, or after
  `Renderer::finish()`.

## Constants the scene fills

The scene fills these constants when a program declares them, matched by name:

| Constant | Program | Value |
|---|---|---|
| `modelViewProj`, `modelView`, `model`, `normalMatrix` | vertex | per object |
| `materialDiffuse`, `materialSpecular` | vertex | per material; specular w = shininess |
| `uvTransform` | vertex | per material: uv * xy + zw |
| `diffuseMap` (`sampler2D`) | fragment | per material, else white |
| `normalMap` (`sampler2D`) | fragment | per material, else flat; bound biased, reads -1..1 |
| `layerMap1`-`layerMap3` (`sampler2D`) | fragment | per material, else white |
| `weightMap` (`sampler2D`) | fragment | per material, else (1, 0, 0, 0) |
| `lightPosition`, `lightColor` | vertex | per point light pass, view space; w = 1 / range² |
| `lightSpot` | vertex | per spot light pass: the cone, xyz = direction · a, w = b |
| `ambientColor`, `ambientUp`, `dirLightDirection`, `dirLightColor` | fragment | per frame, view space |
| `envX`-`envZ`, `envMap` (`samplerCUBE`) | fragment | per frame: view → world rows, x.w = strength |
| `envLod` | vertex | per material: the environment's mip level |
| `lightBuffer` (`sampler2D`), `deferredParams` | fragment | deferred: the point light sum |
| `joints[384]` (`float4`) | vertex | per skinned draw: a 3x4 matrix per joint |

With `ambientUp`, `ambientColor` is the mean of `Lighting::ambient` and `ambientGround` and
`ambientUp` half their difference.

Meshes bind `POSITION`, `NORMAL`, `COLOR0`, `TEXCOORD0`, and `TANGENT` when they have tangents;
skinned ones also `BLENDWEIGHT` and `BLENDINDICES`. Fragment constants are patched into the
ucode once per frame: keep per-object data in vertex constants.
