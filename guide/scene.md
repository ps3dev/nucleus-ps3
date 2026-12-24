# Scenes and materials {#guide_scene}

Reference: [Scene](@ref nucleus::Scene), [SceneNode](@ref nucleus::SceneNode), [Material](@ref nucleus::Material), [Camera](@ref nucleus::Camera).

- `Scene::init(maxNodes, maxDraws, maxSkinJoints)` reserves everything up front.
  `createNode(parent)` returns a node (position, rotation, scale, children), `destroyNode()`
  removes it and its children, and `setRenderable(mesh, material)` makes it draw (neither is
  owned).
- `Material` holds `shader`, `lightShader` and `spotShader`; `diffuse`, `specular` and `shininess`;
  `diffuseMap`, `normalMap` and `uvTransform`; `blend`, `alphaCutoff` and `doubleSided`; and
  `castShadows` (default on).
- `blend` is `Opaque`, `AlphaTest` (pixels below `alphaCutoff` dropped), or `AlphaBlend` /
  `Additive` (no depth writes, no point lights, no shadows cast).
- `Scene::render(renderer, camera)` updates world matrices, culls, sorts and draws: opaque and
  alpha-tested by shader, material and depth, then blended back to front.
- `SceneNode::setSkin(nodes)` connects a skinned mesh to its joint nodes; the scene computes the
  joint matrices of every visible skinned draw each frame.
- `Scene::setSky(cubeMap, intensity)` draws a cube map behind everything: a quad at the far plane
  after the opaque objects fills only the pixels nothing covers, 2 cycles each (in camera_demo's
  field view, mostly sky above, 0.03 ms more than the clear colour). `Textures::createSky()`
  generates one: a gradient from the ground through the horizon to the zenith, and a sun whose
  disc is bright enough (16 by default) to bloom; mipmapped, in half floats or (`halfFloat`
  false) 8 bits.
- `Scene::setEnvironment(cubeMap, strength)` gives the scene an environment: materials with an
  `envShader` (`LitEnv` and its twins) draw with it instead of `shader`, reflecting the cube map
  times their specular colour and `strength`, blurred by shininess (the mip level as wide as
  the highlight), and taking ambient light from above and below. Use an 8-bit copy: half-float
  taps cost four times as much. The environment shaders cost 4 more cycles (5 with a normal
  map): 0.56 ms in camera_demo's close view, with a 128 x 128 8-bit sky on the shapes and the
  fence (the floor keeps `Lit`). Without an environment, or without an `envShader`, nothing
  changes and nothing is paid.
