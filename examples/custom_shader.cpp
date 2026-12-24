// custom_shader: a Cg shader of your own, compiled when the program starts.
// The scene fills the constants it knows by name (ShaderProgram::StandardParams): modelViewProj,
// materialDiffuse and so on. The program's own, here the time, are set before the scene is drawn.
// Compiling takes a moment; rsx-cgc compiles shaders offline, for ShaderProgram::load().
//
// Start: quit

#include <math.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

namespace {

const char kVertexSource[] = R"(
void main(float3 position : POSITION,
		  float2 uv : TEXCOORD0,
		  uniform float4x4 modelViewProj,
		  uniform float4 materialDiffuse,
		  out float4 oPosition : POSITION,
		  out float4 oColor : COLOR0,
		  out float2 oUv : TEXCOORD0)
{
	oPosition = mul(modelViewProj, float4(position, 1.0f));
	oColor = materialDiffuse;
	oUv = uv;
}
)";

// Rings that run outwards; RINGS comes from the defines below.
const char kFragmentSource[] = R"(
void main(float4 color : COLOR0,
		  float2 uv : TEXCOORD0,
		  uniform float4 time,
		  out float4 oColor : COLOR0)
{
	float radius = length(uv - float2(0.5f, 0.5f));
	float ring = 0.5f + 0.5f * sin(radius * RINGS - time.x);
	oColor = float4(color.rgb * ring, 1.0f);
}
)";

} // namespace

class CustomShader : public Application {
protected:
	Result onInit() override
	{
		const char *const defines[] = { "RINGS=60.0f" };
		Result r = shader_.compile("rings", kVertexSource, kFragmentSource, defines, 1);	// errors go to the TTY
		if (ok(r)) r = Primitives::createCube(cube_, 1.5f);
		if (ok(r)) r = scene_.init(8, 8);
		if (!ok(r))
			return r;
		timeConst_ = shader_.fragmentConst("time");	// nullptr when the shader does not use it

		material_.shader = &shader_;
		material_.diffuse = Color(0.3f, 0.8f, 1.0f);
		node_ = scene_.createNode();
		if (!node_)
			return Result::ErrOutOfMemory;
		node_->setRenderable(&cube_, &material_);

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 1.0f, 3.0f), Point3(0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		angle_ += dt * 0.5f;
		time_ = fmodf(time_ + dt * 5.0f, 2.0f * kPi);	// kept small: the shader's floats stay exact
		node_->setRotation(Quat::rotationY(angle_) * Quat::rotationX(angle_ * 0.7f));
	}

	void onRender(f32) override
	{
		// Fragment constants live in the program's code, which has a copy per frame in flight:
		// choose this frame's copy, set the value, then draw.
		const f32 time[4] = { time_, 0.0f, 0.0f, 0.0f };
		shader_.setFrame(renderer().frameIndex());
		shader_.setFragmentConst(renderer().context(), timeConst_, time);
		scene_.render(renderer(), camera_);
	}

	void onShutdown() override
	{
		scene_.release();
		cube_.release();
		shader_.release();
	}

private:
	ShaderProgram shader_;
	rsxProgramConst *timeConst_ = nullptr;
	Mesh cube_;
	Material material_;
	Scene scene_;
	SceneNode *node_ = nullptr;
	Camera camera_;
	f32 angle_ = 0.0f;
	f32 time_ = 0.0f;
};

int main(int, const char **)
{
	static CustomShader example;
	return example.run();
}
