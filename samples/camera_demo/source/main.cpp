// camera_demo — milestone 3: an unlit cube driven by a vectormath model-view-projection.
//   Centre cube spins in the fixed-step update (rendered interpolated); eight smaller cubes
//   orbit it to show depth and perspective.
//   Right stick: orbit the camera   L1 / R1: zoom   Triangle: cycle cull mode
//   Select: toggle stats            Start: quit

#include <math.h>
#include <stdio.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

namespace {

using namespace nucleus;

const Color kFaceColors[6] = {
	Color(0.90f, 0.20f, 0.20f),	// +X red
	Color(0.20f, 0.80f, 0.80f),	// -X cyan
	Color(0.20f, 0.85f, 0.25f),	// +Y green
	Color(0.85f, 0.25f, 0.85f),	// -Y magenta
	Color(0.25f, 0.35f, 0.95f),	// +Z blue
	Color(0.95f, 0.85f, 0.20f),	// -Z yellow
};

const char *cullModeName(CullMode m)
{
	switch (m) {
	case CullMode::None:	return "none";
	case CullMode::Back:	return "back";
	case CullMode::Front:	return "front";
	}
	return "?";
}

class CameraDemo : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.08f, 0.08f, 0.12f);

		Result r = shader_.compile("unlit", BuiltinShaders::kUnlitVertex, BuiltinShaders::kUnlitFragment);
		if (!ok(r))
			return r;
		mvpParam_ = shader_.vertexConst("modelViewProj");
		tintParam_ = shader_.vertexConst("tint");
		if (!mvpParam_ || !tintParam_) {
			printf("camera_demo: unlit shader lacks modelViewProj / tint\n");
			return Result::ErrShaderCompile;
		}

		r = Primitives::createCube(cube_, 1.0f, Colors::White, kFaceColors);
		if (!ok(r))
			return r;

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		updateCamera();
		return Result::Ok;
	}

	void onShutdown() override
	{
		cube_.release();
		shader_.release();
	}

	void onFixedUpdate(f32 dt) override
	{
		prevSpin_ = spin_;
		spin_ += dt * degToRad(45.0f);	// 45 deg/s
	}

	void onUpdate(f32 dt) override
	{
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (in.pressed(BtnTriangle)) {
			const CullMode next = renderer().cullMode() == CullMode::Back ? CullMode::Front
								: renderer().cullMode() == CullMode::Front ? CullMode::None
								: CullMode::Back;
			renderer().setCullMode(next);
		}

		const Stick r = in.rightStick();
		yaw_ -= r.x * degToRad(90.0f) * dt;
		pitch_ += r.y * degToRad(90.0f) * dt;
		const f32 limit = degToRad(85.0f);
		if (pitch_ > limit) pitch_ = limit;
		if (pitch_ < -limit) pitch_ = -limit;

		if (in.held(BtnL1)) distance_ += 6.0f * dt;
		if (in.held(BtnR1)) distance_ -= 6.0f * dt;
		if (distance_ < 2.0f) distance_ = 2.0f;
		if (distance_ > 40.0f) distance_ = 40.0f;

		updateCamera();
	}

	void onRender(f32 alpha) override
	{
		gcmContextData *ctx = renderer().context();
		const Matrix4 viewProj = camera_.viewProjection();
		const f32 spin = prevSpin_ + (spin_ - prevSpin_) * alpha;

		shader_.bind(ctx);
		shader_.setVertexConst(ctx, tintParam_, Vector4(1.0f, 1.0f, 1.0f, 1.0f));

		// Centre cube: tumbling around two axes.
		const Matrix4 centre = Matrix4::rotationY(spin) * Matrix4::rotationX(spin * 0.6f) *
							   Matrix4::scale(Vector3(1.5f));
		drawCube(viewProj, centre);

		// Ring of eight small cubes orbiting the centre, each spinning on its own.
		for (u32 i = 0; i < 8; ++i) {
			const f32 a = spin * 0.5f + static_cast<f32>(i) * (kPi / 4.0f);
			const Matrix4 model = Matrix4::translation(Vector3(4.0f * cosf(a), sinf(a * 2.0f) * 0.75f, 4.0f * sinf(a))) *
								  Matrix4::rotationZYX(Vector3(spin, spin * 1.3f, 0.0f)) *
								  Matrix4::scale(Vector3(0.6f));
			drawCube(viewProj, model);
		}

		DebugText &t = debugText();
		const s32 line = t.lineHeight();
		s32 y = 2 * line;
		t.setColor(0.6f, 0.9f, 1.0f);
		y = t.print(0, y, "nucleus camera_demo - milestone 3 (mesh + MVP)");
		t.setColor(1.0f, 1.0f, 1.0f);
		const Point3 &p = camera_.position();
		y = t.printf(0, y, "camera (%.2f %.2f %.2f)  yaw %.0f  pitch %.0f  dist %.1f  cull %s",
					 static_cast<f32>(p.getX()), static_cast<f32>(p.getY()), static_cast<f32>(p.getZ()),
					 radToDeg(yaw_), radToDeg(pitch_), distance_, cullModeName(renderer().cullMode()));
		t.setColor(0.7f, 0.7f, 0.7f);
		t.print(0, y, "R stick: orbit  L1/R1: zoom  TRIANGLE: cull mode  SELECT: stats  START: quit");
	}

private:
	void drawCube(const Matrix4 &viewProj, const Matrix4 &model)
	{
		shader_.setVertexConst(renderer().context(), mvpParam_, viewProj * model);
		cube_.draw(renderer());
	}

	void updateCamera()
	{
		const Point3 eye(distance_ * cosf(pitch_) * sinf(yaw_),
						 distance_ * sinf(pitch_),
						 distance_ * cosf(pitch_) * cosf(yaw_));
		camera_.lookAt(eye, Point3(0.0f, 0.0f, 0.0f));
	}

	ShaderProgram shader_;
	rsxProgramConst *mvpParam_ = nullptr;
	rsxProgramConst *tintParam_ = nullptr;
	Mesh cube_;
	Camera camera_;

	f32 spin_ = 0.0f;
	f32 prevSpin_ = 0.0f;
	f32 yaw_ = degToRad(30.0f);
	f32 pitch_ = degToRad(20.0f);
	f32 distance_ = 10.0f;
};

} // namespace

int main(int, const char **)
{
	CameraDemo demo;
	return demo.run();
}
