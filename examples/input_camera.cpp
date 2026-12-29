// input_camera: the gamepad, a fly camera and text on the screen.
// Input tells buttons held down from buttons pressed in this frame, and gives the sticks with a
// dead zone. FlyCameraController flies a Camera with them. DebugText prints over the picture.
//
// Left stick: move   Right stick: look   L1 / R1: roll   L2 / R2: down / up   L3: faster
// R3: back to the start   Cross (hold): larger cubes   Square: invert the look   Start: quit

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class InputCamera : public Application {
protected:
	Result onInit() override
	{
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = Primitives::createCube(cube_);
		if (ok(r)) r = scene_.init(64, 64);
		if (!ok(r))
			return r;

		material_.shader = &lit_;
		material_.diffuse = Color(0.4f, 0.6f, 0.9f);
		for (u32 i = 0; i < kCubes; ++i) {
			nodes_[i] = scene_.createNode();
			if (!nodes_[i])
				return Result::ErrOutOfMemory;
			nodes_[i]->setPosition(Vector3(static_cast<f32>(i % 5) * 3.0f - 6.0f, 0.0f, static_cast<f32>(i / 5) * -3.0f));
			nodes_[i]->setRenderable(&cube_, &material_);
		}

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		camera_.lookAt(Point3(0.0f, 3.0f, 8.0f), Point3(0.0f, 0.0f, -4.0f));
		fly_.settings().moveSpeed = 6.0f;
		fly_.setHome(camera_.position(), camera_.orientation());	// where R3 goes back to
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		const Input &in = input();
		if (in.pressed(BtnStart))		// went down in this frame
			quit();
		if (in.pressed(BtnSquare))
			fly_.settings().invertY = !fly_.settings().invertY;
		const f32 scale = in.held(BtnCross) ? 1.5f : 1.0f;	// is down
		for (SceneNode *n : nodes_)
			n->setScale(scale);
		fly_.update(in, dt, camera_);
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);

		// Text goes over what is drawn; positions are pixels from the corner of the safe area.
		const Stick left = input().leftStick();
		const Point3 at = camera_.position();
		DebugText &text = debugText();
		s32 y = 2 * text.lineHeight();	// below the stats line of profile builds
		text.setColor(1.0f, 1.0f, 0.6f);
		y = text.print(0, y, input().connected() ? "input_camera" : "input_camera: no controller");
		text.setColor(1.0f, 1.0f, 1.0f);
		y = text.printf(0, y, "left stick %5.2f %5.2f   buttons %04x", left.x, left.y, input().buttons());
		text.printf(0, y, "camera %.1f %.1f %.1f", static_cast<f32>(at.getX()), static_cast<f32>(at.getY()),
					static_cast<f32>(at.getZ()));
	}

	void onShutdown() override
	{
		scene_.release();
		cube_.release();
		lit_.release();
	}

private:
	static constexpr u32 kCubes = 25;

	ShaderProgram lit_;
	Mesh cube_;
	Material material_;
	Scene scene_;
	SceneNode *nodes_[kCubes] = {};
	Camera camera_;
	FlyCameraController fly_;
};

int main(int, const char **)
{
	static InputCamera example;
	return example.run();
}
