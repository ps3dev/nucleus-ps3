// canvas: a score, a health bar, a picture and a small menu drawn over a scene.
// A Canvas draws text, images and rectangles in units of which the screen is always 720 high, so a
// layout looks the same in every video mode. A Font is smooth at any size.
//
// Up / Down: choose from the menu   Cross: do it   Start: quit

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class Display : public Application {
protected:
	Result onInit() override
	{
		renderer().setClearColor(0.25f, 0.4f, 0.6f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = Primitives::createCube(cube_, 1.5f);
		if (ok(r)) r = Textures::createParticle(disc_, 64, 0.9f);
		if (ok(r)) r = scene_.init(4, 4);
		if (ok(r)) r = font_.loadBuiltin();		// or loadFile(), with a font of tools/fontconv.py
		if (ok(r)) r = canvas_.init(renderer());
		if (!ok(r))
			return r;
		material_.shader = &lit_;
		material_.diffuse = Color(0.8f, 0.45f, 0.25f);
		node_ = scene_.createNode();
		if (!node_)
			return Result::ErrOutOfMemory;
		node_->setRenderable(&cube_, &material_);
		camera_.setPerspective(degToRad(50.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 2.0f, 5.0f), Point3(0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnUp))
			chosen_ = (chosen_ + kEntries - 1) % kEntries;
		if (input().pressed(BtnDown))
			chosen_ = (chosen_ + 1) % kEntries;
		if (input().pressed(BtnCross)) {
			if (chosen_ == 0)
				score_ += 250;
			else if (chosen_ == 1)
				health_ = health_ > 0.15f ? health_ - 0.15f : 1.0f;
			else
				quit();
		}
		angle_ += dt;
		node_->setRotation(Quat::rotationY(angle_));
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);

		// left(), top(), right() and bottom() keep off the borders, which TVs may cut off.
		Canvas &c = canvas_;
		c.printf(font_, c.right(), c.top(), 48.0f, {Color(1.0f, 0.85f, 0.35f), TextAlign::Right, 2.5f}, "%u", score_);

		const f32 bar = c.top() + 40.0f;	// below the statistics of profile builds
		c.image(disc_, c.left(), bar, 40.0f, 40.0f, Color(0.95f, 0.2f, 0.2f));
		c.rect(c.left() + 50.0f, bar + 10.0f, 240.0f, 20.0f, Color(0.0f, 0.0f, 0.0f, 0.5f));
		c.rect(c.left() + 53.0f, bar + 13.0f, 234.0f * health_, 14.0f, Color(0.95f, 0.2f, 0.2f));

		// The box fits the widest entry.
		static const char *const entries[kEntries] = {"More points", "Less health", "Quit"};
		const f32 size = 32.0f, line = font_.lineHeight(size) + 8.0f;
		f32 wide = 0.0f;
		for (const char *e : entries)
			wide = fmaxf(wide, font_.width(e, size));
		const f32 x = c.left(), y = c.bottom() - line * kEntries;
		c.rect(x, y - 8.0f, wide + 40.0f, line * kEntries + 8.0f, Color(0.0f, 0.0f, 0.0f, 0.5f));
		c.rect(x, y - 4.0f + line * static_cast<f32>(chosen_), wide + 40.0f, line, Color(0.2f, 0.45f, 0.9f, 0.8f));
		for (u32 i = 0; i < kEntries; ++i)
			c.text(font_, x + 20.0f, y + line * static_cast<f32>(i), size, entries[i]);
		c.text(font_, 0.5f * c.width(), c.bottom() - 30.0f, 22.0f, "Grüezi, café, señor: UTF-8", {Colors::White, TextAlign::Centre, 1.5f});
		c.flush();		// draws it all
	}

	void onShutdown() override
	{
		canvas_.release();
		font_.release();
		scene_.release();
		disc_.release();
		cube_.release();
		lit_.release();
	}

private:
	static constexpr u32 kEntries = 3;

	ShaderProgram lit_;
	Mesh cube_;
	Texture disc_;
	Material material_;
	Scene scene_;
	SceneNode *node_ = nullptr;
	Camera camera_;
	Font font_;
	Canvas canvas_;
	u32 score_ = 0, chosen_ = 0;
	f32 health_ = 1.0f, angle_ = 0.0f;
};

int main(int, const char **)
{
	static Display example;
	return example.run();
}
