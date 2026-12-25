// The animations' tests, on the PC: the poses a Model gives, and what AnimationPlayer makes of them:
// fades, mixes and the moments it reports.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <initializer_list>

#include <nucleus/animation.hpp>
#include <nucleus/model.hpp>
#include <nucleus/scene.hpp>

using namespace nucleus;

namespace nucleus {
Model::~Model() {}	// it owns nothing here
} // namespace nucleus

static int gFailed;
#define CHECK(c) do { if (!(c)) { printf("  %s:%d: %s\n", __FILE__, __LINE__, #c); ++gFailed; } } while (0)
static bool near(f32 a, f32 b, f32 by = 1e-4f) { return fabsf(a - b) <= by; }

// Two nodes: 0 moves and turns, 1 is scaled. The animations:
enum { kSlide, kFar, kShort, kStep, kStill, kAnimations };
constexpr f32 kDuration[kAnimations] = { 2.0f, 1.0f, 0.5f, 1.0f, 0.0f };
static f32 gKeys[128];

struct Rig {
	Model model;
	Model::Animation animations[kAnimations];
	Model::Channel channels[8];
	u32 channelCount = 0, keys = 0;
	SceneNode node[2];
	SceneNode *nodes[3] = { &node[0], &node[1], nullptr };
	AnimationPlayer player;

	void channel(u32 n, u8 path, u8 interpolation, std::initializer_list<f32> times, std::initializer_list<f32> values)
	{
		Model::Channel &c = channels[channelCount++];
		c = { n, path, interpolation, static_cast<u32>(times.size()), gKeys + keys, gKeys + keys + times.size() };
		for (const f32 v : times)
			gKeys[keys++] = v;
		for (const f32 v : values)
			gKeys[keys++] = v;
	}

	Rig()
	{
		const f32 h = sqrtf(0.5f);
		for (u32 i = 0; i < kAnimations; ++i) {
			snprintf(animations[i].name, sizeof animations[i].name, "A%u", i);
			animations[i].duration = kDuration[i];
			animations[i].firstChannel = channelCount;
			switch (i) {
			case kSlide:	// x 0 .. 2 in two seconds, a quarter turn about y, twice the size
				channel(0, Model::kPathTranslation, 0, { 0, 2 }, { 0, 0, 0, 2, 0, 0 });
				channel(0, Model::kPathRotation, 0, { 0, 2 }, { 0, 0, 0, 1, 0, h, 0, h });
				channel(1, Model::kPathScale, 0, { 0, 1, 2 }, { 1, 1, 1, 2, 2, 2, 1, 1, 1 });
				break;
			case kFar:		// x 10 .. 14 in one second; the same turn throughout, as the other quaternion
				channel(0, Model::kPathTranslation, 0, { 0, 1 }, { 10, 0, 0, 14, 0, 0 });
				channel(0, Model::kPathRotation, 0, { 0 }, { 0, -h, 0, -h });
				break;
			case kShort:	// y 0 .. 1 in half a second
				channel(0, Model::kPathTranslation, 0, { 0, 0.5f }, { 0, 0, 0, 0, 1, 0 });
				break;
			case kStep:
				channel(0, Model::kPathTranslation, Model::kInterpolationStep, { 0, 0.5f, 1 }, { 1, 0, 0, 2, 0, 0, 3, 0, 0 });
				break;
			case kStill:
				channel(0, Model::kPathTranslation, 0, { 0 }, { 5, 0, 0 });
				break;
			}
			animations[i].channelCount = channelCount - animations[i].firstChannel;
		}
		model.animations_ = animations;
		model.animationCount_ = kAnimations;
		model.channels_ = channels;
		model.channelCount_ = channelCount;
		player.bind(&model, nodes);
	}
	f32 x() const { return node[0].position().getX(); }
	f32 y() const { return node[0].position().getY(); }
	f32 turn() const { return 2.0f * atan2f(fabsf(node[0].rotation().getY()), fabsf(node[0].rotation().getW())); }
};

static void poses()
{
	Rig r;
	r.model.applyAnimation(kSlide, 1.0f, r.nodes);
	CHECK(near(r.x(), 1) && near(r.turn(), 0.25f * 3.14159265f, 1e-3f) && near(r.node[1].scale().getX(), 2));
	r.model.applyAnimation(kSlide, 1.5f, r.nodes);
	CHECK(near(r.node[1].scale().getX(), 1.5f));
	r.model.applyAnimation(kSlide, -1.0f, r.nodes);
	CHECK(near(r.x(), 0));
	r.model.applyAnimation(kSlide, 9.0f, r.nodes);
	CHECK(near(r.x(), 2));
	r.model.applyAnimation(kStep, 0.49f, r.nodes);
	CHECK(near(r.x(), 1));
	r.model.applyAnimation(kStep, 0.5f, r.nodes);
	CHECK(near(r.x(), 2));
	r.model.applyAnimation(kStep, 1.0f, r.nodes);
	CHECK(near(r.x(), 3));
	// Shares.
	r.model.blendAnimation(kStep, 1.0f, 0.0f, r.nodes);
	r.model.blendAnimation(kFar, 0.0f, 0.25f, r.nodes);
	CHECK(near(r.x(), 3 + 0.25f * 7));
	r.model.applyAnimation(kSlide, 0.0f, r.nodes);
	r.model.blendAnimation(kFar, 0.0f, 0.5f, r.nodes);	// the shorter way: an eighth of a turn, not three
	CHECK(near(r.turn(), 0.25f * 3.14159265f, 1e-3f));
	// Nodes the caller left out, animations there are not.
	r.nodes[0] = nullptr;
	r.model.applyAnimation(kSlide, 1.0f, r.nodes);
	CHECK(near(r.node[1].scale().getX(), 2));
	r.nodes[0] = &r.node[0];
	const unsigned before = r.node[0].changes;
	r.model.applyAnimation(kAnimations, 0.0f, r.nodes);
	r.model.applyAnimation(kSlide, 0.0f, nullptr);
	CHECK(r.node[0].changes == before);
}

static void playing()
{
	Rig r;
	AnimationPlayer &p = r.player;
	CHECK(p.animation() == -1 && !p.playing() && p.time() == 0 && p.duration() == 0 && !p.passed(0));
	p.update(1);
	p.setTime(1);
	p.stop();
	p.play(kAnimations);
	p.playMix(kSlide, kAnimations);
	CHECK(p.animation() == -1 && r.node[0].changes == 0);
	p.play(kSlide);
	CHECK(p.playing() && p.animation() == kSlide && near(p.duration(), 2));
	p.update(0.5f);
	CHECK(near(r.x(), 0.5f) && near(p.time(), 0.5f) && near(p.phase(), 0.25f));
	p.setSpeed(2);
	p.update(1);	// 2.5 of 2 seconds: round
	CHECK(near(r.x(), 0.5f) && p.playing());
	p.setPaused(true);
	p.update(1);
	CHECK(near(r.x(), 0.5f) && !p.passed(0.25f));
	p.setPaused(false);
	p.setSpeed(-3);
	CHECK(p.speed() == 0);
	p.setSpeed(1);
	p.setTime(1.5f);
	CHECK(near(r.x(), 1.5f));
	p.update(7);	// more than three times round
	CHECK(near(r.x(), 0.5f, 1e-3f));
	// Once: ends on its last pose, and then leaves the nodes alone.
	p.play(kShort, false);
	p.update(0.4f);
	CHECK(p.playing() && near(r.y(), 0.8f));
	p.update(0.4f);
	CHECK(!p.playing() && near(r.y(), 1) && near(p.time(), 0.5f) && p.passed(1) && p.passed(0.9f) && !p.passed(0.7f));
	const unsigned before = r.node[0].changes;
	p.update(0.4f);
	CHECK(r.node[0].changes == before && !p.passed(1));
	// One without a length.
	p.play(kStill);
	p.update(0.1f);
	CHECK(near(r.x(), 5) && !p.playing());
	p.play(kSlide);
	p.update(0.25f);
	p.stop();
	p.update(1);
	CHECK(!p.playing() && near(r.x(), 0.25f) && !p.passed(0.5f));
}

static void fades()
{
	Rig r;
	AnimationPlayer &p = r.player;
	p.play(kSlide, true, 0.5f);	// nothing to fade from: at once
	CHECK(!p.fading() && near(r.x(), 0));
	p.update(1);
	p.play(kFar, true, 0.5f);
	CHECK(p.fading() && near(r.x(), 1));	// no jump
	p.update(0.25f);	// half way, both go on: 1.25 and 11
	CHECK(near(r.x(), 0.5f * (1.25f + 11)));
	p.update(0.25f);
	CHECK(!p.fading() && near(r.x(), 12));
	// Interrupted fades, one into the next: small steps give small changes.
	f32 last = r.x(), largest = 0;
	const u32 order[] = { kSlide, kFar, kShort, kSlide };
	for (u32 i = 0; i < 400; ++i) {
		if (i % 20 == 0 && i < 80)
			p.play(order[i / 20], true, 0.4f);
		p.update(0.005f);
		if (fabsf(r.x() - last) > largest)
			largest = fabsf(r.x() - last);
		last = r.x();
	}
	CHECK(largest < 0.35f && !p.fading() && p.animation() == kSlide);
	// More than there is room for.
	for (u32 i = 0; i < 20; ++i) {
		p.play(i % 3, true, 0.4f);
		p.update(0.01f);
	}
	CHECK(p.fading() && p.animation() == 19 % 3);
	p.update(0.4f);
	CHECK(!p.fading() && near(r.x(), 10 + 4 * 0.41f, 1e-3f));
	// A fade longer than the animation goes on after its end.
	p.play(kShort, false, 1.0f);
	p.update(0.6f);
	CHECK(!p.playing() && p.fading() && near(r.y(), 0.6f));
	p.update(0.5f);
	CHECK(!p.fading() && near(r.y(), 1) && near(r.x(), 0));
	// Stopped half way: the pose stays; paused: the fade waits.
	p.play(kSlide, true);
	p.play(kFar, true, 1.0f);
	p.setPaused(true);
	p.update(0.5f);
	CHECK(near(r.x(), 0));
	p.setPaused(false);
	p.update(0.5f);
	const f32 held = r.x();
	p.stop();
	p.update(0.5f);
	CHECK(near(r.x(), held) && near(held, 0.5f * (0.5f + 12)) && !p.fading());
	// The one fading out keeps its rate.
	p.play(kSlide, true);
	p.setSpeed(2);
	p.update(0.25f);
	p.play(kFar, true, 1.0f);
	p.setSpeed(1);
	p.update(0.25f);
	CHECK(near(r.x(), 0.75f * 1.0f + 0.25f * 11));
}

static void mixes()
{
	Rig r;
	AnimationPlayer &p = r.player;
	p.setMix(7);
	CHECK(p.mix() == 1);
	p.setMix(0.25f);
	p.playMix(kSlide, kFar);
	CHECK(near(p.duration(), 1.75f) && near(r.x(), 2.5f));
	p.update(0.875f);	// half way round, in both
	CHECK(near(p.phase(), 0.5f) && near(r.x(), 0.75f * 1 + 0.25f * 12));
	p.setMix(1);
	p.update(0);		// the phase stays
	CHECK(near(p.phase(), 0.5f) && near(r.x(), 12) && near(p.duration(), 1));
	p.setMix(0);
	p.update(0);
	CHECK(near(r.x(), 1));
	// A mix that takes over: every part has its share.
	p.play(kShort);
	p.setMix(0.25f);
	p.playMix(kSlide, kFar, 1.0f);
	p.update(0.4f);
	const f32 phase = 0.4f / 1.75f;
	CHECK(near(r.x(), 0.4f * (0.75f * 2 * phase + 0.25f * (10 + 4 * phase))) && near(r.y(), 0.6f * 0.8f));
	// Fading out it keeps its shares.
	p.play(kStill, true, 1.0f);
	p.setMix(1);
	p.update(0.0f);
	CHECK(near(r.y(), 0.6f * 0.8f));
	p.update(0.0f);
	CHECK(near(r.x(), 0.4f * (0.75f * 2 * phase + 0.25f * (10 + 4 * phase))));
}

static void moments()
{
	Rig r;
	AnimationPlayer &p = r.player;
	p.play(kFar);
	p.update(0.0f);
	CHECK(p.passed(0) && !p.passed(0.5f));	// the start, once
	p.update(0.1f);
	CHECK(!p.passed(0) && p.passed(0.1f) && p.passed(0.05f));
	p.update(0.1f);
	CHECK(!p.passed(0.1f));
	// Whatever the step, each moment comes once a round.
	for (const f32 dt : { 0.013f, 0.0625f, 0.31f, 0.77f }) {
		p.play(kFar);
		u32 starts = 0, halves = 0, updates = static_cast<u32>(20.0f / dt);
		for (u32 i = 0; i < updates; ++i) {
			p.update(dt);
			starts += p.passed(0) || p.passed(1);
			halves += p.passed(0.5f);
		}
		const f32 rounds = static_cast<f32>(updates) * dt;
		CHECK(fabsf(static_cast<f32>(starts) - 1 - floorf(rounds)) < 1.5f && fabsf(static_cast<f32>(halves) - rounds) < 1.5f);
	}
	p.play(kFar);
	p.update(3.2f);		// several rounds at once
	CHECK(p.passed(0) && p.passed(0.5f) && p.passed(0.9f));
	p.setTime(0.7f);
	CHECK(!p.passed(0.7f) && !p.passed(0.5f));
	p.update(0.1f);
	CHECK(p.passed(0.75f) && !p.passed(0));
}

int main()
{
	poses();
	playing();
	fades();
	mixes();
	moments();
	printf("test_animation: %s\n", gFailed ? "FAILED" : "all passed");
	return gFailed != 0;
}
