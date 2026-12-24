// audio: a sound that moves around the listener, effects, and music from a file.
// The sounds are made in code here; Sound::loadFile() reads WAV and VAG files. Music streams a long
// file, so only a little of it is in memory: give the program its path as an argument.
//
// Cross: a beep   Square: a high beep with reverb   Circle: pause the humming
// Triangle: music on / off   Start: quit

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

SYS_PROCESS_PARAM(1001, 0x100000);

using namespace nucleus;

class AudioExample : public Application {
public:
	explicit AudioExample(const char *musicPath) : musicPath_(musicPath) {}

protected:
	Result onInit() override
	{
		renderer().setClearColor(0.05f, 0.05f, 0.08f);
		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = Primitives::createSphere(sphere_);
		if (ok(r)) r = scene_.init(8, 8);
		if (ok(r)) r = audio_.init();
		if (ok(r)) r = createTone(beep_, 660.0f, 0.4f, true);
		if (ok(r)) r = createTone(hum_, 110.0f, 1.0f, false);
		if (!ok(r))
			return r;
		audio_.setReverb(0.6f);	// for the sounds that ask for it

		material_.shader = &lit_;
		material_.diffuse = Color(0.3f, 0.9f, 0.5f);
		source_ = scene_.createNode();
		if (!source_)
			return Result::ErrOutOfMemory;
		source_->setRenderable(&sphere_, &material_);

		// A looping sound that follows the node: louder and in the speaker nearer to it.
		PlayParams params;
		params.loop = true;
		params.positional = true;
		params.node = source_;
		params.nearDistance = 1.5f;	// full volume up to here
		params.volume = 0.6f;
		humming_ = audio_.play(hum_, params);

		if (musicPath_) {
			r = music_.open(audio_, musicPath_);
			if (ok(r)) r = music_.play(2.0f);	// fades in
			if (!ok(r))
				printf("music %s: %s\n", musicPath_, resultString(r));	// goes on without it
		}

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 100.0f);
		camera_.lookAt(Point3(0.0f, 1.0f, 6.0f), Point3(0.0f));
		return Result::Ok;
	}

	void onUpdate(f32 dt) override
	{
		if (input().pressed(BtnStart))
			quit();
		if (input().pressed(BtnCross))
			audio_.play(beep_);
		if (input().pressed(BtnSquare)) {
			PlayParams params;
			params.pitch = 1.5f;
			params.reverb = 0.8f;
			audio_.play(beep_, params);
		}
		if (input().pressed(BtnCircle)) {
			paused_ = !paused_;
			audio_.pause(humming_, paused_);
		}
		if (input().pressed(BtnTriangle) && music_.isOpen()) {
			if (music_.playing())
				music_.stop(1.0f);	// fades out
			else
				music_.play(1.0f);
		}

		time_ += dt;
		source_->setPosition(Vector3(cosf(time_) * 5.0f, 0.0f, sinf(time_) * 5.0f));
		scene_.updateTransforms();	// so that the voice follows this frame's place
		audio_.update(camera_);		// the camera listens
		music_.update(dt);
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);
		debugText().printf(0, 2 * debugText().lineHeight(), "X: beep  SQ: with reverb  O: humming %s  TRI: music %s",
						   paused_ ? "paused" : "on", !music_.isOpen() ? "(no file given)" : music_.playing() ? "on" : "off");
	}

	void onShutdown() override
	{
		music_.close();
		audio_.release();	// stops the voices: then the sounds may go
		hum_.release();
		beep_.release();
		scene_.release();
		sphere_.release();
		lit_.release();
	}

private:
	// A sine wave of whole periods, so it loops without a click; fading: dies away.
	static Result createTone(Sound &sound, f32 hz, f32 seconds, bool fading)
	{
		constexpr u32 kRate = 48000;
		const u32 frames = static_cast<u32>(seconds * kRate);
		s16 *samples = static_cast<s16 *>(malloc(frames * sizeof(s16)));
		if (!samples)
			return Result::ErrOutOfMemory;
		for (u32 i = 0; i < frames; ++i) {
			const f32 t = static_cast<f32>(i) / kRate;
			const f32 volume = fading ? expf(-8.0f * t) : 1.0f;
			samples[i] = static_cast<s16>(12000.0f * volume * sinf(2.0f * kPi * fmodf(hz * t, 1.0f)));
		}
		const Result r = sound.loadPcm16(samples, frames, 1, kRate);	// copied
		free(samples);
		return r;
	}

	const char *musicPath_;
	Audio audio_;
	Sound beep_, hum_;
	Music music_;
	Voice humming_;
	bool paused_ = false;

	ShaderProgram lit_;
	Mesh sphere_;
	Material material_;
	Scene scene_;
	SceneNode *source_ = nullptr;
	Camera camera_;
	f32 time_ = 0.0f;
};

int main(int argc, const char **argv)
{
	static AudioExample example(argc > 1 ? argv[1] : nullptr);
	return example.run();
}
