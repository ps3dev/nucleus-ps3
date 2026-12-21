// audio_demo — nucleus audio: sounds in memory on libaudiomix's SPU mixer, and music streamed.
//   Four glowing sources circle the camera's start, each humming in 3D (a looped WAV at its
//   own pitch, following its node; muffled with distance). A bell (a VAG, PS-ADPCM) rings
//   from the pillar, sent to the reverb. The music (16 s, looped) streams from a file next to
//   the .self, as 16-bit WAV or as VAG; it fades in and out.
//   The sounds are synthesized at build time (sounds/make_sounds.py, tools/vagconv.py).
//
//   Left stick: move   Right stick: look   L1 / R1: roll   L2 / R2: down / up   L3: boost
//   R3: reset camera   Cross: chime   Square: bell   Circle: music on / off
//   Triangle: music WAV / VAG   Up / Down: music volume   Left: reverb   Right: sources on / off
//   Start: quit
//
//   --test: a scripted run of about 40 s that plays everything, prints the mixer's stats every
//   2 s and quits.

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

#include "bell_vag.h"
#include "chime_wav.h"
#include "hum_wav.h"

SYS_PROCESS_PARAM(1001, 0x100000);

namespace {

using namespace nucleus;

constexpr u32 kSources = 4;
const Color kSourceColors[kSources] = {
	Color(1.0f, 0.4f, 0.25f), Color(0.3f, 1.0f, 0.5f), Color(0.35f, 0.55f, 1.0f), Color(1.0f, 0.85f, 0.3f),
};
const f32 kSourcePitch[kSources] = { 0.75f, 1.0f, 1.25f, 1.5f };
const Vector3 kPillar(0.0f, 1.5f, -8.0f);

// path, relative to the .self's directory (argv[0]), with its separators
void siblingPath(char *out, size_t outSize, const char *argv0, const char *relative)
{
	out[0] = '\0';
	if (!argv0)
		return;
	const char *slash = strrchr(argv0, '/');
	const char *backslash = strrchr(argv0, '\\');
	const char *sep = backslash > slash ? backslash : slash;
	if (!sep)
		return;
	const int dirLength = static_cast<int>(sep - argv0) + 1;
	snprintf(out, outSize, "%.*s", dirLength, argv0);
	for (const char *c = relative; *c && strlen(out) + 1 < outSize; ++c) {
		const size_t n = strlen(out);
		out[n] = *c == '/' ? *sep : *c;
		out[n + 1] = '\0';
	}
}

class AudioDemo : public Application {
public:
	AudioDemo(const char *argv0, bool test) : test_(test)
	{
		siblingPath(musicPath_[0], sizeof(musicPath_[0]), argv0, "build/music.wav");
		siblingPath(musicPath_[1], sizeof(musicPath_[1]), argv0, "build/music.vag");
	}

protected:
	Result onInit() override
	{
		renderer().setClearColor(0.05f, 0.05f, 0.08f);

		Result r = BuiltinShaders::load(lit_, BuiltinShaders::Id::Lit);
		if (ok(r)) r = BuiltinShaders::load(litPoint_, BuiltinShaders::Id::LitPoint);
		if (ok(r)) r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r)) r = Primitives::createPlane(floorMesh_, 80.0f, 80.0f);
		if (ok(r)) r = Primitives::createSphere(sourceMesh_, 0.3f, 16, 12);
		if (ok(r)) r = Primitives::createCylinder(pillarMesh_, 0.5f, 3.0f, 24);
		if (ok(r))
			r = Textures::createChecker(floorTex_, 256, 8, Color(0.3f, 0.3f, 0.34f), Color(0.24f, 0.24f, 0.28f));
		if (ok(r)) r = scene_.init(64, 64);
		if (!ok(r))
			return r;

		// The SPUs as camera_demo has them: 5 for jobs, the mixer on the sixth.
		r = jobs_.init();
		if (ok(r)) r = audio_.init();
		if (ok(r)) r = chime_.load(chime_wav, chime_wav_size);
		if (ok(r)) r = hum_.load(hum_wav, hum_wav_size);
		if (ok(r)) r = bell_.load(bell_vag, bell_vag_size);
		if (!ok(r))
			return r;
		printf("audio: chime %u Hz %u frames, hum %u Hz %u frames, bell %u Hz %u frames (PS-ADPCM %d)\n", chime_.rate(), chime_.frames(), hum_.rate(),
			   hum_.frames(), bell_.rate(), bell_.frames(), bell_.adpcm() ? 1 : 0);
		r = openMusic();
		if (!ok(r))
			return r;

		floorMat_.shader = &lit_;
		floorMat_.lightShader = &litPoint_;
		floorMat_.diffuseMap = &floorTex_;
		floorMat_.uvTransform = Vector4(20.0f, 20.0f, 0.0f, 0.0f);
		floorMat_.specular = Color(0.05f, 0.05f, 0.05f);
		pillarMat_.shader = &lit_;
		pillarMat_.lightShader = &litPoint_;
		pillarMat_.diffuse = Color(0.75f, 0.7f, 0.6f);

		SceneNode *floor = scene_.createNode();
		SceneNode *pillar = scene_.createNode();
		if (!floor || !pillar)
			return Result::ErrOutOfMemory;
		floor->setRenderable(&floorMesh_, &floorMat_);
		pillar->setRenderable(&pillarMesh_, &pillarMat_);
		pillar->setPosition(kPillar);

		Lighting &lighting = scene_.lighting();
		lighting.ambient = Color(0.1f, 0.1f, 0.13f);
		lighting.directional.direction = Vector3(0.3f, -1.0f, -0.4f);
		lighting.directional.intensity = 0.35f;
		for (u32 i = 0; i < kSources; ++i) {
			sources_[i] = scene_.createNode();
			if (!sources_[i])
				return Result::ErrOutOfMemory;
			sourceMat_[i].shader = &unlit_;
			sourceMat_[i].diffuse = kSourceColors[i];
			sources_[i]->setRenderable(&sourceMesh_, &sourceMat_[i]);
			PointLight &p = lighting.points[i];
			p.node = sources_[i];
			p.color = kSourceColors[i];
			p.intensity = 1.5f;
			p.range = 6.0f;
			p.enabled = true;
		}
		placeSources();

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		camera_.lookAt(Point3(0.0f, 1.7f, 6.0f), Point3(0.0f, 1.5f, -8.0f));
		fly_.setHome(camera_.position(), camera_.orientation());
		scene_.updateTransforms();	// the sources' world positions, for their voices
		if (!test_)
			setSources(true);
		return Result::Ok;
	}

	void onShutdown() override
	{
		music_.close();
		audio_.release();	// stops every voice: then the sounds may go
		bell_.release();
		hum_.release();
		chime_.release();
		scene_.release();
		jobs_.release();
		floorTex_.release();
		pillarMesh_.release();
		sourceMesh_.release();
		floorMesh_.release();
		unlit_.release();
		litPoint_.release();
		lit_.release();
	}

	void onUpdate(f32 dt) override
	{
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		if (test_)
			script(dt);
		if (in.pressed(BtnCross))
			playChime();
		if (in.pressed(BtnSquare))
			playBell();
		if (in.pressed(BtnCircle))
			toggleMusic();
		if (in.pressed(BtnTriangle))
			switchMusic();
		if (in.pressed(BtnUp) || in.pressed(BtnDown)) {
			musicVolume_ += in.pressed(BtnUp) ? 0.1f : -0.1f;
			musicVolume_ = musicVolume_ < 0.0f ? 0.0f : musicVolume_ > 1.0f ? 1.0f : musicVolume_;
			audio_.setGroupVolume(AudioGroup::Music, musicVolume_);
		}
		if (in.pressed(BtnLeft))
			setReverb(!reverb_);
		if (in.pressed(BtnRight))
			setSources(!sourcesOn_);

		fly_.update(in, dt, camera_);
		time_ += dt;
		placeSources();
		scene_.updateTransforms();
		audio_.update(camera_);
		music_.update(dt);

		statTime_ += dt;
		if (statTime_ >= 2.0f) {
			statTime_ = 0.0f;
			stats_ = audio_.stats();
			printf("audio: t %.1f s  voices %u  mix %.0f us (max %.0f)  underruns %u  music %s %s\n", time_,
				   stats_.voicesPlaying, stats_.mixUs, stats_.mixMaxUs, stats_.underruns,
				   musicVag_ ? "vag" : "wav", music_.playing() ? "playing" : "stopped");
		}
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);

		DebugText &t = debugText();
		s32 y = 2 * t.lineHeight();
		t.setColor(0.6f, 0.9f, 1.0f);
		y = t.print(0, y, "nucleus audio_demo - SPU-mixed sounds, 3D voices, streamed music");
		t.setColor(1.0f, 1.0f, 1.0f);
		y = t.printf(0, y, "voices %u / 16   mix %.0f us per 5333 us block (max %.0f)   underruns %u",
					 stats_.voicesPlaying, stats_.mixUs, stats_.mixMaxUs, stats_.underruns);
		y = t.printf(0, y, "music: %s, %u Hz %s, %s, volume %.1f", musicVag_ ? "VAG (PS-ADPCM)" : "WAV (16-bit)",
					 music_.rate(), music_.channels() == 2 ? "stereo" : "mono", music_.playing() ? "playing" : "stopped",
					 musicVolume_);
		y = t.printf(0, y, "sources %s   reverb %s", sourcesOn_ ? "on" : "off", reverb_ ? "on" : "off");
		t.setColor(0.7f, 0.7f, 0.7f);
		y = t.print(0, y, "X: chime  SQ: bell  O: music  TRI: WAV / VAG  UP / DOWN: music volume");
		t.print(0, y, "LEFT: reverb  RIGHT: sources  START: quit");
	}

private:
	Result openMusic()
	{
		const Result r = music_.open(audio_, musicPath_[musicVag_ ? 1 : 0]);
		if (ok(r))
			printf("audio: music %s: %u Hz, %u channels\n", musicVag_ ? "vag" : "wav", music_.rate(), music_.channels());
		return r;
	}

	void placeSources()
	{
		for (u32 i = 0; i < kSources; ++i) {
			const f32 a = time_ * (0.25f + 0.05f * static_cast<f32>(i)) + static_cast<f32>(i) * (kPi / 2.0f);
			const f32 radius = 4.0f + 3.0f * static_cast<f32>(i);
			sources_[i]->setPosition(Vector3(radius * cosf(a), 1.0f + 0.5f * static_cast<f32>(i), 6.0f + radius * sinf(a)));
		}
	}

	void setSources(bool on)
	{
		sourcesOn_ = on;
		for (u32 i = 0; i < kSources; ++i) {
			if (!on) {
				audio_.stop(hums_[i]);
				hums_[i] = Voice();
				continue;
			}
			PlayParams p;
			p.loop = true;
			p.positional = true;
			p.node = sources_[i];
			p.pitch = kSourcePitch[i];
			p.volume = 0.6f;
			p.nearDistance = 1.5f;
			p.farDistance = 40.0f;
			p.farCutoff = 1500;
			p.priority = 100;
			hums_[i] = audio_.play(hum_, p);
		}
	}

	void playChime()
	{
		PlayParams p;
		p.group = AudioGroup::Interface;
		p.volume = 0.8f;
		p.priority = 200;
		audio_.play(chime_, p);
	}

	void playBell()
	{
		PlayParams p;
		p.positional = true;
		p.position = kPillar + Vector3(0.0f, 1.5f, 0.0f);
		p.nearDistance = 3.0f;
		p.farDistance = 60.0f;
		p.reverb = 0.5f;
		p.priority = 150;
		audio_.play(bell_, p);
	}

	void toggleMusic()
	{
		if (music_.playing())
			music_.stop(1.5f);
		else
			music_.play(1.5f);
	}

	void switchMusic()
	{
		const bool wasPlaying = music_.playing();
		music_.close();
		musicVag_ = !musicVag_;
		if (ok(openMusic()) && wasPlaying)
			music_.play(0.3f);
	}

	void setReverb(bool on)
	{
		reverb_ = on;
		audio_.setReverb(on ? 0.6f : 0.0f, 0.7f, 0.4f);
	}

	// --test: a fixed sequence by time.
	void script(f32 dt)
	{
		const f32 before = scriptTime_;
		scriptTime_ += dt;
		auto at = [&](f32 t) { return before < t && scriptTime_ >= t; };
		if (at(0.5f)) { printf("audio test: chime\n"); playChime(); }
		if (at(1.5f)) { printf("audio test: sources on\n"); setSources(true); }
		if (at(4.0f)) { printf("audio test: bell, reverb on\n"); setReverb(true); playBell(); }
		if (at(7.0f)) { printf("audio test: music WAV, fading in\n"); music_.play(1.5f); }
		if (at(16.0f)) { printf("audio test: music to VAG\n"); switchMusic(); }
		if (at(22.0f)) { printf("audio test: music volume 0.4\n"); musicVolume_ = 0.4f; audio_.setGroupVolume(AudioGroup::Music, 0.4f); }
		if (at(24.0f)) {
			printf("audio test: 20 chimes at once (voices taken by priority)\n");
			for (u32 i = 0; i < 20; ++i)
				playChime();
		}
		if (at(27.0f)) { printf("audio test: sources off, bell\n"); setSources(false); playBell(); }
		if (at(30.0f)) { printf("audio test: music fading out\n"); music_.stop(2.0f); }
		if (at(34.0f)) {
			printf("audio test: hum on, then stopSound and release while it plays\n");
			setSources(true);
		}
		if (at(36.0f)) {
			audio_.stopSound(hum_);
			const bool stillPlaying = audio_.playing(hums_[0]);
			hum_.release();
			printf("audio test: stopSound %s\n", stillPlaying ? "FAIL (voice still playing)" : "ok");
			const Result r = hum_.load(hum_wav, hum_wav_size);
			printf("audio test: hum reloaded: %s\n", resultString(r));
		}
		if (at(39.0f)) {
			stats_ = audio_.stats();
			printf("audio test: done, underruns %u, music %s\n", stats_.underruns, music_.playing() ? "playing" : "stopped");
			quit();
		}
	}

	bool test_;
	char musicPath_[2][512];

	ShaderProgram lit_;
	ShaderProgram litPoint_;
	ShaderProgram unlit_;
	Mesh floorMesh_;
	Mesh sourceMesh_;
	Mesh pillarMesh_;
	Texture floorTex_;
	Material floorMat_;
	Material pillarMat_;
	Material sourceMat_[kSources];

	SpuJobs jobs_;	// before audio_: destroyed after it
	Audio audio_;
	Sound chime_;
	Sound hum_;
	Sound bell_;
	Music music_;
	Voice hums_[kSources];

	Scene scene_;
	SceneNode *sources_[kSources] = {};
	Camera camera_;
	FlyCameraController fly_;
	AudioStats stats_;
	f32 time_ = 0.0f;
	f32 statTime_ = 0.0f;
	f32 scriptTime_ = 0.0f;
	f32 musicVolume_ = 1.0f;
	bool musicVag_ = false;
	bool sourcesOn_ = false;
	bool reverb_ = false;
};

} // namespace

int main(int argc, const char **argv)
{
	bool test = false;
	for (int i = 1; i < argc; ++i)
		if (strcmp(argv[i], "--test") == 0)
			test = true;
	AudioDemo demo(argc > 0 ? argv[0] : nullptr, test);
	return demo.run();
}
