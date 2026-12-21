#ifndef NUCLEUS_AUDIO_HPP
#define NUCLEUS_AUDIO_HPP

#include <ppu-types.h>

#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

class Camera;
class SceneNode;

// Audio: sounds in memory, played on the 16 voices of PSL1GHT's libaudiomix, which mixes them
// on an SPU (one short job per 5.3 ms block of the audio port), and music streamed from a file.
// Programs link -laudiomix and -laudio (after -lnucleus, before -lspumarsjq -lspumars).

// A sound in main memory: 16-bit PCM (from WAV, or given), or PS-ADPCM (from VAG, a quarter of
// the size). The mixer reads it while it plays: stop it (Audio::stopSound) before release().
class Sound {
public:
	Sound() = default;
	~Sound() { release(); }
	Sound(const Sound &) = delete;
	Sound &operator=(const Sound &) = delete;

	// A WAV file (PCM 8 or 16 bit, mono or stereo, any rate up to 144 kHz; its first "smpl"
	// loop) or a VAG file (mono or stereo PS-ADPCM; looped where its flags say), copied.
	Result load(const void *data, u32 size);
	Result loadFile(const char *path);
	// 16-bit samples as the PPU keeps them (big-endian), interleaved L, R for stereo; copied.
	Result loadPcm16(const s16 *samples, u32 frames, u32 channels, u32 rate);
	void release();
	bool ready() const { return data_ != nullptr; }

	u32 rate() const { return rate_; }
	u32 channels() const { return channels_; }
	u32 frames() const { return frames_; }
	f32 duration() const { return rate_ ? static_cast<f32>(frames_) / static_cast<f32>(rate_) : 0.0f; }
	bool adpcm() const { return format_ >= 4; }
	// The part PlayParams::loop repeats: frames loopStart() to loopEnd() - 1; the whole sound
	// unless the file or setLoop() says otherwise. PS-ADPCM loops start and end at multiples of 28.
	u32 loopStart() const { return loopStart_; }
	u32 loopEnd() const { return loopEnd_; }
	Result setLoop(u32 start, u32 end);

private:
	friend class Audio;
	Result loadWav(const u8 *data, u32 size);
	Result loadVag(const void *data, u32 size);

	void *data_ = nullptr;
	u32 size_ = 0;		// bytes
	u32 format_ = 0;	// AUDIOMIX_FMT_*
	u32 rate_ = 0;
	u32 channels_ = 0;
	u32 frames_ = 0;
	u32 loopStart_ = 0;
	u32 loopEnd_ = 0;
};

// The 4 groups of voices, each with a volume (Audio::setGroupVolume).
enum class AudioGroup : u8 { Effects = 0, Music, Speech, Interface };

// A playing sound, as Audio::play gave it. It goes stale when its sound ends or is stopped, or
// its voice is taken for another: calls with a stale Voice do nothing.
struct Voice {
	u32 id = 0;
	bool valid() const { return id != 0; }
};

struct PlayParams {
	f32 volume = 1.0f;			// 0 to 1
	f32 pan = 0.0f;				// -1 left to 1 right (not for positional sounds)
	f32 pitch = 1.0f;			// playback rate, 1 = the sound's own
	AudioGroup group = AudioGroup::Effects;
	bool loop = false;			// repeat the sound's loop until stopped
	u8 priority = 128;			// with every voice busy, a sound takes the voice of the lowest
								// priority below or equal to its own (the oldest of them)
	u32 delayMs = 0;			// silence before it starts
	f32 reverb = 0.0f;			// send to the reverb, 0 to 1 (Audio::setReverb)

	// In 3D: at position (world space), or following node (its world position, updated by
	// Audio::update); full volume within nearDistance, falling as nearDistance / distance, held
	// from farDistance on. farCutoff > 0 (Hz) muffles it through a low-pass towards far.
	bool positional = false;
	Vector3 position = Vector3(0.0f);
	const SceneNode *node = nullptr;	// not owned: stop the voice before the node goes
	f32 nearDistance = 1.0f;
	f32 farDistance = 100.0f;
	u32 farCutoff = 0;
};

enum class Speakers : u8 { Stereo, Surround51, Surround71 };

struct AudioConfig {
	Speakers speakers = Speakers::Stereo;	// 5.1 and 7.1: the system folds them down to its output
	f32 masterVolume = 1.0f;
	bool linearInterpolation = false;		// cheaper resampling than cubic
};

struct AudioStats {
	u32 voicesPlaying = 0;	// of 16, the music's included
	u32 underruns = 0;		// blocks the audio port played before they were mixed, since init
	f32 mixUs = 0.0f;		// the mix job's SPU time per 5333 us block: average and longest
	f32 mixMaxUs = 0.0f;	// since the last stats() call
};

// The mixer. One per program (libaudiomix is one), on the game thread.
class Audio {
public:
	static constexpr u32 kVoices = 16;

	Audio() = default;
	~Audio() { release(); }
	Audio(const Audio &) = delete;
	Audio &operator=(const Audio &) = delete;

	// Starts the mixer in a MARS context of its own on one SPU: with SpuJobs on 5, the sixth.
	// (Not in the job queue's context: its jobs hold the SPUs, DeferredSpu's light jobs while
	// they wait for the GPU too, and the mix job, due every 5.3 ms, would miss its turn.)
	Result init(const AudioConfig &config = AudioConfig());
	void release();
	bool ready() const { return ready_; }

	// Plays sound on a free voice, or on one taken from a sound of lower or equal priority;
	// an invalid Voice when every voice plays something more important.
	Voice play(const Sound &sound, const PlayParams &params = PlayParams());
	void stop(Voice voice);		// fades out over 5 ms
	void pause(Voice voice, bool paused);
	void setVolume(Voice voice, f32 volume);
	void setPan(Voice voice, f32 pan);
	void setPitch(Voice voice, f32 pitch);
	void setPosition(Voice voice, const Vector3 &position);	// world space, positional voices
	bool playing(Voice voice) const;	// as of the last update()

	void stopAll();
	// Stops the voices that play sound and waits until the mixer no longer reads it (up to
	// about 16 ms): then it may be released.
	void stopSound(const Sound &sound);

	void setGroupVolume(AudioGroup group, f32 volume);
	void setMasterVolume(f32 volume);
	// level 0 (off) to 1; room 0 to 1: rings for 0.3 to 8 s; damping 0 to 1: how fast its highs
	// die away. Allocates 128 KB on first use.
	void setReverb(f32 level, f32 room = 0.5f, f32 damping = 0.5f);

	// Once a frame: the camera is the listener; moves the voices that follow nodes, frees the
	// voices whose sounds ended. Positional voices are placed by the camera's view, so they
	// keep their place on screen when it looks up or down.
	void update(const Camera &camera);
	// Without a camera: the listener at the origin, facing -z.
	void update();

	AudioStats stats();

private:
	friend class Music;
	struct Slot {
		const Sound *sound = nullptr;	// null: free (or the music's)
		u32 generation = 0;
		u32 started = 0;		// play() counter, for the oldest
		u8 priority = 0;
		bool music = false;		// reserved by a Music
		bool positional = false;
		bool paused = false;
		const SceneNode *node = nullptr;
		Vector3 position = Vector3(0.0f);
		f32 volume = 1.0f;
		f32 pan = 0.0f;
		u32 rate = 0;
	};
	s32 slotOf(Voice voice) const;
	void applyVolume(u32 index);
	void place(u32 index);
	s32 reserveVoice();		// for a Music, -1 when none is free
	void freeVoice(s32 index);
	void waitBlocks(u32 blocks);

	Slot slots_[kVoices];
	Matrix4 listener_ = Matrix4::identity();	// world -> listener (a camera's view)
	u32 counter_ = 0;
	bool ready_ = false;
};

struct MusicOptions {
	bool loop = true;			// from the end back to the file's loop start (or its start)
	u32 chunkBytes = 64 * 1024;	// each of the stream's buffers in main memory
	u32 chunks = 4;				// 3 to 8; 4 of 64 KB: 1.4 s of 16-bit stereo at 48 kHz
};

// Music (or any long sound) streamed from a WAV (16-bit PCM) or VAG file on a voice of its own,
// in the Music group: a thread of its own reads the file into a ring of buffers, the mixer plays
// them one after the other without a gap.
class Music {
public:
	Music() = default;
	~Music() { close(); }
	Music(const Music &) = delete;
	Music &operator=(const Music &) = delete;

	// Opens the file and reserves a voice; nothing plays until play().
	Result open(Audio &audio, const char *path, const MusicOptions &options = MusicOptions());
	void close();
	bool isOpen() const { return audio_ != nullptr; }

	// Plays from the start, fading in over fadeIn seconds; stop() fades out, then stops.
	Result play(f32 fadeIn = 0.0f);
	void stop(f32 fadeOut = 0.0f);
	void pause(bool paused);
	void setVolume(f32 volume);
	bool playing() const { return state_ != State::Stopped; }

	// Once a frame: the fades, and a restart if the file could not keep up.
	void update(f32 dt);

	u32 rate() const { return rate_; }
	u32 channels() const { return channels_; }

private:
	enum class State : u8 { Stopped, Playing, FadingOut };
	struct Stream;
	static void readerMain(void *arg);
	static void voiceCallback(s32 voice);
	Result start();
	void halt();
	void applyVolume();

	Audio *audio_ = nullptr;
	Stream *stream_ = nullptr;
	s32 voice_ = -1;
	u32 rate_ = 0;
	u32 channels_ = 0;
	State state_ = State::Stopped;
	f32 volume_ = 1.0f;
	f32 fade_ = 1.0f;		// 0 to 1, times volume_
	f32 fadeRate_ = 0.0f;	// per second, + in, - out
	bool paused_ = false;
};

} // namespace nucleus

#endif
