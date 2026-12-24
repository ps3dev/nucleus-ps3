/*! \file nucleus/audio.hpp
\brief Sounds and music.

Sounds in memory are played on the 16 voices of PSL1GHT's libaudiomix, which mixes them on an SPU
(one short job per 5.3 ms block of the audio port), and music is streamed from a file.

\note Programs link <tt>-laudiomix</tt> and <tt>-laudio</tt> (after <tt>-lnucleus</tt>, before
<tt>-lspumarsjq -lspumars</tt>).
*/

#ifndef NUCLEUS_AUDIO_HPP
#define NUCLEUS_AUDIO_HPP

#include <ppu-types.h>

#include <nucleus/math.hpp>
#include <nucleus/result.hpp>

namespace nucleus {

class Camera;
class SceneNode;

/*! \brief A sound in main memory: 16-bit PCM (from WAV, or given), or PS-ADPCM (from VAG, a quarter
of the size).

The mixer reads it while it plays: stop it (Audio::stopSound) before release().
*/
class Sound {
public:
	/*! \brief Creates an empty object. */
	Sound() = default;
	/*! \brief Frees the memory, as release(). */
	~Sound() { release(); }
	Sound(const Sound &) = delete;				/*!< \brief Not copyable. */
	Sound &operator=(const Sound &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Takes a sound file's contents, which are copied.

	\param data A WAV file (PCM 8 or 16 bit, mono or stereo, any rate up to 144 kHz; its first
	"smpl" loop) or a VAG file (mono or stereo PS-ADPCM; looped where its flags say).
	\param size Its size in bytes.
	\return Result::Ok, ErrInvalidArgument, ErrInvalidData or ErrOutOfMemory.
	*/
	Result load(const void *data, u32 size);

	/*! \brief Reads a WAV or VAG file, as load().

	\param path The file.
	\return As load(), or ErrFileRead.
	*/
	Result loadFile(const char *path);

	/*! \brief Takes 16-bit samples as the PPU keeps them (big-endian), which are copied.

	\param samples The samples, interleaved L, R for stereo.
	\param frames Samples per channel.
	\param channels 1 or 2.
	\param rate Frames per second.
	\return Result::Ok, ErrInvalidArgument or ErrOutOfMemory.
	*/
	Result loadPcm16(const s16 *samples, u32 frames, u32 channels, u32 rate);

	/*! \brief Frees the memory. No voice may play it any more (Audio::stopSound). */
	void release();
	/*! \brief Returns whether it holds a sound. */
	bool ready() const { return data_ != nullptr; }

	/*! \brief Returns the frames per second. */
	u32 rate() const { return rate_; }
	/*! \brief Returns the channels: 1 or 2. */
	u32 channels() const { return channels_; }
	/*! \brief Returns the length in frames (samples per channel). */
	u32 frames() const { return frames_; }
	/*! \brief Returns the length in seconds. */
	f32 duration() const { return rate_ ? static_cast<f32>(frames_) / static_cast<f32>(rate_) : 0.0f; }
	/*! \brief Returns whether it is PS-ADPCM. */
	bool adpcm() const { return format_ >= 4; }

	/*! \brief Returns the first frame PlayParams::loop repeats: 0 unless the file or setLoop() says
	otherwise.
	*/
	u32 loopStart() const { return loopStart_; }

	/*! \brief Returns the frame after the last one PlayParams::loop repeats: frames() unless the
	file or setLoop() says otherwise.
	*/
	u32 loopEnd() const { return loopEnd_; }

	/*! \brief Sets the part PlayParams::loop repeats: frames start to end - 1.

	PS-ADPCM loops start and end at multiples of 28.

	\param start The first frame.
	\param end The frame after the last one.
	\return Result::Ok or ErrInvalidArgument.
	*/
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

/*! \brief The 4 groups of voices, each with a volume (Audio::setGroupVolume). */
enum class AudioGroup : u8 {
	Effects = 0,	/*!< \brief Sound effects. */
	Music,			/*!< \brief Music; Music plays here. */
	Speech,			/*!< \brief Speech. */
	Interface		/*!< \brief The user interface's sounds. */
};

/*! \brief A playing sound, as Audio::play gave it.

It goes stale when its sound ends or is stopped, or its voice is taken for another: calls with a
stale Voice do nothing.
*/
struct Voice {
	u32 id = 0;	/*!< \brief Identifies the voice and the sound on it; 0: none. */

	/*! \brief Returns whether it names a sound that was started (it may have ended since:
	Audio::playing).
	*/
	bool valid() const { return id != 0; }
};

/*! \brief How Audio::play plays a sound. */
struct PlayParams {
	f32 volume = 1.0f;						/*!< \brief 0 to 1. */
	f32 pan = 0.0f;							/*!< \brief -1 left to 1 right (not for positional sounds). */
	f32 pitch = 1.0f;						/*!< \brief The playback rate; 1 is the sound's own. */
	AudioGroup group = AudioGroup::Effects;	/*!< \brief The group whose volume applies. */
	bool loop = false;						/*!< \brief Repeat the sound's loop until stopped. */

	/*! \brief Who gives way when every voice is busy.

	The sound takes the voice of the lowest priority below or equal to its own (the oldest of them).
	*/
	u8 priority = 128;
	u32 delayMs = 0;	/*!< \brief Silence before it starts, in ms. */
	f32 reverb = 0.0f;	/*!< \brief What it sends to the reverb, 0 to 1 (Audio::setReverb). */

	/*! \brief In 3D: heard from position, or from node.

	Full volume within nearDistance, falling as nearDistance / distance, held from farDistance on.
	*/
	bool positional = false;
	Vector3 position = Vector3(0.0f);	/*!< \brief Where a positional sound is, in world space. */

	/*! \brief Optional: a positional sound follows this node's world position (Audio::update).

	Not owned: stop the voice before the node goes.
	*/
	const SceneNode *node = nullptr;
	f32 nearDistance = 1.0f;	/*!< \brief Full volume within this distance. */
	f32 farDistance = 100.0f;	/*!< \brief The volume falls no further from this distance on. */
	u32 farCutoff = 0;	/*!< \brief Above 0 (Hz): a low-pass muffles a positional sound towards farDistance. */
};

/*! \brief The speakers mixed for; the system folds 5.1 and 7.1 down to its output. */
enum class Speakers : u8 {
	Stereo,			/*!< \brief Two speakers. */
	Surround51,		/*!< \brief 5.1 speakers. */
	Surround71		/*!< \brief 7.1 speakers. */
};

/*! \brief What Audio::init sets the mixer up with. */
struct AudioConfig {
	Speakers speakers = Speakers::Stereo;	/*!< \brief The speakers mixed for. */
	f32 masterVolume = 1.0f;				/*!< \brief The volume of everything, 0 to 1. */
	bool linearInterpolation = false;		/*!< \brief Cheaper resampling than cubic. */
};

/*! \brief What the mixer did (Audio::stats). */
struct AudioStats {
	u32 voicesPlaying = 0;	/*!< \brief Of 16, the music's included. */
	u32 underruns = 0;		/*!< \brief Blocks the audio port played before they were mixed, since Audio::init. */

	/*! \brief The mix job's average SPU time per block of 5333 us, in us, since the last
	Audio::stats call.
	*/
	f32 mixUs = 0.0f;
	f32 mixMaxUs = 0.0f;	/*!< \brief The longest of those times, in us. */
};

/*! \brief The mixer: plays sounds on 16 voices.

One per program (libaudiomix is one), used on the game thread.

\code
Audio audio;    audio.init();
Sound hit;      hit.loadFile("/app_home/data/hit.wav");
PlayParams at;  at.positional = true;  at.position = Vector3(3, 0, 0);
audio.play(hit, at);
...
audio.update(camera);                   // every frame
\endcode
*/
class Audio {
public:
	/*! \brief Voices: sounds that play at the same time, the music included. */
	static constexpr u32 kVoices = 16;

	/*! \brief Creates an empty object. */
	Audio() = default;
	/*! \brief Stops the mixer, as release(). */
	~Audio() { release(); }
	Audio(const Audio &) = delete;				/*!< \brief Not copyable. */
	Audio &operator=(const Audio &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Starts the mixer in a MARS context of its own on one SPU: with SpuJobs on 5, the
	sixth.

	Not in the job queue's context: its jobs hold the SPUs, DeferredSpu's light jobs while they wait
	for the GPU too, and the mix job, due every 5.3 ms, would miss its turn.

	\param config Speakers, volume and resampling.
	\return Result::Ok, ErrAlreadyInitialized or ErrSpu.
	*/
	Result init(const AudioConfig &config = AudioConfig());

	/*! \brief Stops the mixer. Close every Music first. */
	void release();
	/*! \brief Returns whether init() succeeded. */
	bool ready() const { return ready_; }

	/*! \brief Plays a sound on a free voice, or on one taken from a sound of lower or equal
	priority.

	\param sound The sound; it must stay loaded while it plays.
	\param params Volume, place, loop and the like.
	\return The playing sound; an invalid Voice when every voice plays something more important.
	*/
	Voice play(const Sound &sound, const PlayParams &params = PlayParams());

	/*! \brief Stops a voice; it fades out over 5 ms.

	\param voice The voice.
	*/
	void stop(Voice voice);

	/*! \brief Pauses or resumes a voice.

	\param voice The voice.
	\param paused True: it holds.
	*/
	void pause(Voice voice, bool paused);

	/*! \brief Changes a voice's volume.

	\param voice The voice.
	\param volume 0 to 1.
	*/
	void setVolume(Voice voice, f32 volume);

	/*! \brief Changes a voice's place between left and right (not for positional sounds).

	\param voice The voice.
	\param pan -1 left to 1 right.
	*/
	void setPan(Voice voice, f32 pan);

	/*! \brief Changes a voice's playback rate.

	\param voice The voice.
	\param pitch 1 is the sound's own.
	*/
	void setPitch(Voice voice, f32 pitch);

	/*! \brief Moves a positional voice.

	\param voice The voice.
	\param position Its new place in world space.
	*/
	void setPosition(Voice voice, const Vector3 &position);

	/*! \brief Whether a voice still plays, as of the last update().

	\param voice The voice.
	\return False once its sound ended or was stopped.
	*/
	bool playing(Voice voice) const;

	/*! \brief Stops every sound. */
	void stopAll();

	/*! \brief Stops the voices that play a sound and waits until the mixer no longer reads it (up
	to about 16 ms): then it may be released.

	\param sound The sound.
	*/
	void stopSound(const Sound &sound);

	/*! \brief Sets a group's volume.

	\param group The group.
	\param volume 0 to 1.
	*/
	void setGroupVolume(AudioGroup group, f32 volume);

	/*! \brief Sets the volume of everything.

	\param volume 0 to 1.
	*/
	void setMasterVolume(f32 volume);

	/*! \brief Sets the reverb that sounds are sent to (PlayParams::reverb). It allocates 128 KB on
	first use.

	\param level 0 (off) to 1.
	\param room 0 to 1: rings for 0.3 to 8 s.
	\param damping 0 to 1: how fast its highs die away.
	*/
	void setReverb(f32 level, f32 room = 0.5f, f32 damping = 0.5f);

	/*! \brief Moves the voices that follow nodes and frees the voices whose sounds ended; call it
	once a frame.

	Positional voices are placed by the camera's view, so they keep their place on screen when it
	looks up or down.

	\param camera The listener.
	*/
	void update(const Camera &camera);

	/*! \brief As update(const Camera &), without a camera: the listener is at the origin, facing -z. */
	void update();

	/*! \brief Reads the mixer's figures; the mix times start over with each call.

	\return The figures.
	*/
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

/*! \brief How Music streams its file. */
struct MusicOptions {
	bool loop = true;			/*!< \brief From the end back to the file's loop start (or its start). */
	u32 chunkBytes = 64 * 1024;	/*!< \brief The size of each of the stream's buffers in main memory. */
	u32 chunks = 4;				/*!< \brief Buffers, 3 to 8; 4 of 64 KB hold 1.4 s of 16-bit stereo at 48 kHz. */
};

/*! \brief Music (or any long sound) streamed from a WAV (16-bit PCM) or VAG file.

It plays on a voice of its own, in the Music group: a thread of its own reads the file into a ring
of buffers, the mixer plays them one after the other without a gap.
*/
class Music {
public:
	/*! \brief Creates an empty object. */
	Music() = default;
	/*! \brief Stops and closes the file, as close(). */
	~Music() { close(); }
	Music(const Music &) = delete;				/*!< \brief Not copyable. */
	Music &operator=(const Music &) = delete;	/*!< \brief Not copyable. */

	/*! \brief Opens a file and reserves a voice; nothing plays until play().

	\param audio The mixer; it must stay initialized until close().
	\param path The file.
	\param options Loop and buffer sizes.
	\return Result::Ok, ErrInvalidArgument, ErrNotInitialized (the mixer), ErrFileRead,
	ErrInvalidData or ErrOutOfMemory.
	*/
	Result open(Audio &audio, const char *path, const MusicOptions &options = MusicOptions());

	/*! \brief Stops, closes the file and frees the voice. */
	void close();
	/*! \brief Returns whether a file is open. */
	bool isOpen() const { return audio_ != nullptr; }

	/*! \brief Plays from the start.

	\param fadeIn Seconds over which it fades in.
	\return Result::Ok, ErrNotInitialized (no file is open), ErrFileRead or ErrSpu.
	*/
	Result play(f32 fadeIn = 0.0f);

	/*! \brief Stops the music.

	\param fadeOut Seconds over which it fades out first.
	*/
	void stop(f32 fadeOut = 0.0f);

	/*! \brief Pauses or resumes the music.

	\param paused True: it holds.
	*/
	void pause(bool paused);

	/*! \brief Sets the music's volume.

	\param volume 0 to 1; the fades and the Music group's volume apply on top.
	*/
	void setVolume(f32 volume);

	/*! \brief Returns whether it plays or fades out (also while paused). */
	bool playing() const { return state_ != State::Stopped; }

	/*! \brief Runs the fades, and restarts the voice if the file could not keep up; call it once a
	frame.

	\param dt The frame's length in seconds.
	*/
	void update(f32 dt);

	/*! \brief Returns the file's frames per second. */
	u32 rate() const { return rate_; }
	/*! \brief Returns the file's channels. */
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
