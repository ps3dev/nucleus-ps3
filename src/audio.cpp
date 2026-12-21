#include <nucleus/audio.hpp>

#include <nucleus/camera.hpp>
#include <nucleus/scene.hpp>

#include "audio_formats.h"
#include "spu_system.h"

#include <malloc.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

// PSL1GHT's headers are not C++17-clean.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wignored-qualifiers"
#pragma GCC diagnostic ignored "-Wregister"
#include <audiomix/audiomix.h>
#pragma GCC diagnostic pop

namespace nucleus {

namespace {

constexpr u32 kMaxFileSize = 256u << 20;

s32 toVolume(f32 v)
{
	const f32 x = v * 255.0f + 0.5f;
	return x <= 0.0f ? 0 : x >= 255.0f ? 255 : static_cast<s32>(x);
}

f32 clamp01(f32 v)
{
	return v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
}

// Only one Audio: libaudiomix is one.
bool g_audioInitialized = false;

} // namespace

// --- Sound -------------------------------------------------------------------------------------

void Sound::release()
{
	free(data_);
	data_ = nullptr;
	size_ = format_ = rate_ = channels_ = frames_ = loopStart_ = loopEnd_ = 0;
}

Result Sound::load(const void *data, u32 size)
{
	release();
	if (!data || size < 12)
		return Result::ErrInvalidArgument;
	const u8 *p = static_cast<const u8 *>(data);
	if (memcmp(p, "RIFF", 4) == 0 && memcmp(p + 8, "WAVE", 4) == 0)
		return loadWav(p, size);
	if (memcmp(p, "VAGp", 4) == 0 || memcmp(p, "VAGi", 4) == 0)
		return loadVag(data, size);
	printf("nucleus: Sound::load: neither WAV nor VAG data\n");
	return Result::ErrInvalidData;
}

Result Sound::loadFile(const char *path)
{
	release();
	if (!path)
		return Result::ErrInvalidArgument;
	FILE *f = fopen(path, "rb");
	if (!f) {
		printf("nucleus: cannot open %s\n", path);
		return Result::ErrFileRead;
	}
	Result r = Result::ErrFileRead;
	void *data = nullptr;
	long size = -1;
	if (fseek(f, 0, SEEK_END) == 0)
		size = ftell(f);
	if (size > 0 && static_cast<unsigned long>(size) <= kMaxFileSize && fseek(f, 0, SEEK_SET) == 0) {
		data = memalign(16, static_cast<size_t>(size));	// VAG data must be 16-byte aligned
		if (!data)
			r = Result::ErrOutOfMemory;
		else if (fread(data, 1, static_cast<size_t>(size), f) == static_cast<size_t>(size))
			r = Result::Ok;
	}
	fclose(f);
	if (ok(r))
		r = load(data, static_cast<u32>(size));
	else
		printf("nucleus: cannot read %s\n", path);
	free(data);
	return r;
}

Result Sound::loadPcm16(const s16 *samples, u32 frames, u32 channels, u32 rate)
{
	release();
	if (!samples || !frames || (channels != 1 && channels != 2) || rate < AUDIOMIX_FREQ_MIN ||
		rate > AUDIOMIX_FREQ_MAX)
		return Result::ErrInvalidArgument;
	size_ = frames * channels * 2;
	data_ = memalign(128, size_);
	if (!data_)
		return Result::ErrOutOfMemory;
	memcpy(data_, samples, size_);
	format_ = channels == 2 ? AUDIOMIX_FMT_STEREO_16BIT : AUDIOMIX_FMT_MONO_16BIT;
	rate_ = rate;
	channels_ = channels;
	frames_ = frames;
	loopEnd_ = frames;
	return Result::Ok;
}

Result Sound::loadWav(const u8 *data, u32 size)
{
	WavInfo info;
	if (!parseWav(data, size, info))
		return Result::ErrInvalidData;
	const u32 frames = info.dataBytes / (info.channels * info.bits / 8);
	if (!frames) {
		printf("nucleus: WAV without samples\n");
		return Result::ErrInvalidData;
	}
	const u8 *src = data + info.dataOffset;
	size_ = frames * info.channels * info.bits / 8;
	data_ = memalign(128, size_);
	if (!data_)
		return Result::ErrOutOfMemory;
	if (info.bits == 16) {
		swap16(static_cast<u8 *>(data_), src, size_);
		format_ = info.channels == 2 ? AUDIOMIX_FMT_STEREO_16BIT : AUDIOMIX_FMT_MONO_16BIT;
	} else {
		u8 *dst = static_cast<u8 *>(data_);
		for (u32 i = 0; i < size_; ++i)
			dst[i] = src[i] ^ 0x80;	// unsigned in WAV, signed in audiomix
		format_ = info.channels == 2 ? AUDIOMIX_FMT_STEREO_8BIT : AUDIOMIX_FMT_MONO_8BIT;
	}
	rate_ = info.rate;
	channels_ = info.channels;
	frames_ = frames;
	loopStart_ = 0;
	loopEnd_ = frames;
	if (info.loopEnd > info.loopStart && info.loopEnd <= frames) {
		loopStart_ = info.loopStart;
		loopEnd_ = info.loopEnd;
	}
	return Result::Ok;
}

Result Sound::loadVag(const void *data, u32 size)
{
	// audioMixVagInfo needs 16-byte aligned data.
	void *aligned = nullptr;
	if (reinterpret_cast<uintptr_t>(data) & 15) {
		aligned = memalign(16, size);
		if (!aligned)
			return Result::ErrOutOfMemory;
		memcpy(aligned, data, size);
		data = aligned;
	}
	audioMixVag info;
	Result r = Result::Ok;
	if (audioMixVagInfo(data, static_cast<s32>(size), &info) != AUDIOMIX_OK) {
		printf("nucleus: not a VAG file audiomix reads\n");
		r = Result::ErrInvalidData;
	}
	if (ok(r)) {
		size_ = static_cast<u32>(info.size);
		data_ = memalign(128, size_);
		if (!data_)
			r = Result::ErrOutOfMemory;
	}
	if (ok(r)) {
		if (info.channels == 2 && info.interleave != 16) {
			if (audioMixVagInterleave(&info, data_, static_cast<s32>(size_), &info) != AUDIOMIX_OK)
				r = Result::ErrInvalidData;
		} else {
			memcpy(data_, info.data, size_);
		}
	}
	if (ok(r)) {
		format_ = static_cast<u32>(info.format);
		rate_ = static_cast<u32>(info.freq);
		channels_ = static_cast<u32>(info.channels);
		frames_ = size_ / (16 * channels_) * 28;
		loopStart_ = 0;
		loopEnd_ = frames_;
		if (info.loop_start >= 0) {
			loopStart_ = static_cast<u32>(info.loop_start);
			loopEnd_ = static_cast<u32>(info.loop_end);
		}
	} else {
		free(data_);
		data_ = nullptr;
		size_ = 0;
	}
	free(aligned);
	return r;
}

Result Sound::setLoop(u32 start, u32 end)
{
	if (!data_ || start >= end || end > frames_ || (adpcm() && (start % 28 || end % 28)))
		return Result::ErrInvalidArgument;
	loopStart_ = start;
	loopEnd_ = end;
	return Result::Ok;
}

// --- Audio -------------------------------------------------------------------------------------

Result Audio::init(const AudioConfig &config)
{
	if (ready_ || g_audioInitialized)
		return Result::ErrAlreadyInitialized;
	Result r = initSpuSystem();
	if (!ok(r))
		return r;
	audioMixSetSpeakers(config.speakers == Speakers::Surround71	  ? AUDIOMIX_SPEAKERS_7_1
						: config.speakers == Speakers::Surround51 ? AUDIOMIX_SPEAKERS_5_1
																  : AUDIOMIX_SPEAKERS_STEREO);
	const s32 ret = audioMixInit();
	if (ret != AUDIOMIX_OK) {
		printf("nucleus: audiomix init failed: %d\n", ret);
		return Result::ErrSpu;
	}
	audioMixSetMasterVolume(toVolume(config.masterVolume));
	audioMixSetInterpolation(config.linearInterpolation ? AUDIOMIX_INTERP_LINEAR : AUDIOMIX_INTERP_CUBIC);
	for (Slot &s : slots_)
		s = Slot();
	listener_ = Matrix4::identity();
	ready_ = true;
	g_audioInitialized = true;
	return Result::Ok;
}

void Audio::release()
{
	if (!ready_)
		return;
	audioMixEnd();
	for (Slot &s : slots_)
		s = Slot();
	ready_ = false;
	g_audioInitialized = false;
}

s32 Audio::slotOf(Voice voice) const
{
	if (!ready_ || !voice.id)
		return -1;
	const u32 index = (voice.id - 1) % 32;
	if (index >= kVoices)
		return -1;
	const Slot &s = slots_[index];
	return s.sound && s.generation == (voice.id - 1) / 32 ? static_cast<s32>(index) : -1;
}

void Audio::applyVolume(u32 index)
{
	const Slot &s = slots_[index];
	f32 l = s.volume, r = s.volume;
	if (!s.positional) {
		if (s.pan > 0.0f)
			l *= 1.0f - s.pan;
		else
			r *= 1.0f + s.pan;
	}
	audioMixSetVoiceVolume(static_cast<s32>(index), toVolume(l), toVolume(r));
}

// The position in the listener's space: audiomix's listener stays at the origin facing +z.
void Audio::place(u32 index)
{
	const Slot &s = slots_[index];
	Vector3 world = s.position;
	if (s.node) {
		const Matrix4 &m = s.node->worldMatrix();
		world = m.getTranslation();
	}
	const Vector4 v = listener_ * Vector4(world, 1.0f);
	audioMixSetVoice3D(static_cast<s32>(index), v.getX(), v.getY(), -v.getZ());
}

Voice Audio::play(const Sound &sound, const PlayParams &params)
{
	if (!ready_ || !sound.ready())
		return Voice();
	// A free voice, else the oldest of the lowest priority at or below this one's.
	s32 pick = -1;
	for (u32 i = 0; i < kVoices && pick < 0; ++i)
		if (!slots_[i].sound && !slots_[i].music && audioMixVoiceStatus(static_cast<s32>(i)) == AUDIOMIX_VOICE_UNUSED)
			pick = static_cast<s32>(i);
	if (pick < 0) {
		for (u32 i = 0; i < kVoices; ++i) {
			const Slot &s = slots_[i];
			if (!s.sound || s.priority > params.priority)
				continue;
			if (pick < 0 || s.priority < slots_[pick].priority ||
				(s.priority == slots_[pick].priority && s.started < slots_[pick].started))
				pick = static_cast<s32>(i);
		}
		if (pick < 0)
			return Voice();
		audioMixStopVoice(pick);	// free at once; the new sound starts after its fade
	}

	Slot &s = slots_[pick];
	s.sound = &sound;
	s.generation = (s.generation + 1) % (1u << 26);
	s.started = ++counter_;
	s.priority = params.priority;
	s.positional = params.positional;
	s.paused = false;
	s.node = params.node;
	s.position = params.position;
	s.volume = clamp01(params.volume);
	s.pan = params.pan < -1.0f ? -1.0f : params.pan > 1.0f ? 1.0f : params.pan;
	f32 rate = static_cast<f32>(sound.rate()) * (params.pitch > 0.0f ? params.pitch : 1.0f);
	s.rate = static_cast<u32>(rate < AUDIOMIX_FREQ_MIN ? AUDIOMIX_FREQ_MIN : rate > AUDIOMIX_FREQ_MAX ? AUDIOMIX_FREQ_MAX : rate);

	// Everything in the same block: the voice's group, 3D or pan, loop and send are kept per
	// voice number or reset by audioMixSetVoice, so all are set each time.
	audioMixHold();
	audioMixSetVoiceGroup(pick, static_cast<s32>(params.group));
	audioMixSetVoice(pick, static_cast<s32>(sound.format_), static_cast<s32>(s.rate),
					 static_cast<s32>(params.delayMs), sound.data_, static_cast<s32>(sound.size_), 0, 0, nullptr);
	if (s.positional) {
		audioMixSetVoice3DRange(pick, params.nearDistance, params.farDistance,
								static_cast<s32>(params.farCutoff > AUDIOMIX_3D_CUTOFF_MAX ? AUDIOMIX_3D_CUTOFF_MAX
																							: params.farCutoff));
		place(static_cast<u32>(pick));
	} else {
		audioMixSetVoicePan(pick, 0, 60);	// out of 3D: the front pair
	}
	applyVolume(static_cast<u32>(pick));
	if (params.loop) {
		const bool whole = sound.loopStart_ == 0 && sound.loopEnd_ == sound.frames_;
		audioMixSetVoiceLoop(pick, static_cast<s32>(sound.loopStart_), whole ? 0 : static_cast<s32>(sound.loopEnd_));
	}
	if (params.reverb > 0.0f)
		audioMixSetVoiceReverb(pick, toVolume(params.reverb));
	audioMixRelease();

	Voice v;
	v.id = s.generation * 32 + static_cast<u32>(pick) + 1;
	return v;
}

void Audio::stop(Voice voice)
{
	const s32 i = slotOf(voice);
	if (i < 0)
		return;
	audioMixStopVoice(i);
	slots_[i].sound = nullptr;
	slots_[i].node = nullptr;
}

void Audio::pause(Voice voice, bool paused)
{
	const s32 i = slotOf(voice);
	if (i < 0 || slots_[i].paused == paused)
		return;
	audioMixPauseVoice(i, paused ? 1 : 0);
	slots_[i].paused = paused;
}

void Audio::setVolume(Voice voice, f32 volume)
{
	const s32 i = slotOf(voice);
	if (i < 0)
		return;
	slots_[i].volume = clamp01(volume);
	applyVolume(static_cast<u32>(i));
}

void Audio::setPan(Voice voice, f32 pan)
{
	const s32 i = slotOf(voice);
	if (i < 0)
		return;
	slots_[i].pan = pan < -1.0f ? -1.0f : pan > 1.0f ? 1.0f : pan;
	applyVolume(static_cast<u32>(i));
}

void Audio::setPitch(Voice voice, f32 pitch)
{
	const s32 i = slotOf(voice);
	if (i < 0 || pitch <= 0.0f)
		return;
	const f32 rate = static_cast<f32>(slots_[i].sound->rate()) * pitch;
	slots_[i].rate =
		static_cast<u32>(rate < AUDIOMIX_FREQ_MIN ? AUDIOMIX_FREQ_MIN : rate > AUDIOMIX_FREQ_MAX ? AUDIOMIX_FREQ_MAX : rate);
	audioMixSetVoiceFreq(i, static_cast<s32>(slots_[i].rate));
}

void Audio::setPosition(Voice voice, const Vector3 &position)
{
	const s32 i = slotOf(voice);
	if (i < 0 || !slots_[i].positional)
		return;
	slots_[i].position = position;
	slots_[i].node = nullptr;
	place(static_cast<u32>(i));
}

bool Audio::playing(Voice voice) const
{
	return slotOf(voice) >= 0;
}

void Audio::stopAll()
{
	if (!ready_)
		return;
	for (u32 i = 0; i < kVoices; ++i) {
		if (!slots_[i].sound)
			continue;
		audioMixStopVoice(static_cast<s32>(i));
		slots_[i].sound = nullptr;
		slots_[i].node = nullptr;
	}
}

void Audio::stopSound(const Sound &sound)
{
	if (!ready_)
		return;
	bool any = false;
	for (u32 i = 0; i < kVoices; ++i) {
		if (slots_[i].sound != &sound)
			continue;
		audioMixStopVoice(static_cast<s32>(i));
		slots_[i].sound = nullptr;
		slots_[i].node = nullptr;
		any = true;
	}
	// The stop takes effect in the next block mixed, which fades the sound out reading it; the
	// thread mixes up to 2 blocks ahead.
	if (any)
		waitBlocks(4);
}

void Audio::waitBlocks(u32 blocks)
{
	audioMixStats st;
	audioMixGetStats(&st, 0);
	const u32 start = st.jobs;
	for (u32 t = 0; t < 100; ++t) {	// at most 100 ms
		usleep(1000);
		audioMixGetStats(&st, 0);
		if (st.jobs - start >= blocks)
			return;
	}
}

void Audio::setGroupVolume(AudioGroup group, f32 volume)
{
	if (ready_)
		audioMixSetGroupVolume(static_cast<s32>(group), toVolume(volume));
}

void Audio::setMasterVolume(f32 volume)
{
	if (ready_)
		audioMixSetMasterVolume(toVolume(volume));
}

void Audio::setReverb(f32 level, f32 room, f32 damping)
{
	if (ready_)
		audioMixSetReverb(toVolume(level), toVolume(room), toVolume(damping));
}

void Audio::update(const Camera &camera)
{
	listener_ = camera.view();
	update();
}

void Audio::update()
{
	if (!ready_)
		return;
	audioMixHold();
	for (u32 i = 0; i < kVoices; ++i) {
		Slot &s = slots_[i];
		if (!s.sound)
			continue;
		if (audioMixVoiceStatus(static_cast<s32>(i)) == AUDIOMIX_VOICE_UNUSED) {
			s.sound = nullptr;	// ended
			s.node = nullptr;
			continue;
		}
		if (s.positional)
			place(i);
	}
	audioMixRelease();
}

AudioStats Audio::stats()
{
	AudioStats out;
	if (!ready_)
		return out;
	for (u32 i = 0; i < kVoices; ++i)
		if (slots_[i].sound || (slots_[i].music && audioMixVoiceStatus(static_cast<s32>(i)) != AUDIOMIX_VOICE_UNUSED))
			++out.voicesPlaying;
	out.underruns = audioMixUnderruns();
	audioMixStats st;
	audioMixGetStats(&st, 1);
	out.mixUs = static_cast<f32>(st.avg_ns) / 1000.0f;
	out.mixMaxUs = static_cast<f32>(st.max_ns) / 1000.0f;
	return out;
}

s32 Audio::reserveVoice()
{
	if (!ready_)
		return -1;
	for (u32 i = kVoices; i-- > 0;) {	// from the top: play() takes from the bottom
		Slot &s = slots_[i];
		if (!s.sound && !s.music) {
			if (audioMixVoiceStatus(static_cast<s32>(i)) != AUDIOMIX_VOICE_UNUSED)
				continue;
			s.music = true;
			return static_cast<s32>(i);
		}
	}
	// Take the oldest of the lowest priority.
	s32 pick = -1;
	for (u32 i = 0; i < kVoices; ++i) {
		const Slot &s = slots_[i];
		if (s.music)
			continue;
		if (pick < 0 || s.priority < slots_[pick].priority ||
			(s.priority == slots_[pick].priority && s.started < slots_[pick].started))
			pick = static_cast<s32>(i);
	}
	if (pick < 0)
		return -1;
	audioMixStopVoice(pick);
	slots_[pick].sound = nullptr;
	slots_[pick].node = nullptr;
	slots_[pick].music = true;
	return pick;
}

void Audio::freeVoice(s32 index)
{
	if (index >= 0 && static_cast<u32>(index) < kVoices)
		slots_[index].music = false;
}

} // namespace nucleus
