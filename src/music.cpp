#include <nucleus/audio.hpp>

#include "audio_formats.h"

#include <malloc.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

// PSL1GHT's headers are not C++17-clean.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wignored-qualifiers"
#pragma GCC diagnostic ignored "-Wregister"
#include <audiomix/audiomix.h>
#include <sys/thread.h>
#include <sys/mutex.h>
#include <sys/cond.h>	// after mutex.h: it does not include what it needs
#pragma GCC diagnostic pop

namespace nucleus {

namespace {

constexpr u32 kMaxChunks = 8;
constexpr u32 kReaderPriority = 500;	// above a game's main thread (1000s), below audiomix's (100)
constexpr u32 kReaderStack = 16 * 1024;

// The Music of each voice, for audiomix's callback, which gets only the voice.
Music *volatile g_music[Audio::kVoices];

} // namespace

// The file and the ring of buffers. Buffer n of the stream is buf[n % count]: filled counts
// those the reader filled, queued those given to the voice. Once the voice was given buffer
// queued - 1 it plays queued - 2 or later, so the reader may fill up to queued - 2 + count.
struct Music::Stream {
	FILE *file = nullptr;
	bool vag = false;
	u32 format = 0;
	u32 dataOffset = 0;
	u32 dataBytes = 0;
	bool loop = true;

	u8 *buf[kMaxChunks] = {};
	u32 bytes[kMaxChunks] = {};
	u32 count = 0;
	u32 chunkBytes = 0;

	// the reader's place, bytes into the data
	u32 pos = 0;
	u32 filePos = ~0u;
	u32 loopStart = 0;
	u32 endBytes = 0;	// VAG: before the block that ends it
	bool atEnd = false;	// no loop, everything read

	volatile u32 filled = 0;
	volatile u32 queued = 0;
	volatile bool active = false;
	volatile bool busy = false;	// the reader is filling a buffer
	volatile bool quit = false;
	s32 voice = -1;

	sys_mutex_t lock = 0;
	sys_cond_t cond = 0;
	sys_ppu_thread_t thread = 0;
	bool threadStarted = false;

	u32 fill(u32 index);
};

// Fills one buffer from the file, going round the loop at the end; returns its bytes.
u32 Music::Stream::fill(u32 index)
{
	u8 *dst = buf[index];
	const u32 unit = vag ? 16 * (format == AUDIOMIX_FMT_ADPCM_STEREO ? 2 : 1) : 2;
	u32 got = 0;
	while (got < chunkBytes) {
		if (pos >= endBytes) {
			if (!loop || loopStart >= endBytes) {
				atEnd = true;
				break;
			}
			pos = loopStart;
		}
		u32 n = chunkBytes - got;
		if (n > endBytes - pos)
			n = endBytes - pos;
		if (filePos != dataOffset + pos && fseek(file, static_cast<long>(dataOffset + pos), SEEK_SET) != 0)
			break;
		const u32 read = static_cast<u32>(fread(dst + got, 1, n, file));
		filePos = dataOffset + pos + read;
		n = read - read % unit;
		if (!n) {
			endBytes = pos;	// the file is shorter than its header said
			continue;
		}
		if (vag) {
			// The blocks' flags (the left channel's): the last loop start before the end, and
			// the end; a silent block that loops onto itself ends the sound before it.
			for (u32 at = 0; at < n; at += unit) {
				const u8 *blk = dst + got + at;
				const u32 flags = blk[1];
				const u32 here = pos + at;
				if (flags & 4)
					loopStart = here;
				if (!(flags & 1))
					continue;
				bool quiet = true;
				for (u32 i = 2; i < unit && quiet; ++i)
					quiet = (i % 16 < 2) || blk[i] == 0;
				const bool silentLoop = (flags & 2) && quiet && loopStart == here;
				endBytes = silentLoop ? here : here + unit;
				if (!(flags & 2))
					loopStart = 0;	// an end without a repeat: Music loops it all
				if (silentLoop)
					loopStart = 0;
				n = endBytes - pos;
				break;
			}
		} else {
			swap16(dst + got, dst + got, n);
		}
		got += n;
		pos += n;
	}
	bytes[index] = got;
	return got;
}

void Music::readerMain(void *arg)
{
	Stream *s = static_cast<Stream *>(arg);
	sysMutexLock(s->lock, 0);
	while (!s->quit) {
		if (s->active && !s->atEnd && s->filled + 2 < s->queued + s->count) {
			const u32 n = s->filled;
			s->busy = true;
			sysMutexUnlock(s->lock);
			const u32 got = s->fill(n % s->count);
			sysMutexLock(s->lock, 0);
			s->busy = false;
			if (got && s->active)
				s->filled = n + 1;
		} else {
			sysCondWait(s->cond, 0);
		}
	}
	sysMutexUnlock(s->lock);
	sysThreadExit(0);
}

// On audiomix's thread, while the voice has no next buffer.
void Music::voiceCallback(s32 voice)
{
	if (voice < 0 || static_cast<u32>(voice) >= Audio::kVoices || !g_music[voice])
		return;
	Stream *s = g_music[voice]->stream_;
	sysMutexLock(s->lock, 0);
	if (s->active && s->filled > s->queued) {
		const u32 i = s->queued % s->count;
		if (audioMixQueueBuffer(voice, s->buf[i], static_cast<s32>(s->bytes[i])) == AUDIOMIX_OK)
			s->queued = s->queued + 1;
		sysCondSignal(s->cond);
	}
	sysMutexUnlock(s->lock);
}

Result Music::open(Audio &audio, const char *path, const MusicOptions &options)
{
	close();
	if (!path || options.chunks < 3 || options.chunks > kMaxChunks || options.chunkBytes < 4096)
		return Result::ErrInvalidArgument;
	if (!audio.ready())
		return Result::ErrNotInitialized;
	FILE *f = fopen(path, "rb");
	if (!f) {
		printf("nucleus: cannot open %s\n", path);
		return Result::ErrFileRead;
	}
	long size = -1;
	if (fseek(f, 0, SEEK_END) == 0)
		size = ftell(f);
	u8 h[48];
	if (size < 48 || !readFile(f, 0, h, 48)) {
		fclose(f);
		printf("nucleus: cannot read %s\n", path);
		return Result::ErrFileRead;
	}

	Stream *s = new Stream();
	if (!s) {
		fclose(f);
		return Result::ErrOutOfMemory;
	}
	s->file = f;
	s->loop = options.loop;
	Result r = Result::Ok;
	if (!memcmp(h, "RIFF", 4)) {
		WavInfo w;
		if (!parseWav(readFile, f, static_cast<u32>(size), w))
			r = Result::ErrInvalidData;
		else if (w.bits != 16) {
			printf("nucleus: Music: WAV files stream as 16-bit PCM\n");
			r = Result::ErrInvalidData;
		} else {
			s->format = w.channels == 2 ? AUDIOMIX_FMT_STEREO_16BIT : AUDIOMIX_FMT_MONO_16BIT;
			s->dataOffset = w.dataOffset;
			s->dataBytes = w.dataBytes;
			rate_ = w.rate;
			channels_ = w.channels;
			const u32 frame = w.channels * 2;
			if (w.loopEnd > w.loopStart && w.loopEnd * frame <= w.dataBytes) {
				s->loopStart = w.loopStart * frame;
				s->dataBytes = w.loopEnd * frame;	// what follows the loop is never heard
			}
		}
	} else {
		VagInfo v;
		if (!parseVag(h, static_cast<u32>(size), v))
			r = Result::ErrInvalidData;
		else {
			s->vag = true;
			s->format = v.channels == 2 ? AUDIOMIX_FMT_ADPCM_STEREO : AUDIOMIX_FMT_ADPCM;
			s->dataOffset = v.dataOffset;
			s->dataBytes = v.dataBytes;
			rate_ = v.rate;
			channels_ = v.channels;
		}
	}
	if (ok(r) && !s->dataBytes)
		r = Result::ErrInvalidData;

	s->count = options.chunks;
	s->chunkBytes = options.chunkBytes & ~255u;	// whole frames and PS-ADPCM units
	for (u32 i = 0; ok(r) && i < s->count; ++i) {
		s->buf[i] = static_cast<u8 *>(memalign(128, s->chunkBytes));
		if (!s->buf[i])
			r = Result::ErrOutOfMemory;
	}
	if (ok(r)) {
		sys_mutex_attr_t ma;
		sysMutexAttrInitialize(ma);
		sys_cond_attr_t ca;
		sysCondAttrInitialize(ca);
		if (sysMutexCreate(&s->lock, &ma) != 0) {
			s->lock = 0;
			r = Result::ErrOutOfMemory;
		} else if (sysCondCreate(&s->cond, s->lock, &ca) != 0) {
			s->cond = 0;
			r = Result::ErrOutOfMemory;
		} else if (sysThreadCreate(&s->thread, readerMain, s, kReaderPriority, kReaderStack, THREAD_JOINABLE,
								   const_cast<char *>("nucleus music")) != 0) {
			printf("nucleus: Music: cannot start its thread\n");
			r = Result::ErrOutOfMemory;
		} else {
			s->threadStarted = true;
		}
	}
	if (ok(r)) {
		voice_ = audio.reserveVoice();
		if (voice_ < 0)
			r = Result::ErrOutOfMemory;
	}
	stream_ = s;
	audio_ = &audio;
	if (!ok(r)) {
		close();
		return r;
	}
	s->voice = voice_;
	g_music[voice_] = this;
	return Result::Ok;
}

void Music::close()
{
	Stream *s = stream_;
	if (!s)
		return;
	if (audio_ && audio_->ready())
		halt();
	if (s->threadStarted) {
		sysMutexLock(s->lock, 0);
		s->quit = true;
		sysCondSignal(s->cond);
		sysMutexUnlock(s->lock);
		u64 ret;
		sysThreadJoin(s->thread, &ret);
	}
	if (s->cond)
		sysCondDestroy(s->cond);
	if (s->lock)
		sysMutexDestroy(s->lock);
	for (u32 i = 0; i < kMaxChunks; ++i)
		free(s->buf[i]);
	if (s->file)
		fclose(s->file);
	if (voice_ >= 0) {
		g_music[voice_] = nullptr;
		if (audio_)
			audio_->freeVoice(voice_);
	}
	delete s;
	stream_ = nullptr;
	audio_ = nullptr;
	voice_ = -1;
	state_ = State::Stopped;
}

// Stops the voice and the reader; once the mixer no longer reads the buffers.
void Music::halt()
{
	Stream *s = stream_;
	const bool wasActive = s->active;
	if (wasActive)
		audioMixStopVoice(voice_);
	sysMutexLock(s->lock, 0);
	s->active = false;
	sysMutexUnlock(s->lock);
	while (s->busy)
		usleep(500);
	if (wasActive)
		audio_->waitBlocks(4);
}

Result Music::start()
{
	Stream *s = stream_;
	halt();
	s->pos = 0;
	s->filePos = ~0u;
	if (s->vag)
		s->loopStart = 0;
	s->endBytes = s->dataBytes;
	s->atEnd = false;
	if (!s->fill(0))
		return Result::ErrFileRead;
	// No audiomix call under the stream's lock: its callback takes that lock on audiomix's thread.
	sysMutexLock(s->lock, 0);
	s->filled = 1;
	s->queued = 1;
	s->active = true;
	sysCondSignal(s->cond);
	sysMutexUnlock(s->lock);
	audioMixHold();
	audioMixSetVoiceGroup(voice_, static_cast<s32>(AudioGroup::Music));
	const s32 ret = audioMixSetVoice(voice_, static_cast<s32>(s->format), static_cast<s32>(rate_), 0, s->buf[0],
									 static_cast<s32>(s->bytes[0]), 0, 0, voiceCallback);
	audioMixSetVoicePan(voice_, 0, 60);
	audioMixRelease();
	if (ret != AUDIOMIX_OK) {
		halt();
		printf("nucleus: Music: audiomix refused the voice: %d\n", ret);
		return Result::ErrSpu;
	}
	return Result::Ok;
}

Result Music::play(f32 fadeIn)
{
	if (!stream_)
		return Result::ErrNotInitialized;
	fade_ = fadeIn > 0.0f ? 0.0f : 1.0f;
	fadeRate_ = fadeIn > 0.0f ? 1.0f / fadeIn : 0.0f;
	paused_ = false;
	const Result r = start();
	if (!ok(r)) {
		state_ = State::Stopped;
		return r;
	}
	state_ = State::Playing;
	applyVolume();
	return Result::Ok;
}

void Music::stop(f32 fadeOut)
{
	if (!stream_ || state_ == State::Stopped)
		return;
	if (fadeOut > 0.0f && !paused_) {
		state_ = State::FadingOut;
		fadeRate_ = -1.0f / fadeOut;
		return;
	}
	halt();
	state_ = State::Stopped;
}

void Music::pause(bool paused)
{
	if (!stream_ || state_ == State::Stopped || paused_ == paused)
		return;
	audioMixPauseVoice(voice_, paused ? 1 : 0);
	paused_ = paused;
}

void Music::setVolume(f32 volume)
{
	volume_ = volume < 0.0f ? 0.0f : volume > 1.0f ? 1.0f : volume;
	if (stream_ && state_ != State::Stopped)
		applyVolume();
}

void Music::applyVolume()
{
	const f32 v = volume_ * fade_ * 255.0f + 0.5f;
	const s32 vol = v >= 255.0f ? 255 : static_cast<s32>(v);
	audioMixSetVoiceVolume(voice_, vol, vol);
}

void Music::update(f32 dt)
{
	Stream *s = stream_;
	if (!s || state_ == State::Stopped || paused_)
		return;
	if (fadeRate_ != 0.0f) {
		fade_ += fadeRate_ * dt;
		if (fade_ >= 1.0f) {
			fade_ = 1.0f;
			fadeRate_ = 0.0f;
		}
		if (fade_ <= 0.0f) {
			fade_ = 0.0f;
			halt();
			state_ = State::Stopped;
			return;
		}
		applyVolume();
	}
	if (audioMixVoiceStatus(voice_) != AUDIOMIX_VOICE_UNUSED)
		return;
	// The voice ended: at the file's end, or because the reader fell behind. (The callback does
	// not run for an ended voice, so queued stays as it is.)
	sysMutexLock(s->lock, 0);
	const bool finished = s->atEnd && s->filled == s->queued;
	const bool ready = !finished && s->filled > s->queued;
	const u32 i = s->queued % s->count;
	sysMutexUnlock(s->lock);
	bool resumed = false;
	if (ready && audioMixSetVoice(voice_, static_cast<s32>(s->format), static_cast<s32>(rate_), 0, s->buf[i],
								  static_cast<s32>(s->bytes[i]), 0, 0, voiceCallback) == AUDIOMIX_OK) {
		sysMutexLock(s->lock, 0);
		s->queued = s->queued + 1;
		sysCondSignal(s->cond);
		sysMutexUnlock(s->lock);
		resumed = true;
	}
	if (resumed) {
		printf("nucleus: Music: the file fell behind; resumed\n");
		audioMixSetVoicePan(voice_, 0, 60);
		applyVolume();
	} else if (finished) {
		halt();
		state_ = State::Stopped;
	}
}

} // namespace nucleus
