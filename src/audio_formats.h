#ifndef NUCLEUS_AUDIO_FORMATS_H
#define NUCLEUS_AUDIO_FORMATS_H

// WAV and VAG headers, for Sound (in memory) and Music (from a file).

#include <ppu-types.h>
#include <stdio.h>
#include <string.h>

namespace nucleus {

struct WavInfo {
	u32 channels = 0;
	u32 bits = 0;
	u32 rate = 0;
	u32 dataOffset = 0;	// from the file's start
	u32 dataBytes = 0;	// whole frames
	u32 loopStart = 0;	// frames, from the first "smpl" loop; loopEnd 0: none
	u32 loopEnd = 0;
};

// Reads n bytes at offset; false past the end.
using ReadAt = bool (*)(void *ctx, u32 offset, void *dst, u32 n);

inline u32 le16(const u8 *p) { return static_cast<u32>(p[0]) | static_cast<u32>(p[1]) << 8; }
inline u32 le32(const u8 *p) { return le16(p) | le16(p + 2) << 16; }
inline u32 be32(const u8 *p)
{
	return static_cast<u32>(p[0]) << 24 | static_cast<u32>(p[1]) << 16 | static_cast<u32>(p[2]) << 8 | p[3];
}

// Little-endian 16-bit samples to the PPU's order; dst may be src.
inline void swap16(u8 *dst, const u8 *src, u32 bytes)
{
	for (u32 i = 0; i + 1 < bytes; i += 2) {
		const u8 a = src[i];
		dst[i] = src[i + 1];
		dst[i + 1] = a;
	}
}

// RIFF/WAVE, PCM (or WAVE_FORMAT_EXTENSIBLE PCM), 8 or 16 bit, 1 or 2 channels; fileSize bounds it.
inline bool parseWav(ReadAt read, void *ctx, u32 fileSize, WavInfo &info)
{
	u8 h[40];
	if (!read(ctx, 0, h, 12) || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) {
		printf("nucleus: not a WAV file\n");
		return false;
	}
	bool fmt = false, data = false;
	u32 at = 12;
	while (at + 8 <= fileSize && read(ctx, at, h, 8)) {
		const u32 bytes = le32(h + 4);
		const u32 body = at + 8;
		if (!memcmp(h, "fmt ", 4) && bytes >= 16 && read(ctx, body, h, bytes >= 40 ? 40 : 16)) {
			u32 tag = le16(h);
			if (tag == 0xFFFE && bytes >= 40)
				tag = le16(h + 24);	// the sub-format's GUID starts with the format tag
			info.channels = le16(h + 2);
			info.rate = le32(h + 4);
			info.bits = le16(h + 14);
			if (tag != 1 || (info.channels != 1 && info.channels != 2) || (info.bits != 8 && info.bits != 16) ||
				info.rate < 1 || info.rate > 144000) {
				printf("nucleus: WAV: only 8- or 16-bit PCM, mono or stereo, up to 144 kHz\n");
				return false;
			}
			fmt = true;
		} else if (!memcmp(h, "data", 4)) {
			info.dataOffset = body;
			info.dataBytes = bytes <= fileSize - body ? bytes : fileSize - body;
			data = true;
		} else if (!memcmp(h, "smpl", 4) && bytes >= 36 + 24 && read(ctx, body + 28, h, 4) && le32(h) > 0 &&
				   read(ctx, body + 36, h, 24)) {
			// the first loop: start and end frames (end included)
			info.loopStart = le32(h + 8);
			info.loopEnd = le32(h + 12) + 1;
		}
		at = body + bytes + (bytes & 1);
	}
	if (!fmt || !data) {
		printf("nucleus: WAV without %s chunk\n", fmt ? "a data" : "a fmt");
		return false;
	}
	const u32 frame = info.channels * info.bits / 8;
	info.dataBytes -= info.dataBytes % frame;
	return true;
}

inline bool readMemory(void *ctx, u32 offset, void *dst, u32 n)
{
	const u8 *const *m = static_cast<const u8 *const *>(ctx);	// { data, data + size }
	if (offset > static_cast<u32>(m[1] - m[0]) || n > static_cast<u32>(m[1] - m[0]) - offset)
		return false;
	memcpy(dst, m[0] + offset, n);
	return true;
}

inline bool readFile(void *ctx, u32 offset, void *dst, u32 n)
{
	FILE *f = static_cast<FILE *>(ctx);
	return fseek(f, static_cast<long>(offset), SEEK_SET) == 0 && fread(dst, 1, n, f) == n;
}

inline bool parseWav(const u8 *data, u32 size, WavInfo &info)
{
	const u8 *m[2] = { data, data + size };
	return parseWav(readMemory, m, size, info);
}

// A VAG file to stream: "VAGp", mono, or stereo interleaved by block (Vita, PS4).
struct VagInfo {
	u32 channels = 0;
	u32 rate = 0;
	u32 dataOffset = 0;	// 48
	u32 dataBytes = 0;	// all channels, whole units
};

inline bool parseVag(const u8 *h, u32 fileSize, VagInfo &info)
{
	if (memcmp(h, "VAGp", 4)) {
		printf("nucleus: Music: VAG files stream as \"VAGp\", mono or stereo by block\n");
		return false;
	}
	const u32 version = be32(h + 4);
	info.channels = 1;
	info.rate = be32(h + 16);
	info.dataOffset = 48;
	info.dataBytes = be32(h + 12);
	if ((version == 0x20001 || version == 0x30000) && !be32(h + 24) && !(be32(h + 28) & 0xffff00ff) && h[30] > 1)
		info.channels = h[30];
	if (info.channels > 2 || info.rate < 1 || info.rate > 144000 || fileSize < 48 + 16) {
		printf("nucleus: VAG: mono or stereo, up to 144 kHz\n");
		return false;
	}
	if (info.dataBytes > fileSize - 48)
		info.dataBytes = fileSize - 48;
	info.dataBytes -= info.dataBytes % (16 * info.channels);
	return info.dataBytes > 0;
}

} // namespace nucleus

#endif
