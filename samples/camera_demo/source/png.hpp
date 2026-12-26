// Writes 8-bit RGB images as PNG (lossless), for the screenshots: the host connection under
// ps3run takes about 25 s for the 3.1 MB of a raw 960x1080 frame.
#pragma once

#include <ppu-types.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <zlib.h>

namespace png {

inline void put32(u8 *p, u32 v)
{
	p[0] = static_cast<u8>(v >> 24);
	p[1] = static_cast<u8>(v >> 16);
	p[2] = static_cast<u8>(v >> 8);
	p[3] = static_cast<u8>(v);
}

// The row's differences to the left pixel (type 1) or the row above (type 2), whichever are
// smaller in sum: they compress far better than the colours. out: 1 + n bytes, the type first.
inline void filterRow(const u8 *row, const u8 *above, u32 n, u8 *out)
{
	u32 sumLeft = 0, sumAbove = 0;
	for (u32 i = 0; i < n; ++i) {
		sumLeft += abs(static_cast<s8>(row[i] - (i >= 3 ? row[i - 3] : 0)));
		sumAbove += abs(static_cast<s8>(row[i] - (above ? above[i] : 0)));
	}
	const bool left = sumLeft < sumAbove;
	out[0] = left ? 1 : 2;
	for (u32 i = 0; i < n; ++i)
		out[1 + i] = static_cast<u8>(row[i] - (left ? (i >= 3 ? row[i - 3] : 0) : above ? above[i] : 0));
}

// The file for w x h rows of R, G, B, or nullptr (out of memory); free() it.
inline u8 *encode(const u8 *pixels, u32 w, u32 h, u32 &size)
{
	constexpr u32 kIdat = 8 + 25;	// signature, IHDR chunk; then the IDAT chunk's length and type
	const u32 rowSize = w * 3;
	z_stream z = {};
	if (deflateInit(&z, 3) != Z_OK)
		return nullptr;
	const u32 bound = static_cast<u32>(deflateBound(&z, static_cast<uLong>(rowSize + 1) * h));
	u8 *file = static_cast<u8 *>(malloc(kIdat + 8 + bound + 4 + 12));
	u8 *line = static_cast<u8 *>(malloc(rowSize + 1));
	bool good = file && line;
	if (good) {
		z.next_out = file + kIdat + 8;
		z.avail_out = bound;
		for (u32 y = 0; y < h && good; ++y) {
			filterRow(pixels + y * rowSize, y ? pixels + (y - 1) * rowSize : nullptr, rowSize, line);
			z.next_in = line;
			z.avail_in = rowSize + 1;
			good = deflate(&z, Z_NO_FLUSH) == Z_OK && z.avail_in == 0;
		}
		good = good && deflate(&z, Z_FINISH) == Z_STREAM_END;
	}
	const u32 packed = static_cast<u32>(z.total_out);
	deflateEnd(&z);
	free(line);
	if (!good) {
		free(file);
		return nullptr;
	}
	const auto finishChunk = [](u8 *chunk, const char *type, u32 length) {
		put32(chunk, length);
		memcpy(chunk + 4, type, 4);
		put32(chunk + 8 + length, static_cast<u32>(crc32(0, chunk + 4, length + 4)));
	};
	memcpy(file, "\x89PNG\r\n\x1a\n", 8);
	u8 *ihdr = file + 8;
	put32(ihdr + 8, w);
	put32(ihdr + 12, h);
	memcpy(ihdr + 16, "\x08\x02\x00\x00\x00", 5);	// 8 bits, RGB, deflate, filters per row, not interlaced
	finishChunk(ihdr, "IHDR", 13);
	finishChunk(file + kIdat, "IDAT", packed);
	finishChunk(file + kIdat + 12 + packed, "IEND", 0);
	size = kIdat + 12 + packed + 12;
	return file;
}

// To the file, in pieces: under ps3run single large writes to the host break off. The buffer sets the
// size of one request; the default of 512 bytes takes over ten times as long.
inline bool writeFile(const char *path, const u8 *data, u32 size)
{
	FILE *f = fopen(path, "wb");
	if (!f)
		return false;
	setvbuf(f, nullptr, _IOFBF, 32 * 1024);
	bool good = true;
	for (u32 done = 0; done < size && good;) {
		const u32 piece = std::min<u32>(64 * 1024, size - done);
		good = fwrite(data + done, 1, piece, f) == piece;
		done += piece;
	}
	return fclose(f) == 0 && good;
}

} // namespace png
