#!/usr/bin/env python3
"""Encode a WAV file into a VAG file (PS-ADPCM, a quarter of the size of 16-bit PCM).

    vagconv.py input.wav output.vag [--loop | --loop-start FRAME] [--name NAME]

The input is PCM WAV, 8 or 16 bit, mono or stereo, at any rate up to 144 kHz. Mono becomes a
"VAGp" file of version 0x20, stereo one of version 0x20001 with 2 channels, interleaved by block
(L, then R, 16 bytes each), as Vita and PS4 VAG files hold it. Sound::load plays both; Music
streams both.

--loop loops the whole sound, --loop-start from that frame to the end; without either, a "smpl"
loop in the WAV is kept. A PS-ADPCM block holds 28 frames, so a loop starts at a multiple of 28
(the start is rounded down) and ends at the end of the sound, which is cut to whole blocks: for
a seamless loop, make the sound a multiple of 28 frames long.

Each block takes the filter and shift that decode it closest to the input, decoded as the
mixer decodes it (libaudiomix's mix job, as the PS1 and PS2 do).
"""

import argparse
import struct
import sys

FILTERS = [(0, 0), (60, 0), (115, -52), (98, -55), (122, -60)]
FLAG_END, FLAG_REPEAT, FLAG_START = 1, 2, 4


def read_wav(path):
    """(channels, rate, [samples per channel], loop_start or None) of a PCM WAV file."""
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] != b"RIFF" or data[8:12] != b"WAVE":
        sys.exit(f"{path}: not a WAV file")
    at, fmt, pcm, loop = 12, None, None, None
    while at + 8 <= len(data):
        tag, size = data[at:at + 4], struct.unpack_from("<I", data, at + 4)[0]
        body = data[at + 8:at + 8 + size]
        if tag == b"fmt ":
            fmt = struct.unpack_from("<HHIIHH", body)
            if fmt[0] == 0xFFFE and len(body) >= 26:
                fmt = (struct.unpack_from("<H", body, 24)[0],) + fmt[1:]
        elif tag == b"data":
            pcm = body
        elif tag == b"smpl" and len(body) >= 60 and struct.unpack_from("<I", body, 28)[0] > 0:
            loop = struct.unpack_from("<I", body, 44)[0]
        at += 8 + size + (size & 1)
    if not fmt or pcm is None:
        sys.exit(f"{path}: no fmt or data chunk")
    tag, channels, rate, _, _, bits = fmt
    if tag != 1 or channels not in (1, 2) or bits not in (8, 16):
        sys.exit(f"{path}: only 8- or 16-bit PCM, mono or stereo")
    if bits == 16:
        n = len(pcm) // 2
        samples = list(struct.unpack(f"<{n}h", pcm[:n * 2]))
    else:
        samples = [(b - 128) << 8 for b in pcm]
    frames = len(samples) // channels
    return channels, rate, [samples[c:frames * channels:channels] for c in range(channels)], loop


def encode_block(x, s1, s2):
    """The 16 bytes of the block of 28 samples x that decodes closest to them, and the decoder's
    last two samples after it, from s1 and s2 before it."""
    best = None
    for fi, (f0, f1) in enumerate(FILTERS):
        # the shift from the residual on the input, then each shift around it tried in full
        h1, h2, peak = s1, s2, 0
        for v in x:
            r = v - ((f0 * h1 + f1 * h2 + 32) >> 6)
            peak = max(peak, abs(r))
            h2, h1 = h1, v
        shift = 12
        while shift > 0 and peak > (7 << (12 - shift)):
            shift -= 1
        for sh in (shift, shift - 1):
            if sh < 0:
                continue
            h1, h2, err, nibbles = s1, s2, 0, []
            for v in x:
                pred = (f0 * h1 + f1 * h2 + 32) >> 6
                n = ((v - pred) * (1 << sh) + 2048) >> 12
                n = -8 if n < -8 else 7 if n > 7 else n
                s = pred + ((n << 12) >> sh)
                s = -32768 if s < -32768 else 32767 if s > 32767 else s
                err += (s - v) * (s - v)
                nibbles.append(n & 15)
                h2, h1 = h1, s
            if best is None or err < best[0]:
                best = (err, fi, sh, nibbles, h1, h2)
    _, fi, sh, nibbles, h1, h2 = best
    block = bytearray(16)
    block[0] = (fi << 4) | sh
    for i in range(14):
        block[2 + i] = nibbles[2 * i] | (nibbles[2 * i + 1] << 4)
    return block, h1, h2


def encode(samples, loop_start):
    """The blocks of one channel, flagged for the loop (a block index, or None)."""
    blocks, s1, s2 = [], 0, 0
    count = len(samples) // 28
    for b in range(count):
        block, s1, s2 = encode_block(samples[28 * b:28 * b + 28], s1, s2)
        blocks.append(block)
    if not blocks:
        sys.exit("the sound is shorter than one block of 28 frames")
    if loop_start is None:
        blocks[-1][1] = FLAG_END
    else:
        for b in range(loop_start, count):
            blocks[b][1] = FLAG_REPEAT
        blocks[loop_start][1] |= FLAG_START
        blocks[-1][1] |= FLAG_END
    return blocks


def main():
    parser = argparse.ArgumentParser(description="Encode a WAV file into a PS-ADPCM VAG file.")
    parser.add_argument("input")
    parser.add_argument("output")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--loop", action="store_true", help="loop the whole sound")
    group.add_argument("--loop-start", type=int, metavar="FRAME", help="loop from FRAME to the end")
    parser.add_argument("--name", default="", help="the name in the header (16 characters)")
    args = parser.parse_args()

    channels, rate, data, smpl_loop = read_wav(args.input)
    if not 1 <= rate <= 144000:
        sys.exit("the rate must be 1 Hz to 144 kHz")
    loop = 0 if args.loop else args.loop_start if args.loop_start is not None else smpl_loop
    loop_block = None
    if loop is not None:
        loop_block = loop // 28
        if loop_block >= len(data[0]) // 28:
            sys.exit("the loop starts after the sound's last whole block")

    encoded = [encode(ch, loop_block) for ch in data]
    body = bytearray()
    for b in range(len(encoded[0])):
        for ch in encoded:
            body += ch[b]

    name = args.name.encode("ascii", "replace")[:16].ljust(16, b"\0")
    if channels == 1:
        header = struct.pack(">4sIIIIIII", b"VAGp", 0x20, 0, len(body), rate, 0, 0, 0)
    else:
        # version 0x20001: byte 30 holds the channels, as Vita and PS4 files do
        header = struct.pack(">4sIIIIII", b"VAGp", 0x20001, 0, len(body), rate, 0, 0)
        header += bytes([0, 0, channels, 0])
    with open(args.output, "wb") as f:
        f.write(header + name + body)
    frames = len(encoded[0]) * 28
    looped = f", looped from frame {loop_block * 28}" if loop_block is not None else ""
    print(f"{args.output}: {channels} channel(s), {rate} Hz, {frames} frames, {len(body)} bytes{looped}")


if __name__ == "__main__":
    main()
