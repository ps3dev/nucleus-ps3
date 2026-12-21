#!/usr/bin/env python3
"""Synthesize audio_demo's sounds into WAV files (tools/vagconv.py turns some into VAG).

    make_sounds.py OUTDIR

chime.wav  mono 44.1 kHz, 0.5 s: two bell-like partials, for the interface
hum.wav    mono 22.05 kHz, 1 s: a buzzing hum that loops seamlessly (whole cycles of every
           partial), for the sound sources the demo moves around
bell.wav   mono 32 kHz, 2.5 s: an inharmonic struck bell (to bell.vag)
music.wav  stereo 32 kHz, 16 s: a loop of four chords with pad, bass, arpeggio and a soft kick;
           its length is a multiple of 28 frames, so its VAG loops seamlessly
"""

import array
import math
import os
import random
import struct
import sys


def write_wav(path, rate, channels, samples):
    """samples: interleaved floats, -1 to 1."""
    pcm = array.array("h", (max(-32767, min(32767, int(s * 32767.0))) for s in samples))
    if sys.byteorder == "big":
        pcm.byteswap()
    data = pcm.tobytes()
    with open(path, "wb") as f:
        f.write(b"RIFF" + struct.pack("<I", 36 + len(data)) + b"WAVE")
        f.write(b"fmt " + struct.pack("<IHHIIHH", 16, 1, channels, rate, rate * channels * 2, channels * 2, 16))
        f.write(b"data" + struct.pack("<I", len(data)) + data)


def chime(rate=44100):
    n = int(rate * 0.5)
    out = []
    for i in range(n):
        t = i / rate
        env = min(1.0, t / 0.004) * math.exp(-t * 9.0)
        out.append(0.5 * env * (math.sin(2 * math.pi * 1320 * t) + 0.5 * math.sin(2 * math.pi * 1980 * t)))
    return out


def hum(rate=22050):
    # every partial and the wobble have whole cycles in 1 s: the loop is seamless
    out = []
    for i in range(rate):
        t = i / rate
        wobble = 0.75 + 0.25 * math.sin(2 * math.pi * 3 * t)
        s = sum(math.sin(2 * math.pi * 110 * k * t) / k for k in range(1, 8))
        out.append(0.35 * wobble * s)
    return out


def bell(rate=32000):
    partials = [(1.0, 1.0, 1.6), (2.76, 0.6, 2.4), (5.4, 0.4, 3.5), (8.93, 0.25, 5.0), (0.5, 0.3, 1.0)]
    n = int(rate * 2.5)
    out = []
    for i in range(n):
        t = i / rate
        attack = min(1.0, t / 0.002)
        s = sum(a * math.exp(-t * d) * math.sin(2 * math.pi * 392 * r * t) for r, a, d in partials)
        out.append(0.3 * attack * s)
    return out


def music(rate=32000):
    beat = 16002					# frames: 7 x 2286, so the whole is a multiple of 28
    beats = 32						# 8 bars of 4: four chords, twice
    n = beat * beats
    left = [0.0] * n
    right = [0.0] * n
    chords = [(57, 60, 64), (53, 57, 60), (48, 52, 55), (55, 59, 62)]	# Am F C G (MIDI notes)

    def hz(note):
        return 440.0 * 2.0 ** ((note - 69) / 12.0)

    def add(start, length, gen, pan):
        lg, rg = math.cos(pan * math.pi / 2), math.sin(pan * math.pi / 2)
        for i in range(length):
            j = (start + i) % n		# wraps round: tails continue at the loop's start
            s = gen(i)
            left[j] += s * lg
            right[j] += s * rg

    for bar in range(beats // 4):
        chord = chords[bar % 4]
        start = bar * 4 * beat
        # pad: soft partials per note, swelling over the bar
        for k, note in enumerate(chord):
            f = hz(note)
            length = 4 * beat

            def pad(i, f=f, length=length):
                t = i / rate
                env = math.sin(math.pi * i / length) ** 2
                return 0.05 * env * (math.sin(2 * math.pi * f * t) + 0.3 * math.sin(2 * math.pi * 2.003 * f * t))
            add(start, length, pad, 0.3 + 0.2 * k)
        # bass on each beat
        for b in range(4):
            f = hz(chord[0] - 12)

            def bass(i, f=f):
                t = i / rate
                return 0.22 * math.exp(-t * 4.0) * math.sin(2 * math.pi * f * t + 0.8 * math.sin(2 * math.pi * f * t))
            add(start + b * beat, beat, bass, 0.5)
        # arpeggio in eighths, ping-pong in stereo
        for e in range(8):
            note = chord[e % 3] + 12 * (1 + (e // 3) % 2)
            f = hz(note)

            def pluck(i, f=f):
                t = i / rate
                return 0.09 * math.exp(-t * 7.0) * (math.sin(2 * math.pi * f * t) + 0.25 * math.sin(4 * math.pi * f * t))
            add(start + e * beat // 2, beat, pluck, 0.15 if e % 2 == 0 else 0.85)
        # kick on beats 1 and 3
        for b in (0, 2):
            def kick(i):
                t = i / rate
                return 0.4 * math.exp(-t * 18.0) * math.sin(2 * math.pi * (45.0 * t + 60.0 * (1 - math.exp(-t * 30.0)) / 30.0))
            add(start + b * beat, beat // 2, kick, 0.5)
    out = []
    for i in range(n):
        out.append(left[i])
        out.append(right[i])
    return out


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "."
    os.makedirs(out, exist_ok=True)
    random.seed(1)
    write_wav(os.path.join(out, "chime.wav"), 44100, 1, chime())
    write_wav(os.path.join(out, "hum.wav"), 22050, 1, hum())
    write_wav(os.path.join(out, "bell.wav"), 32000, 1, bell())
    write_wav(os.path.join(out, "music.wav"), 32000, 2, music())


if __name__ == "__main__":
    main()
