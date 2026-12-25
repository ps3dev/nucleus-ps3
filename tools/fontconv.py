#!/usr/bin/env python3
"""Converts a TrueType or OpenType font to nucleus' .nfont (nucleus::Font).

    fontconv.py <font.ttf> <out.nfont> [--em 32] [--range 4] [--chars <text file, UTF-8>]

The file holds one picture with every character's distance field: how far each texel is from the
outline, so that text stays sharp at any size and can have an outline. Without --chars it has ASCII
and Latin-1 (western European languages). --em: texels a character is high (the em); more keeps finer
corners in large text. --range: how many texels the distances reach to either side; outlines are at
most that wide.

Mind the font's licence: the file holds its shapes. Needs Pillow.

File, big-endian: "NFNT", u16 version 1, u16 characters, u16 width, u16 height, f32 em, f32 range,
f32 ascent, f32 line height (both in ems), u32 0; per character, sorted by code: u32 code, u16 x, y,
width, height in the picture, f32 left, top (from the pen on the baseline to the box, up is
positive), advance, in ems; then width x height bytes, 128 on the outline, more inside.
"""
import argparse
import multiprocessing
import struct
import sys

from PIL import Image, ImageDraw, ImageFont

SCALE = 8       # the outline is drawn this much larger, to measure from

INF = 1e20


def distances_1d(f):
    """Squared distances to the nearest cell of f along a line (Felzenszwalb and Huttenlocher)."""
    n = len(f)
    v = [0] * n
    z = [0.0] * (n + 1)
    z[0], z[1] = -INF, INF
    k = 0
    for q in range(1, n):
        while True:
            p = v[k]
            s = ((f[q] + q * q) - (f[p] + p * p)) / (2 * q - 2 * p)
            if s > z[k]:
                break
            k -= 1
        k += 1
        v[k] = q
        z[k], z[k + 1] = s, INF
    d = [0.0] * n
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        d[q] = (q - v[k]) ** 2 + f[v[k]]
    return d


def distances(inside, w, h):
    """Per cell the distance to the nearest one that is set."""
    columns = [distances_1d([0.0 if inside[y * w + x] else INF for y in range(h)]) for x in range(w)]
    out = []
    for y in range(h):
        out.append([d ** 0.5 for d in distances_1d([columns[x][y] for x in range(w)])])
    return out


def convert(job):
    """One character: its box and distance field."""
    path, code, em, reach = job
    font = ImageFont.truetype(path, em * SCALE)
    c = chr(code)
    advance = font.getlength(c) / (em * SCALE)
    x0, y0, x1, y1 = font.getbbox(c, anchor="ls")
    if x1 <= x0 or y1 <= y0:
        return code, 0, 0, 0.0, 0.0, advance, b""
    # The box in texels, with room for the distances.
    left, top = x0 // SCALE - reach, y0 // SCALE - reach
    w, h = -(-x1 // SCALE) + reach - left, -(-y1 // SCALE) + reach - top
    big = Image.new("L", (w * SCALE, h * SCALE))
    ImageDraw.Draw(big).text((-left * SCALE, -top * SCALE), c, fill=255, font=font, anchor="ls")
    inside = [v >= 128 for v in big.tobytes()]
    outer = distances(inside, w * SCALE, h * SCALE)
    inner = distances([not v for v in inside], w * SCALE, h * SCALE)
    texels = bytearray()
    for y in range(h):
        for x in range(w):
            # At the texel's middle, a corner of four cells: their mean. Half a cell from cell to edge.
            d = 0.0
            for cy in (y * SCALE + SCALE // 2 - 1, y * SCALE + SCALE // 2):
                for cx in (x * SCALE + SCALE // 2 - 1, x * SCALE + SCALE // 2):
                    d += inner[cy][cx] - 0.5 if inside[cy * w * SCALE + cx] else 0.5 - outer[cy][cx]
            texels.append(max(0, min(255, round(127.5 + d / 4 / SCALE / reach * 127.5))))
    return code, w, h, left / em, -top / em, advance, bytes(texels)


def pack(glyphs, width):
    """Rows of characters, the highest first. Returns their places and the height."""
    places = {}
    x = y = row = 0
    for g in sorted(glyphs, key=lambda g: (-g[2], -g[1])):
        w, h = g[1] + 1, g[2] + 1       # a texel between them
        if x + w > width:
            x, y, row = 0, y + row, 0
        places[g[0]] = (x, y)
        x += w
        row = max(row, h)
    return places, y + row


def main():
    parser = argparse.ArgumentParser(description="Converts a font to nucleus' .nfont.")
    parser.add_argument("font")
    parser.add_argument("out")
    parser.add_argument("--em", type=int, default=32)
    parser.add_argument("--range", type=int, default=4)
    parser.add_argument("--chars")
    args = parser.parse_args()
    if args.chars:
        with open(args.chars, encoding="utf-8") as f:
            codes = {ord(c) for c in f.read() if c.isprintable()} | {ord("?"), ord(" ")}
    else:
        codes = set(range(32, 127)) | set(range(160, 256)) - {173}
    with multiprocessing.Pool() as pool:
        glyphs = pool.map(convert, [(args.font, c, args.em, args.range) for c in sorted(codes)])
    if any(max(g[1], g[2]) > 1023 for g in glyphs):
        sys.exit("fontconv: characters too large, use a smaller --em")
    # The width whose picture is closest to a square.
    width = 256
    while width < 4096 and pack(glyphs, width)[1] > width:
        width *= 2
    places, height = pack(glyphs, width)
    height = (height + 3) & ~3
    if height > 4096:
        sys.exit("fontconv: too many characters for one picture")
    picture = bytearray(width * height)
    table = b""
    for code, w, h, left, top, advance, texels in glyphs:
        x, y = places[code]
        for r in range(h):
            picture[(y + r) * width + x:(y + r) * width + x + w] = texels[r * w:(r + 1) * w]
        table += struct.pack(">IHHHHfff", code, x, y, w, h, left, top, advance)
    font = ImageFont.truetype(args.font, args.em * SCALE)
    ascent, descent = (v / (args.em * SCALE) for v in font.getmetrics())
    with open(args.out, "wb") as f:
        f.write(struct.pack(">4sHHHHffffI", b"NFNT", 1, len(glyphs), width, height, args.em, args.range,
                            ascent, ascent + descent, 0))
        f.write(table)
        f.write(picture)
    print(f"{args.out}: {len(glyphs)} characters, {width} x {height}")


if __name__ == "__main__":
    main()
