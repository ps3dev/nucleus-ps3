#!/usr/bin/env python3
"""Compress an image into a DDS file (DXT1 or DXT5, with mip levels) that nucleus loads.

    ddsconv.py input.png output.dds [--format auto|dxt1|dxt3|dxt5] [--no-mipmaps]

The input is anything Pillow opens (PNG, JPEG, ...). The mip levels and the blocks are made as
the engine makes them (Texture::create with TextureOptions::compression): box-filtered levels
down to 1 x 1, and per 4x4 block endpoints on the colours' bounding box. Textures::load and
loadFile read the file; nmdlconv.py --compress uses this module for model textures.

auto (the default) picks DXT5 when any pixel has alpha below 255, else DXT1 (no alpha). DXT3
stores 4 bits of alpha a texel instead of DXT5's interpolated alpha: better for sharp alpha
edges in busy blocks, worse for smooth ones. The engine's own encoder does not make DXT3.
"""

import argparse
import struct
import sys


def downsample(pixels, w, h):
    """The next mip level of w x h pixels (rows of (r, g, b, a)), as Texture::create builds it."""
    dw, dh = max(w // 2, 1), max(h // 2, 1)
    out = []
    for y in range(dh):
        y0 = 2 * y if h > 1 else 0
        y1 = 2 * y + 1 if h > 1 else 0
        for x in range(dw):
            x0 = 2 * x if w > 1 else 0
            x1 = 2 * x + 1 if w > 1 else 0
            a, b, c, d = pixels[y0 * w + x0], pixels[y0 * w + x1], pixels[y1 * w + x0], pixels[y1 * w + x1]
            out.append(tuple((a[k] + b[k] + c[k] + d[k] + 2) >> 2 for k in range(4)))
    return out, dw, dh


def _to565(r, g, b):
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)


def _from565(c):
    r, g, b = (c >> 11) & 31, (c >> 5) & 63, c & 31
    return (r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)


def _encode_color(px):
    lo = [min(p[k] for p in px) for k in range(3)]
    hi = [max(p[k] for p in px) for k in range(3)]
    mid = [(lo[k] + hi[k]) // 2 for k in range(3)]
    cov_r = sum((p[0] - mid[0]) * (p[1] - mid[1]) for p in px)
    cov_b = sum((p[2] - mid[2]) * (p[1] - mid[1]) for p in px)
    e0 = [hi[k] - ((hi[k] - lo[k]) >> 4) for k in range(3)]
    e1 = [lo[k] + ((hi[k] - lo[k]) >> 4) for k in range(3)]
    if cov_r < 0:
        e0[0], e1[0] = e1[0], e0[0]
    if cov_b < 0:
        e0[2], e1[2] = e1[2], e0[2]
    c0, c1 = _to565(*e0), _to565(*e1)
    if c0 < c1:
        c0, c1 = c1, c0
    indices = 0
    if c0 != c1:
        p0, p1 = _from565(c0), _from565(c1)
        pal = [p0, p1, tuple((2 * p0[k] + p1[k]) // 3 for k in range(3)),
               tuple((p0[k] + 2 * p1[k]) // 3 for k in range(3))]
        for i, p in enumerate(px):
            best, best_dist = 0, None
            for k, q in enumerate(pal):
                d = (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2
                if best_dist is None or d < best_dist:
                    best, best_dist = k, d
            indices |= best << (2 * i)
    return struct.pack("<HHI", c0, c1, indices)


def _encode_alpha(px):
    lo, hi = min(p[3] for p in px), max(p[3] for p in px)
    indices = 0
    if hi != lo:
        pal = [hi, lo] + [((7 - k) * hi + k * lo) // 7 for k in range(1, 7)]
        for i, p in enumerate(px):
            best = min(range(8), key=lambda k: ((p[3] - pal[k]) ** 2, k))
            indices |= best << (3 * i)
    return bytes([hi, lo]) + indices.to_bytes(6, "little")


def _encode_explicit_alpha(px):
    indices = 0
    for i, p in enumerate(px):
        indices |= ((p[3] * 15 + 127) // 255) << (4 * i)
    return indices.to_bytes(8, "little")


def compress(pixels, w, h, fmt):
    """Blocks of w x h pixels (rows of (r, g, b, a)) in fmt "dxt1", "dxt3" or "dxt5": rows of 4x4 blocks
    from the top, edge blocks repeating the last texels."""
    out = bytearray()
    for by in range((h + 3) // 4):
        for bx in range((w + 3) // 4):
            px = [pixels[min(by * 4 + (i >> 2), h - 1) * w + min(bx * 4 + (i & 3), w - 1)] for i in range(16)]
            if fmt == "dxt5":
                out += _encode_alpha(px)
            elif fmt == "dxt3":
                out += _encode_explicit_alpha(px)
            out += _encode_color(px)
    return bytes(out)


def pick_format(pixels, fmt):
    if fmt == "auto":
        return "dxt5" if any(p[3] != 255 for p in pixels) else "dxt1"
    return fmt


def dds(pixels, w, h, fmt="auto", mipmaps=True):
    """A whole DDS file of w x h pixels (rows of (r, g, b, a))."""
    fmt = pick_format(pixels, fmt)
    levels = [compress(pixels, w, h, fmt)]
    lw, lh = w, h
    while mipmaps and (lw > 1 or lh > 1):
        pixels, lw, lh = downsample(pixels, lw, lh)
        levels.append(compress(pixels, lw, lh, fmt))
    flags = 0x1 | 0x2 | 0x4 | 0x1000 | 0x80000 | (0x20000 if len(levels) > 1 else 0)
    caps = 0x1000 | ((0x8 | 0x400000) if len(levels) > 1 else 0)
    header = struct.pack("<4sIIIIIII44x", b"DDS ", 124, flags, h, w, len(levels[0]), 0, len(levels))
    header += struct.pack("<II4s20x", 32, 0x4, fmt.upper().encode())
    header += struct.pack("<I16x", caps)
    assert len(header) == 128
    return header + b"".join(levels)


def load_pixels(path_or_file):
    from PIL import Image  # only needed here: the encoder itself is plain Python
    img = Image.open(path_or_file).convert("RGBA")
    return list(img.getdata()), img.width, img.height


def main():
    parser = argparse.ArgumentParser(description="Compress an image into a DXT1 / DXT5 DDS file.")
    parser.add_argument("input")
    parser.add_argument("output")
    parser.add_argument("--format", choices=("auto", "dxt1", "dxt3", "dxt5"), default="auto")
    parser.add_argument("--no-mipmaps", action="store_true", help="level 0 only")
    args = parser.parse_args()
    try:
        pixels, w, h = load_pixels(args.input)
    except ImportError:
        sys.exit("ddsconv: needs Pillow (python3-pil) to read images")
    data = dds(pixels, w, h, args.format, not args.no_mipmaps)
    with open(args.output, "wb") as f:
        f.write(data)
    print(f"ddsconv: {args.output}: {w} x {h}, {pick_format(pixels, args.format).upper()}, {len(data)} bytes")


if __name__ == "__main__":
    main()
