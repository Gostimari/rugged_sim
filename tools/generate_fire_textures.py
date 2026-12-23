#!/usr/bin/env python3
"""Generate the fire textures for the Fog Generator model:
- firecolors.png: horizontal life-gradient strip (particle age -> color)
  used by the fire emitter's <color_range_image>.
- fire_particle.png: soft round white sprite (radial alpha falloff) used
  as the fire particles' albedo map, so flames are soft blobs, not squares.
"""
import math
import os
from PIL import Image

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                   'models', 'Fog Generator', 'materials', 'textures')

# --- life gradient: white-hot -> yellow -> orange -> red -> dark smoke ---
STOPS = [
    (0.00, (255, 255, 235, 255)),
    (0.12, (255, 235, 150, 255)),
    (0.30, (255, 175, 50, 255)),
    (0.50, (250, 110, 20, 255)),
    (0.68, (200, 50, 10, 255)),
    (0.84, (90, 25, 8, 235)),
    (0.94, (50, 50, 50, 140)),
    (1.00, (35, 35, 35, 0)),
]

W, H = 256, 16
img = Image.new('RGBA', (W, H))
px = img.load()
for x in range(W):
    t = x / (W - 1)
    # find surrounding stops
    for i in range(len(STOPS) - 1):
        t0, c0 = STOPS[i]
        t1, c1 = STOPS[i + 1]
        if t0 <= t <= t1:
            f = (t - t0) / max(1e-9, t1 - t0)
            c = tuple(int(round(c0[k] + (c1[k] - c0[k]) * f)) for k in range(4))
            break
    else:
        c = STOPS[-1][1]
    for y in range(H):
        px[x, y] = c
img.save(os.path.join(OUT, 'firecolors.png'))
print('wrote firecolors.png', img.size)

# --- soft round sprite: white core, smooth radial alpha falloff ---
S = 128
img2 = Image.new('RGBA', (S, S))
px2 = img2.load()
cx = cy = (S - 1) / 2.0
for y in range(S):
    for x in range(S):
        r = math.hypot(x - cx, y - cy) / (S / 2.0)
        if r >= 1.0:
            a = 0
        else:
            # smoothstep falloff, bright core
            a = int(round(255 * (1.0 - r * r * (3.0 - 2.0 * r)) ** 1.5))
            a = max(0, min(255, a))
        # slightly warm white core
        warm = max(0.0, 1.0 - r * 1.6)
        rr = int(255)
        gg = int(255 - 40 * (1.0 - warm))
        bb = int(255 - 120 * (1.0 - warm))
        px2[x, y] = (rr, max(0, min(255, gg)), max(0, min(255, bb)), a)
img2.save(os.path.join(OUT, 'fire_particle.png'))
print('wrote fire_particle.png', img2.size)
