#!/usr/bin/env python3
"""Generate the fire and smoke textures for the Fog Generator model:
- firecolors.png: horizontal life-gradient strip (particle age -> color)
  used by the fire emitter's <color_range_image>.
- fire_particle.png: soft round white sprite (radial alpha falloff) used
  as the fire particles' albedo map, so flames are soft blobs, not squares.
- smoke_puff.png: 256x256 RGBA billowy smoke sprite with multi-octave
  value-noise fBm perturbing a soft radial falloff (alpha=0 at border).
- smoke_colors.png: horizontal life-gradient strip for core/mid smoke.
- smoke_drift_colors.png: softer horizontal life-gradient strip for
  downwind drift/haze smoke.
"""
import math
import os
import numpy as np
from PIL import Image

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                   'models', 'Fog Generator', 'materials', 'textures')


def save_gradient(filename, stops, width=256, height=16):
    img = Image.new('RGBA', (width, height))
    px = img.load()
    for x in range(width):
        t = x / (width - 1)
        for i in range(len(stops) - 1):
            t0, c0 = stops[i]
            t1, c1 = stops[i + 1]
            if t0 <= t <= t1:
                f = (t - t0) / max(1e-9, t1 - t0)
                c = tuple(int(round(c0[k] + (c1[k] - c0[k]) * f)) for k in range(4))
                break
        else:
            c = stops[-1][1]
        for y in range(height):
            px[x, y] = c
    img.save(os.path.join(OUT, filename))
    print(f'wrote {filename}', img.size)


def value_noise_2d(height, width, freq, rng):
    grid = rng.random((freq + 1, freq + 1), dtype=np.float64)
    y = np.linspace(0.0, freq, height, endpoint=False)
    x = np.linspace(0.0, freq, width, endpoint=False)
    yi = np.floor(y).astype(np.int32)
    xi = np.floor(x).astype(np.int32)
    yf = y - yi
    xf = x - xi
    # Smoothstep
    yf = yf * yf * (3.0 - 2.0 * yf)
    xf = xf * xf * (3.0 - 2.0 * xf)
    yf = yf[:, None]
    xf = xf[None, :]
    v00 = grid[yi[:, None], xi[None, :]]
    v10 = grid[yi[:, None], xi[None, :] + 1]
    v01 = grid[yi[:, None] + 1, xi[None, :]]
    v11 = grid[yi[:, None] + 1, xi[None, :] + 1]
    top = v00 + (v10 - v00) * xf
    bot = v01 + (v11 - v01) * xf
    return top + (bot - top) * yf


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

save_gradient('firecolors.png', STOPS)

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
        if a == 0:
            px2[x, y] = (0, 0, 0, 0)
        else:
            # slightly warm white core
            warm = max(0.0, 1.0 - r * 1.6)
            rr = int(255)
            gg = int(255 - 40 * (1.0 - warm))
            bb = int(255 - 120 * (1.0 - warm))
            px2[x, y] = (rr, max(0, min(255, gg)), max(0, min(255, bb)), a)
img2.save(os.path.join(OUT, 'fire_particle.png'))
print('wrote fire_particle.png', img2.size)

# --- billowy smoke sprite: 256x256 RGBA, premultiplied soft fBm puff ---
# Ogre2 renders transparent billboards with alpha blending; non-zero RGB in
# alpha=0 border pixels causes visible square edges. Premultiplying RGB by
# alpha and keeping a wide zero-alpha margin (r >= 0.80) guarantees invisible
# edges even with bilinear/mipmap filtering, while stronger multi-octave fBm
# gives organic billowing cloud lobes instead of plain smooth circles.
rng = np.random.default_rng(42)
SZ = 256
octaves = [(3, 0.48), (6, 0.28), (12, 0.15), (24, 0.09)]
fbm = np.zeros((SZ, SZ), dtype=np.float64)
weight_sum = 0.0
for freq, weight in octaves:
    fbm += weight * value_noise_2d(SZ, SZ, freq, rng)
    weight_sum += weight
fbm /= weight_sum
# Contrast-stretch fBm so internal cloud billows have visible lumpy structure
fbm_c = np.clip(0.5 + (fbm - 0.5) * 1.8, 0.0, 1.0)

# Normalized coordinates in [-1, 1]
coords = np.linspace(-1.0, 1.0, SZ)
yy, xx = np.meshgrid(coords, coords, indexing='ij')
r = np.hypot(xx, yy)

# Soft Gaussian-like falloff modulated by fBm, filling r <= 0.94 and
# strictly zero for r >= 0.96 so borders are invisible while minimizing
# empty transparent quad margin (prevents Ogre2 Z-buffer cutouts).
r_eff = np.maximum(0.0, r + 0.22 * (fbm_c - 0.5))
gauss = np.exp(-1.75 * (r_eff ** 2))
edge_mask = np.clip((0.96 - r) / 0.24, 0.0, 1.0)
edge_mask = edge_mask * edge_mask * (3.0 - 2.0 * edge_mask)
# Lower peak opacity (~74/255) lets large overlapping puffs blend seamlessly
# into one continuous billowing cloud instead of discrete dark bubbles.
alpha = np.clip(gauss * edge_mask * (0.48 + 0.52 * fbm_c), 0.0, 1.0)
alpha[r >= 0.96] = 0.0
alpha_peak = float(alpha.max())
if alpha_peak > 1e-6:
    alpha = alpha * (74.0 / 255.0 / alpha_peak)
alpha[r >= 0.96] = 0.0

# Internal cloud shading (185..248), premultiplied by normalized alpha so
# corners/borders are strictly [0, 0, 0, 0].
upper_bias = np.clip(0.5 - 0.5 * yy, 0.0, 1.0)
lum = 185.0 + 63.0 * np.clip(0.65 * fbm_c + 0.35 * upper_bias, 0.0, 1.0)
alpha_norm = np.where(alpha > 0.0, alpha / (74.0 / 255.0), 0.0)
rgb = lum * alpha_norm
rgb[alpha <= 0.0] = 0.0

rgb_u8 = np.clip(np.round(rgb), 0, 255).astype(np.uint8)
alpha_u8 = np.clip(np.round(alpha * 255.0), 0, 255).astype(np.uint8)
rgb_u8[alpha_u8 == 0] = 0

smoke_rgba = np.stack([rgb_u8, rgb_u8, rgb_u8, alpha_u8], axis=-1)
Image.fromarray(smoke_rgba, mode='RGBA').save(os.path.join(OUT, 'smoke_puff.png'))
print('wrote smoke_puff.png', (SZ, SZ))

# --- core + rising column wildfire smoke life gradient ---
SMOKE_STOPS = [
    (0.00, (0, 0, 0, 0)),
    (0.18, (124, 121, 118, 125)),
    (0.45, (144, 142, 140, 138)),
    (0.75, (156, 155, 153, 120)),
    (0.92, (120, 120, 120, 35)),
    (1.00, (0, 0, 0, 0)),
]
save_gradient('smoke_colors.png', SMOKE_STOPS)

# --- mid/wing billowing smoke life gradient ---
SMOKE_MID_STOPS = [
    (0.00, (0, 0, 0, 0)),
    (0.18, (128, 126, 123, 135)),
    (0.50, (148, 147, 145, 140)),
    (0.75, (140, 139, 137, 110)),
    (0.92, (118, 118, 118, 30)),
    (1.00, (0, 0, 0, 0)),
]
save_gradient('smoke_mid_colors.png', SMOKE_MID_STOPS)

# --- low-drift and far expanding haze life gradient ---
SMOKE_DRIFT_STOPS = [
    (0.00, (0, 0, 0, 0)),
    (0.18, (134, 132, 130, 125)),
    (0.50, (156, 155, 154, 130)),
    (0.75, (145, 144, 143, 95)),
    (0.92, (120, 120, 120, 28)),
    (1.00, (0, 0, 0, 0)),
]
save_gradient('smoke_drift_colors.png', SMOKE_DRIFT_STOPS)
