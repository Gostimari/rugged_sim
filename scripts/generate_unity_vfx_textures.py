#!/usr/bin/env python3
"""Generate Unity-grade procedural VFX and PBR terrain/fire textures under unity/Assets/RuggedSim/Textures/.

Outputs (never touches Gazebo models/ or worlds/):
  VFX/SmokeSheet_4x4.png          - 1024x1024 RGBA 4x4 billowing fBm smoke atlas
  VFX/SmokeSheet_4x4_Normal.png   - 1024x1024 RGB tangent-space normal atlas for lit smoke
  VFX/FireSheet_4x4.png           - 1024x1024 RGBA 4x4 turbulent flame tongue atlas
  VFX/EmberSpark.png              - 128x128 RGBA incandescent stretched spark sprite
  Terrain/ForestDetailAlbedo.png  - 512x512 RGB seamless neutral-centered soil/needle/pebble detail
  Terrain/ForestDetailNormal.png  - 512x512 RGB seamless micro-bump normal map
  Terrain/CharredBarkEmissive.png - 512x512 RGB seamless glowing ember cracks for burning logs
  Terrain/TerrainMetallicSmoothness.png - 2048x2048 RGBA metallic(0) + natural soil smoothness(A)
"""
from pathlib import Path
import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parent.parent
TEX_ROOT = REPO_ROOT / "unity" / "Assets" / "RuggedSim" / "Textures"
VFX_DIR = TEX_ROOT / "VFX"
TERRAIN_DIR = TEX_ROOT / "Terrain"


def smoothstep(t: np.ndarray) -> np.ndarray:
    t = np.clip(t, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def value_noise_2d(h: int, w: int, fy: int, fx: int, rng: np.random.Generator, periodic: bool = False) -> np.ndarray:
    if periodic:
        grid = rng.random((fy, fx), dtype=np.float32)
        y = np.linspace(0.0, fy, h, endpoint=False, dtype=np.float32)
        x = np.linspace(0.0, fx, w, endpoint=False, dtype=np.float32)
        yi = np.floor(y).astype(np.int32) % fy
        xi = np.floor(x).astype(np.int32) % fx
        yi1 = (yi + 1) % fy
        xi1 = (xi + 1) % fx
    else:
        grid = rng.random((fy + 1, fx + 1), dtype=np.float32)
        y = np.linspace(0.0, fy, h, endpoint=False, dtype=np.float32)
        x = np.linspace(0.0, fx, w, endpoint=False, dtype=np.float32)
        yi = np.floor(y).astype(np.int32)
        xi = np.floor(x).astype(np.int32)
        yi1 = yi + 1
        xi1 = xi + 1

    yf = smoothstep(y - np.floor(y))[:, None]
    xf = smoothstep(x - np.floor(x))[None, :]
    v00 = grid[yi[:, None], xi[None, :]]
    v10 = grid[yi[:, None], xi1[None, :]]
    v01 = grid[yi1[:, None], xi[None, :]]
    v11 = grid[yi1[:, None], xi1[None, :]]
    return (v00 + (v10 - v00) * xf) * (1.0 - yf) + (v01 + (v11 - v01) * xf) * yf


def fbm_2d(h: int, w: int, octaves, rng: np.random.Generator, periodic: bool = False) -> np.ndarray:
    out = np.zeros((h, w), dtype=np.float32)
    wsum = 0.0
    for fy, fx, weight in octaves:
        out += weight * value_noise_2d(h, w, fy, fx, rng, periodic=periodic)
        wsum += weight
    return out / max(wsum, 1e-6)


def sample_bilinear_periodic(img: np.ndarray, y: np.ndarray, x: np.ndarray) -> np.ndarray:
    h, w = img.shape
    yy = np.mod(y, h)
    xx = np.mod(x, w)
    y0 = np.floor(yy).astype(np.int32) % h
    x0 = np.floor(xx).astype(np.int32) % w
    y1 = (y0 + 1) % h
    x1 = (x0 + 1) % w
    fy = (yy - np.floor(yy)).astype(np.float32)
    fx = (xx - np.floor(xx)).astype(np.float32)
    return (
        img[y0, x0] * (1 - fx) * (1 - fy)
        + img[y0, x1] * fx * (1 - fy)
        + img[y1, x0] * (1 - fx) * fy
        + img[y1, x1] * fx * fy
    )


def height_to_normal(height: np.ndarray, strength: float, periodic: bool = False) -> np.ndarray:
    if periodic:
        dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5
        dy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * 0.5
    else:
        dy, dx = np.gradient(height)
    # Unity tangent-space normal: +X right, +Y up (flip image-row dy), +Z out
    nx = -dx * strength
    ny = dy * strength
    nz = np.ones_like(height)
    inv = 1.0 / np.maximum(np.sqrt(nx * nx + ny * ny + nz * nz), 1e-6)
    return np.stack([nx * inv, ny * inv, nz * inv], axis=-1)


def normals_to_rgb_u8(n: np.ndarray) -> np.ndarray:
    return np.clip(np.round((n * 0.5 + 0.5) * 255.0), 0, 255).astype(np.uint8)


def generate_smoke_atlas() -> None:
    tile = 256
    grid_n = 4
    atlas_sz = tile * grid_n
    rgba_atlas = np.zeros((atlas_sz, atlas_sz, 4), dtype=np.uint8)
    norm_atlas = np.zeros((atlas_sz, atlas_sz, 3), dtype=np.uint8)

    coords = np.linspace(-1.0, 1.0, tile, dtype=np.float32)
    yy, xx = np.meshgrid(coords, coords, indexing="ij")
    r = np.hypot(xx, yy)
    base_y, base_x = np.meshgrid(np.arange(tile, dtype=np.float32), np.arange(tile, dtype=np.float32), indexing="ij")

    rng = np.random.default_rng(2026)
    octaves = [(3, 3, 0.45), (6, 6, 0.28), (12, 12, 0.16), (24, 24, 0.08), (48, 48, 0.03)]

    for row in range(grid_n):
        for col in range(grid_n):
            f_base = fbm_2d(tile, tile, octaves, rng)
            warp_x = (fbm_2d(tile, tile, [(3, 3, 0.6), (7, 7, 0.4)], rng) - 0.5) * 44.0
            warp_y = (fbm_2d(tile, tile, [(3, 3, 0.6), (7, 7, 0.4)], rng) - 0.5) * 44.0
            f_warp = sample_bilinear_periodic(f_base, base_y + warp_y, base_x + warp_x)
            fbm_c = np.clip(0.5 + (f_warp - 0.5) * 1.9, 0.0, 1.0)

            # Organic multi-lobed billowing radial falloff; strict 0 at r >= 0.90
            r_eff = np.maximum(0.0, r + 0.26 * (fbm_c - 0.5))
            gauss = np.exp(-2.15 * r_eff * r_eff)
            edge = smoothstep((0.90 - r) / 0.28)
            alpha = np.clip(gauss * edge * (0.42 + 0.72 * fbm_c), 0.0, 1.0)
            alpha[r >= 0.90] = 0.0
            peak = float(alpha.max())
            if peak > 1e-6:
                alpha = np.clip(alpha / peak * 0.92, 0.0, 1.0)
            alpha[r >= 0.90] = 0.0

            # Brighter lit albedo with gentle vertical shading (lighting done mainly by URP Particles/Lit + normal map)
            top_grad = np.clip(0.5 - 0.45 * yy, 0.0, 1.0)
            lum = 0.72 + 0.28 * np.clip(0.65 * fbm_c + 0.35 * top_grad, 0.0, 1.0)
            rgb = np.clip(np.round(lum * 255.0), 0, 255).astype(np.uint8)
            a_u8 = np.clip(np.round(alpha * 255.0), 0, 255).astype(np.uint8)
            rgb[a_u8 == 0] = 0

            # Spherical hemisphere normal blended with fBm puff relief
            rz = np.sqrt(np.clip(1.0 - np.minimum(r / 0.92, 1.0) ** 2, 0.0, 1.0))
            sphere_n = np.stack([xx / 0.92, -yy / 0.92, rz], axis=-1)
            sphere_n /= np.maximum(np.linalg.norm(sphere_n, axis=-1, keepdims=True), 1e-6)
            detail_n = height_to_normal(fbm_c * alpha, strength=9.5, periodic=False)
            blend_n = sphere_n * 0.65 + detail_n * 0.55
            blend_n /= np.maximum(np.linalg.norm(blend_n, axis=-1, keepdims=True), 1e-6)

            y0, x0 = row * tile, col * tile
            rgba_atlas[y0 : y0 + tile, x0 : x0 + tile, 0] = rgb
            rgba_atlas[y0 : y0 + tile, x0 : x0 + tile, 1] = rgb
            rgba_atlas[y0 : y0 + tile, x0 : x0 + tile, 2] = rgb
            rgba_atlas[y0 : y0 + tile, x0 : x0 + tile, 3] = a_u8
            norm_atlas[y0 : y0 + tile, x0 : x0 + tile] = normals_to_rgb_u8(blend_n)

    Image.fromarray(rgba_atlas, mode="RGBA").save(VFX_DIR / "SmokeSheet_4x4.png")
    Image.fromarray(norm_atlas, mode="RGB").save(VFX_DIR / "SmokeSheet_4x4_Normal.png")
    print(f"[vfx] SmokeSheet_4x4.png & Normal ({atlas_sz}x{atlas_sz})")


def generate_fire_atlas() -> None:
    tile = 256
    grid_n = 4
    atlas_sz = tile * grid_n
    rgba_atlas = np.zeros((atlas_sz, atlas_sz, 4), dtype=np.uint8)

    # y: -1 (top tip) to +1 (bottom base)
    v = np.linspace(0.0, 1.0, tile, dtype=np.float32)  # 0 at top, 1 at bottom
    u = np.linspace(-1.0, 1.0, tile, dtype=np.float32)
    vv, uu = np.meshgrid(v, u, indexing="ij")
    base_y, base_x = np.meshgrid(np.arange(tile, dtype=np.float32), np.arange(tile, dtype=np.float32), indexing="ij")

    rng = np.random.default_rng(9001)
    # Vertically stretched noise octaves (more horizontal frequency than vertical)
    octaves = [(3, 5, 0.45), (5, 10, 0.28), (10, 18, 0.17), (20, 36, 0.10)]

    for row in range(grid_n):
        for col in range(grid_n):
            n_base = fbm_2d(tile, tile, octaves, rng)
            swirl = (fbm_2d(tile, tile, [(4, 6, 0.65), (8, 12, 0.35)], rng) - 0.5) * 34.0
            n_warp = sample_bilinear_periodic(n_base, base_y + swirl * 0.6, base_x + swirl)
            turb = np.clip(0.5 + (n_warp - 0.5) * 1.85, 0.0, 1.0)

            # Teardrop flame envelope: wide near base (v~0.76), tapered wispy tip near v~0.08
            half_width = np.clip(0.68 * np.power(np.clip(vv * 1.15, 0.0, 1.0), 0.72) * (1.0 - 0.32 * np.clip(vv - 0.68, 0.0, 1.0) / 0.32), 0.04, 0.78)
            x_shift = (turb - 0.5) * 0.36 * (1.0 - 0.55 * vv)
            dx = np.abs(uu - x_shift) / half_width
            horiz = smoothstep(1.0 - dx)
            vert_bottom = smoothstep((0.97 - vv) / 0.14)
            vert_top = smoothstep((vv - 0.05) / 0.38)
            shape = horiz * vert_bottom * vert_top

            # Carve jagged flickering tongues out of the envelope
            energy = np.clip(shape * (0.45 + 0.95 * turb) - 0.14 * (1.0 - vv), 0.0, 1.0)
            # Strict zero border
            border = np.minimum(np.minimum(1.0 - np.abs(uu), vv), 1.0 - vv)
            border_mask = smoothstep(border / 0.08)
            energy *= border_mask
            peak = float(energy.max())
            if peak > 1e-6:
                energy = np.clip(energy / peak, 0.0, 1.0)
            energy[border <= 0.015] = 0.0

            # Incandescent blackbody-inspired color ramp: deep red -> orange -> yellow -> white-hot
            t = np.clip(energy * (0.68 + 0.45 * vv), 0.0, 1.0)
            r = smoothstep(t / 0.35)
            g = smoothstep((t - 0.18) / 0.48) * 0.95
            b = smoothstep((t - 0.58) / 0.42) * 0.85
            a = np.clip(np.power(energy, 0.82), 0.0, 1.0)

            y0, x0 = row * tile, col * tile
            tile_rgb = np.stack([r, g, b], axis=-1)
            tile_rgb[a <= 0.004] = 0.0
            rgba_atlas[y0 : y0 + tile, x0 : x0 + tile, :3] = np.clip(np.round(tile_rgb * 255.0), 0, 255).astype(np.uint8)
            rgba_atlas[y0 : y0 + tile, x0 : x0 + tile, 3] = np.clip(np.round(a * 255.0), 0, 255).astype(np.uint8)

    Image.fromarray(rgba_atlas, mode="RGBA").save(VFX_DIR / "FireSheet_4x4.png")
    print(f"[vfx] FireSheet_4x4.png ({atlas_sz}x{atlas_sz})")


def generate_ember_spark() -> None:
    sz = 128
    coords = np.linspace(-1.0, 1.0, sz, dtype=np.float32)
    yy, xx = np.meshgrid(coords, coords, indexing="ij")
    # Vertically stretched glowing spark core with soft halo
    d = np.hypot(xx * 1.45, yy * 0.95)
    core = np.exp(-24.0 * d * d)
    halo = np.exp(-5.0 * d * d) * 0.65
    val = np.clip(core + halo, 0.0, 1.0)
    val[np.hypot(xx, yy) >= 0.96] = 0.0
    r = np.clip(val * 1.15, 0.0, 1.0)
    g = np.clip(np.power(val, 1.35), 0.0, 1.0)
    b = np.clip(np.power(val, 3.0) * 0.85, 0.0, 1.0)
    a = val
    rgba = np.stack([r, g, b, a], axis=-1)
    rgba[a <= 0.004] = 0.0
    Image.fromarray(np.clip(np.round(rgba * 255.0), 0, 255).astype(np.uint8), mode="RGBA").save(VFX_DIR / "EmberSpark.png")
    print(f"[vfx] EmberSpark.png ({sz}x{sz})")


def generate_forest_detail_maps() -> None:
    sz = 512
    rng = np.random.default_rng(4242)
    # Periodic multi-octave soil + pebble heightfield
    soil = fbm_2d(sz, sz, [(4, 4, 0.30), (8, 8, 0.25), (16, 16, 0.20), (32, 32, 0.15), (64, 64, 0.10)], rng, periodic=True)
    fine = fbm_2d(sz, sz, [(32, 32, 0.50), (64, 64, 0.35), (128, 128, 0.15)], rng, periodic=True)
    # Sparse pebble bumps
    pebble_raw = fbm_2d(sz, sz, [(16, 16, 0.6), (32, 32, 0.4)], rng, periodic=True)
    pebbles = smoothstep((pebble_raw - 0.64) / 0.14)
    # Subtle pine-needle directional streaks
    needles = fbm_2d(sz, sz, [(6, 48, 0.5), (12, 96, 0.5)], rng, periodic=True)

    height = np.clip(0.55 * soil + 0.25 * fine + 0.35 * pebbles + 0.12 * needles, 0.0, 1.0)
    norm = height_to_normal(height, strength=6.5, periodic=True)
    Image.fromarray(normals_to_rgb_u8(norm), mode="RGB").save(TERRAIN_DIR / "ForestDetailNormal.png")

    # Neutral-centered albedo (mean ~0.50 so URP _DETAIL_MULX2 preserves base color balance)
    delta = (soil - 0.5) * 0.28 + (fine - 0.5) * 0.22
    moss_mask = smoothstep((fbm_2d(sz, sz, [(4, 4, 0.7), (8, 8, 0.3)], rng, periodic=True) - 0.58) / 0.18)
    r = 0.50 + delta + pebbles * 0.08 - moss_mask * 0.09
    g = 0.50 + delta + pebbles * 0.06 + moss_mask * 0.06
    b = 0.48 + delta + pebbles * 0.05 - moss_mask * 0.08
    # Subtle warm brown needle specks
    n_mask = smoothstep((needles - 0.68) / 0.15)
    r += n_mask * 0.05
    g -= n_mask * 0.02
    b -= n_mask * 0.05
    albedo = np.stack([r, g, b], axis=-1)
    albedo = np.clip(np.round(albedo * 255.0), 0, 255).astype(np.uint8)
    Image.fromarray(albedo, mode="RGB").save(TERRAIN_DIR / "ForestDetailAlbedo.png")
    print(f"[terrain] ForestDetailAlbedo.png & ForestDetailNormal.png ({sz}x{sz})")


def generate_charred_bark_emissive() -> None:
    sz = 512
    rng = np.random.default_rng(707)
    # Elongated bark cracks with glowing ember veins
    bark = fbm_2d(sz, sz, [(4, 16, 0.45), (8, 32, 0.30), (16, 64, 0.25)], rng, periodic=True)
    cracks = np.clip(1.0 - np.abs(bark - 0.50) * 14.0, 0.0, 1.0)
    hot_mask = smoothstep((fbm_2d(sz, sz, [(3, 3, 0.6), (6, 6, 0.4)], rng, periodic=True) - 0.35) / 0.35)
    heat = np.power(cracks, 1.6) * (0.25 + 0.95 * hot_mask)
    heat = np.clip(heat, 0.0, 1.0)
    r = np.clip(np.power(heat, 0.65), 0.0, 1.0)
    g = np.clip(np.power(heat, 1.65) * 0.85, 0.0, 1.0)
    b = np.clip(np.power(heat, 4.0) * 0.25, 0.0, 1.0)
    rgb = np.clip(np.round(np.stack([r, g, b], axis=-1) * 255.0), 0, 255).astype(np.uint8)
    Image.fromarray(rgb, mode="RGB").save(TERRAIN_DIR / "CharredBarkEmissive.png")
    print(f"[terrain] CharredBarkEmissive.png ({sz}x{sz})")


def generate_terrain_metallic_smoothness() -> None:
    rough_path = REPO_ROOT / "models" / "ground-og" / "texture" / "Roughness Map_0.png"
    out_path = TERRAIN_DIR / "TerrainMetallicSmoothness.png"
    if not rough_path.exists():
        print(f"[skip] missing roughness map: {rough_path}")
        return

    img = Image.open(rough_path).convert("L").resize((2048, 2048), Image.BILINEAR)
    rough = np.asarray(img, dtype=np.float32) / 255.0
    # Invert roughness to smoothness, clamped to natural forest soil range [0.05, 0.32]
    smooth = np.clip(0.05 + (1.0 - rough) * 0.27, 0.05, 0.32)
    a_u8 = np.clip(np.round(smooth * 255.0), 0, 255).astype(np.uint8)
    rgba = np.zeros((2048, 2048, 4), dtype=np.uint8)
    rgba[:, :, 3] = a_u8
    Image.fromarray(rgba, mode="RGBA").save(out_path)
    print(f"[terrain] TerrainMetallicSmoothness.png (2048x2048, alpha range {a_u8.min()}..{a_u8.max()})")


def main() -> None:
    VFX_DIR.mkdir(parents=True, exist_ok=True)
    TERRAIN_DIR.mkdir(parents=True, exist_ok=True)
    generate_smoke_atlas()
    generate_fire_atlas()
    generate_ember_spark()
    generate_forest_detail_maps()
    generate_charred_bark_emissive()
    generate_terrain_metallic_smoothness()
    print("[done] Unity VFX & PBR texture generation complete.")


if __name__ == "__main__":
    main()
