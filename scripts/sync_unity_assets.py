#!/usr/bin/env python3
"""Sync and axis-convert rugged_sim meshes, textures, and scan patterns into unity/.

Converts ROS Z-up (FLU) OBJ/STL meshes into Unity-compatible OBJ files using the
even cyclic permutation (x, y, z) -> (y, z, x), which Unity's OBJ importer maps
to (-y, z, x) — matching RosCoordinateConversion.RosToUnityPosition while
preserving outward face winding.
"""
import os
import shutil
import struct
import subprocess
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
UNITY_ASSETS = REPO_ROOT / "unity" / "Assets"
IMPORTED = UNITY_ASSETS / "RuggedSim" / "ImportedAssets"
STREAMING = UNITY_ASSETS / "StreamingAssets"

TERRAIN_NAMES = [
    f"ground-{size}-{diff}"
    for size in (50, 100, 200)
    for diff in ("easy", "medium", "hard")
]

GLB_MODELS = [
    "tree/tree.glb",
    "bush/bush_small.glb",
    "bush/bush_medium.glb",
    "bush/bush_large.glb",
    "fir_sapling/fir_sapling_a.glb",
    "fir_sapling/fir_sapling_b.glb",
    "fir_sapling/fir_sapling_c.glb",
    "rock/rock.glb",
] + [
    f"grass_tuft/{name}.glb"
    for name in (
        "grass_tuft_large_a", "grass_tuft_large_b",
        "grass_tuft_mid_a", "grass_tuft_mid_b", "grass_tuft_mid_c",
        "grass_tuft_small_a", "grass_tuft_tall_a", "grass_tuft_tall_b",
    )
] + [
    f"grass_chunks_50_medium/chunk_{r}_{c}.glb"
    for r in range(3)
    for c in range(3)
]

HIGHRES_LFS_MODELS = [
    ("models/tree/tree/mesh/tree.glb", "tree/tree_hi.glb"),
    ("models/bush/bush_small/mesh/bush_small.glb", "bush/bush_small_hi.glb"),
    ("models/bush/bush_medium/mesh/bush_medium.glb", "bush/bush_medium_hi.glb"),
    ("models/bush/bush_large/mesh/bush_large.glb", "bush/bush_large_hi.glb"),
    ("models/fir_sapling/fir_sapling_a/mesh/fir_sapling_a.glb", "fir_sapling/fir_sapling_a_hi.glb"),
    ("models/fir_sapling/fir_sapling_b/mesh/fir_sapling_b.glb", "fir_sapling/fir_sapling_b_hi.glb"),
    ("models/fir_sapling/fir_sapling_c/mesh/fir_sapling_c.glb", "fir_sapling/fir_sapling_c_hi.glb"),
]

ROBOT_STLS = [
    "bunker.STL",
    "Hood.STL",
    "Mulcher_v2.STL",
    "Sentry.STL",
    "Tracks_left.STL",
    "Tracks_rigth.STL",
    "Tubular.STL",
    "wheel_v2.stl",
]

ROBOT_DAES = [
    "bunker_belt_band.dae",
    "belt_band.dae",
    "hesai_qt128.dae",
    "ZED2.dae",
]


def copy_if_changed(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists() and dst.stat().st_size == src.stat().st_size and dst.stat().st_mtime >= src.stat().st_mtime:
        return
    shutil.copy2(src, dst)


def convert_obj_ros_to_unity(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    with open(src, "r", encoding="utf-8", errors="replace") as fin, \
         open(dst, "w", encoding="utf-8") as fout:
        fout.write(f"# Converted from {src.relative_to(REPO_ROOT)} via (x,y,z)->(y,z,x)\n")
        for line in fin:
            if line.startswith("v "):
                parts = line.split()
                if len(parts) >= 4:
                    x, y, z = parts[1], parts[2], parts[3]
                    fout.write(f"v {y} {z} {x}\n")
                    continue
            elif line.startswith("vn "):
                parts = line.split()
                if len(parts) >= 4:
                    nx, ny, nz = parts[1], parts[2], parts[3]
                    fout.write(f"vn {ny} {nz} {nx}\n")
                    continue
            elif line.startswith("mtllib ") or line.startswith("usemtl "):
                fout.write(f"# {line}")
                continue
            fout.write(line)


def read_stl_triangles(src: Path):
    data = src.read_bytes()
    is_binary = True
    if len(data) >= 84:
        tri_count = struct.unpack("<I", data[80:84])[0]
        if 84 + tri_count * 50 != len(data):
            is_binary = False
    else:
        is_binary = False

    if is_binary:
        tri_count = struct.unpack("<I", data[80:84])[0]
        offset = 84
        for _ in range(tri_count):
            nx, ny, nz, v1x, v1y, v1z, v2x, v2y, v2z, v3x, v3y, v3z, _ = struct.unpack_from("<12fH", data, offset)
            offset += 50
            yield (nx, ny, nz), (v1x, v1y, v1z), (v2x, v2y, v2z), (v3x, v3y, v3z)
    else:
        text = data.decode("utf-8", errors="replace")
        normal = (0.0, 0.0, 1.0)
        verts = []
        for raw in text.splitlines():
            line = raw.strip()
            if line.startswith("facet normal"):
                parts = line.split()
                if len(parts) >= 5:
                    normal = (float(parts[2]), float(parts[3]), float(parts[4]))
                verts = []
            elif line.startswith("vertex "):
                parts = line.split()
                if len(parts) >= 4:
                    verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            elif line.startswith("endfacet") and len(verts) == 3:
                yield normal, verts[0], verts[1], verts[2]


def convert_stl_to_unity_obj(src: Path, dst: Path) -> int:
    dst.parent.mkdir(parents=True, exist_ok=True)
    vert_map = {}
    verts = []
    norm_map = {}
    norms = []
    faces = []

    def get_v(v):
        key = (round(v[1], 6), round(v[2], 6), round(v[0], 6))
        idx = vert_map.get(key)
        if idx is None:
            idx = len(verts) + 1
            vert_map[key] = idx
            verts.append(key)
        return idx

    def get_n(n):
        nx, ny, nz = n[1], n[2], n[0]
        mag = (nx * nx + ny * ny + nz * nz) ** 0.5
        if mag > 1e-8:
            nx, ny, nz = nx / mag, ny / mag, nz / mag
        else:
            nx, ny, nz = 0.0, 1.0, 0.0
        key = (round(nx, 5), round(ny, 5), round(nz, 5))
        idx = norm_map.get(key)
        if idx is None:
            idx = len(norms) + 1
            norm_map[key] = idx
            norms.append(key)
        return idx

    for n, v1, v2, v3 in read_stl_triangles(src):
        # Recompute normal from triangle edges if STL normal is zero
        if n[0] * n[0] + n[1] * n[1] + n[2] * n[2] < 1e-12:
            ux, uy, uz = v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2]
            wx, wy, wz = v3[0] - v1[0], v3[1] - v1[1], v3[2] - v1[2]
            n = (
                uy * wz - uz * wy,
                uz * wx - ux * wz,
                ux * wy - uy * wx,
            )
        ni = get_n(n)
        faces.append((get_v(v1), get_v(v2), get_v(v3), ni))

    with open(dst, "w", encoding="utf-8") as fout:
        fout.write(f"# Converted from {src.relative_to(REPO_ROOT)} via (x,y,z)->(y,z,x)\n")
        fout.write(f"o {src.stem}\n")
        for vx, vy, vz in verts:
            fout.write(f"v {vx:.6f} {vy:.6f} {vz:.6f}\n")
        for nx, ny, nz in norms:
            fout.write(f"vn {nx:.5f} {ny:.5f} {nz:.5f}\n")
        for a, b, c, ni in faces:
            fout.write(f"f {a}//{ni} {b}//{ni} {c}//{ni}\n")

    return len(faces)


def main() -> None:
    # 1. Scan patterns
    scan_dst = STREAMING / "ScanPatterns"
    for name in ("hesai_qt128_rings.csv", "HAP.csv"):
        src = REPO_ROOT / "scan_patterns" / name
        if src.exists():
            copy_if_changed(src, scan_dst / name)
            print(f"[scan] {name} -> {scan_dst / name}")
        else:
            print(f"[warn] missing scan pattern: {src}")

    # 2. Terrains (OBJ axis-permuted)
    terrains_dst = IMPORTED / "Terrains"
    for name in TERRAIN_NAMES:
        src = REPO_ROOT / "models" / name / "mesh" / "terrain.obj"
        dst = terrains_dst / f"{name}.obj"
        if src.exists():
            convert_obj_ros_to_unity(src, dst)
            print(f"[terrain] {name} -> {dst} ({dst.stat().st_size // 1024} KB)")
        else:
            print(f"[warn] missing terrain: {src}")

    # 3. Shared terrain textures (prefer 2K models/ground/texture/ over downsampled 1K copies)
    tex_src_hi = REPO_ROOT / "models" / "ground" / "texture"
    tex_src_lo = REPO_ROOT / "models" / "ground-50-medium" / "texture"
    tex_dst_dir = IMPORTED / "Textures"
    for name in ("povrch1projekt_fin_u1_v1_diffuse_2.png", "povrch1projekt_fin_u1_v1_normal.png"):
        src = tex_src_hi / name if (tex_src_hi / name).exists() else tex_src_lo / name
        if src.exists():
            copy_if_changed(src, tex_dst_dir / name)
            print(f"[texture] {name} <- {src.relative_to(REPO_ROOT)} ({src.stat().st_size // 1024} KB)")

    # Bark textures for charred fire logs
    bark_src_dir = REPO_ROOT / "models" / "ground-og" / "texture"
    for name in ("tree_bark_39_color.png", "tree_bark_39_normal.png"):
        src = bark_src_dir / name
        if src.exists():
            copy_if_changed(src, tex_dst_dir / name)
            print(f"[texture] {name} <- {src.relative_to(REPO_ROOT)} ({src.stat().st_size // 1024} KB)")

    # 4. Vegetation & rock GLB models
    models_dst = IMPORTED / "Models"
    for rel in GLB_MODELS:
        parts = rel.split("/")
        # models/<cat>/<submodel>/mesh/<file>.glb  or  models/<cat>/mesh/<file>.glb
        if len(parts) == 2 and parts[0] == "grass_chunks_50_medium":
            src = REPO_ROOT / "models" / "grass_chunks_50_medium" / "mesh" / parts[1]
        else:
            stem = Path(parts[1]).stem
            src = REPO_ROOT / "models" / parts[0] / stem / "mesh" / parts[1]
        dst = models_dst / rel
        if src.exists():
            copy_if_changed(src, dst)
            print(f"[glb] {rel} -> {dst}")
        else:
            print(f"[warn] missing glb: {src}")

    # 4b. High-res pre-optimization GLBs (read-only LFS extraction from 665b5f5~1)
    hires_dst = IMPORTED / "Models_HighRes"
    for git_path, dst_rel in HIGHRES_LFS_MODELS:
        try:
            ptr = subprocess.check_output(
                ["git", "show", f"665b5f5~1:{git_path}"],
                cwd=REPO_ROOT,
                text=True,
                stderr=subprocess.DEVNULL,
            )
            oid_lines = [l.split(":", 1)[1].strip() for l in ptr.splitlines() if l.startswith("oid sha256:")]
            if not oid_lines:
                print(f"[skip-hires] not an LFS pointer: {git_path}")
                continue
            oid = oid_lines[0]
            blob = REPO_ROOT / ".git" / "lfs" / "objects" / oid[:2] / oid[2:4] / oid
            if not blob.exists():
                print(f"[skip-hires] LFS blob not in local cache: {git_path} ({oid[:12]})")
                continue
            dst = hires_dst / dst_rel
            copy_if_changed(blob, dst)
            print(f"[hires-glb] {dst_rel} <- LFS {oid[:12]} ({dst.stat().st_size // 1024} KB)")
        except Exception as exc:
            print(f"[skip-hires] {git_path}: {exc}")

    # 5. Robot STLs -> axis-aligned OBJs + DAE copies
    robots_dst = IMPORTED / "Robots"
    for name in ROBOT_STLS:
        src = REPO_ROOT / "meshes" / name
        dst = robots_dst / f"{src.stem}.obj"
        if src.exists():
            tris = convert_stl_to_unity_obj(src, dst)
            print(f"[stl->obj] {name} -> {dst.name} ({tris} tris, {dst.stat().st_size // 1024} KB)")
        else:
            print(f"[warn] missing stl: {src}")

    for name in ROBOT_DAES:
        src = REPO_ROOT / "meshes" / name
        dst = robots_dst / name
        if src.exists():
            copy_if_changed(src, dst)
            print(f"[dae] {name} -> {dst.name}")
        else:
            print(f"[warn] missing dae: {src}")

    print("[done] Asset sync complete.")


if __name__ == "__main__":
    main()
