#!/usr/bin/env python3
"""Generate smooth high-density uniform heightfield .bytes assets for Unity from the
pre-optimization high-resolution terrain OBJs cached in Git LFS (commit 665b5f5~1).

Outputs (never modifies Gazebo models/ or worlds/):
  unity/Assets/RuggedSim/ImportedAssets/Terrains_HighRes/<name>.bytes

Binary layout (little-endian):
  int32   nx, ny
  float32 minX, maxX, minY, maxY   (ROS XY bounds)
  float32 z[ny * nx]               (row-major heights in ROS Z)
"""
from pathlib import Path
import struct
import subprocess
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = REPO_ROOT / "unity" / "Assets" / "RuggedSim" / "ImportedAssets" / "Terrains_HighRes"

TERRAIN_SPECS = [
    ("ground-50-easy", 320),
    ("ground-50-medium", 320),
    ("ground-50-hard", 320),
    ("ground-100-easy", 400),
    ("ground-100-medium", 400),
    ("ground-100-hard", 400),
    ("ground-200-easy", 450),
    ("ground-200-medium", 450),
    ("ground-200-hard", 450),
]


def load_obj_vertices(path: Path) -> np.ndarray:
    xs = []
    ys = []
    zs = []
    with open(path, "r", encoding="utf-8", errors="replace") as fin:
        for line in fin:
            if line.startswith("v "):
                parts = line.split()
                if len(parts) >= 4:
                    xs.append(float(parts[1]))
                    ys.append(float(parts[2]))
                    zs.append(float(parts[3]))
    return np.column_stack([
        np.asarray(xs, dtype=np.float32),
        np.asarray(ys, dtype=np.float32),
        np.asarray(zs, dtype=np.float32),
    ])


def get_lfs_blob(git_path: str) -> Path | None:
    try:
        ptr = subprocess.check_output(
            ["git", "show", f"665b5f5~1:{git_path}"],
            cwd=REPO_ROOT,
            text=True,
            stderr=subprocess.DEVNULL,
        )
    except subprocess.CalledProcessError:
        return None
    oid_lines = [l.split(":", 1)[1].strip() for l in ptr.splitlines() if l.startswith("oid sha256:")]
    if not oid_lines:
        return None
    oid = oid_lines[0]
    blob = REPO_ROOT / ".git" / "lfs" / "objects" / oid[:2] / oid[2:4] / oid
    return blob if blob.exists() else None


def fill_missing_cells(grid: np.ndarray, valid: np.ndarray) -> np.ndarray:
    out = grid.copy()
    mask = valid.copy()
    h, w = out.shape
    iters = 0
    while not mask.all() and iters < max(h, w) * 2:
        iters += 1
        sum_val = np.zeros_like(out)
        sum_cnt = np.zeros_like(out)

        # 4-neighbor diffusion
        for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            sy0 = max(0, -dy)
            sy1 = h - max(0, dy)
            sx0 = max(0, -dx)
            sx1 = w - max(0, dx)
            dy0 = max(0, dy)
            dy1 = h - max(0, -dy)
            dx0 = max(0, dx)
            dx1 = w - max(0, -dx)
            m = mask[sy0:sy1, sx0:sx1]
            sum_val[dy0:dy1, dx0:dx1] += np.where(m, out[sy0:sy1, sx0:sx1], 0.0)
            sum_cnt[dy0:dy1, dx0:dx1] += m.astype(np.float32)

        fillable = (~mask) & (sum_cnt > 0.0)
        if not fillable.any():
            break
        out[fillable] = sum_val[fillable] / sum_cnt[fillable]
        mask[fillable] = True
    return out


def binomial_smooth_3x3(grid: np.ndarray) -> np.ndarray:
    # Separable [1, 2, 1] / 4 pass with edge clamping
    px = np.pad(grid, ((0, 0), (1, 1)), mode="edge")
    hx = 0.25 * px[:, :-2] + 0.5 * px[:, 1:-1] + 0.25 * px[:, 2:]
    py = np.pad(hx, ((1, 1), (0, 0)), mode="edge")
    return 0.25 * py[:-2, :] + 0.5 * py[1:-1, :] + 0.25 * py[2:, :]


def sample_heightfield(z_grid: np.ndarray, min_x: float, max_x: float, min_y: float, max_y: float, pts_xy: np.ndarray) -> np.ndarray:
    ny, nx = z_grid.shape
    fx = (pts_xy[:, 0] - min_x) / max(1e-6, max_x - min_x) * (nx - 1)
    fy = (pts_xy[:, 1] - min_y) / max(1e-6, max_y - min_y) * (ny - 1)
    fx = np.clip(fx, 0.0, nx - 1.0001)
    fy = np.clip(fy, 0.0, ny - 1.0001)
    ix = fx.astype(np.int32)
    iy = fy.astype(np.int32)
    tx = fx - ix
    ty = fy - iy
    z00 = z_grid[iy, ix]
    z10 = z_grid[iy, ix + 1]
    z01 = z_grid[iy + 1, ix]
    z11 = z_grid[iy + 1, ix + 1]
    return (z00 * (1 - tx) + z10 * tx) * (1 - ty) + (z01 * (1 - tx) + z11 * tx) * ty


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print(f"{'Terrain':<18} {'Grid':<10} {'Tris':>8} {'Z range (m)':<18} {'Empty':>6} {'RMS diff':>10} {'Max diff':>10}")
    print("-" * 88)

    for name, n in TERRAIN_SPECS:
        blob = get_lfs_blob(f"models/{name}/mesh/terrain.obj")
        if blob is None:
            print(f"[skip] missing LFS blob for {name}")
            continue

        verts = load_obj_vertices(blob)
        min_x, max_x = float(verts[:, 0].min()), float(verts[:, 0].max())
        min_y, max_y = float(verts[:, 1].min()), float(verts[:, 1].max())

        ix = np.clip(np.round((verts[:, 0] - min_x) / max(1e-6, max_x - min_x) * (n - 1)).astype(np.int32), 0, n - 1)
        iy = np.clip(np.round((verts[:, 1] - min_y) / max(1e-6, max_y - min_y) * (n - 1)).astype(np.int32), 0, n - 1)
        flat_idx = iy * n + ix

        sums = np.bincount(flat_idx, weights=verts[:, 2], minlength=n * n).astype(np.float32)
        cnts = np.bincount(flat_idx, minlength=n * n).astype(np.float32)
        valid = (cnts > 0).reshape((n, n))
        grid = np.zeros((n, n), dtype=np.float32)
        nonzero = cnts > 0
        grid.ravel()[nonzero] = sums[nonzero] / cnts[nonzero]

        empty_count = int((~valid).sum())
        if empty_count > 0:
            grid = fill_missing_cells(grid, valid)

        # Light single-pass 3x3 binomial filter removes micro scan-step jitter
        grid = binomial_smooth_3x3(grid).astype(np.float32)

        # Write binary heightfield asset
        out_path = OUT_DIR / f"{name}.bytes"
        with open(out_path, "wb") as fout:
            fout.write(struct.pack("<ii4f", n, n, min_x, max_x, min_y, max_y))
            fout.write(grid.tobytes())

        # Compare alignment against current decimated Gazebo terrain OBJ
        dec_path = REPO_ROOT / "models" / name / "mesh" / "terrain.obj"
        rms_str = max_str = "n/a"
        if dec_path.exists():
            dec_v = load_obj_vertices(dec_path)
            samp_z = sample_heightfield(grid, min_x, max_x, min_y, max_y, dec_v[:, :2])
            diff = np.abs(samp_z - dec_v[:, 2])
            rms = float(np.sqrt(np.mean(diff * diff)))
            mx = float(diff.max())
            rms_str = f"{rms:.4f} m"
            max_str = f"{mx:.4f} m"

        tris = (n - 1) * (n - 1) * 2
        zmin, zmax = float(grid.min()), float(grid.max())
        print(f"{name:<18} {n}x{n:<6} {tris:>8} [{zmin:6.2f},{zmax:6.2f}]   {empty_count:>6} {rms_str:>10} {max_str:>10}")

    print("[done] High-resolution terrain heightfields written to", OUT_DIR)


if __name__ == "__main__":
    main()
