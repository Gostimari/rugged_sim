#!/usr/bin/env python3
"""
Densify a forest world with additional trees, bushes, grass and rocks.

New vegetation is placed on the terrain surface (height sampled from the
ground model's collision STL), keeping clear of the robot spawn point,
existing trees, other vegetation and steep slopes. Tree/bush/rock models
use primitive collision proxies (see their model.sdf files) and grass has
no collision, so the extra instances stay cheap for the physics engine.

The generated includes live between BEGIN/END GENERATED VEGETATION
markers, so re-running the script replaces the block instead of
duplicating it. Tune density with the count arguments, e.g.:

    python3 scripts/densify_world.py worlds/forest_ground-50-medium.world \
        --trees 45 --small-frac 0.6 --saplings 20 --ferns 25 --seed 42

Vegetation kinds: trees (models/tree), fir saplings (models/fir_sapling,
Poly Haven CC0), leafy bushes (models/bush, Poly Haven didelta_spinosa CC0,
placed by --bushes/--ferns), grass tufts (models/grass_tuft, Poly Haven
grass_medium_01 CC0), rocks. Tree/bush/rock models use primitive collision
proxies and grass has none, so instances stay cheap for physics.

Note: trees are ~192k triangles and bushes ~328k each, so large counts
cost real-time factor. Grass (124 tris) and rocks (20k tris) are cheap.
"""
import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

BEGIN = "        <!-- BEGIN GENERATED VEGETATION (scripts/densify_world.py) -->"
END = "        <!-- END GENERATED VEGETATION -->"


# ------------------------------------------------------------- terrain ---
class Terrain:
    """Height and slope sampler built from a binary STL collision mesh."""

    def __init__(self, stl_path):
        dt = np.dtype([("normal", "<f4", (3,)), ("verts", "<f4", (3, 3)), ("attr", "<u2")])
        with open(stl_path, "rb") as f:
            f.read(80)
            n = int(np.fromfile(f, dtype="<u4", count=1)[0])
            data = np.fromfile(f, dtype=dt, count=n)
        self.tris = data["verts"].astype(np.float64)      # (n, 3, 3)
        self.centroids = self.tris.mean(axis=1)[:, :2]    # (n, 2)
        self.kdtree = cKDTree(self.centroids)
        print(f"terrain: {n} triangles from {stl_path}")

    @staticmethod
    def _tri_height(tri, x, y):
        """Height of a triangle's plane at (x, y), clamped to the triangle."""
        (ax, ay, az), (bx, by, bz), (cx, cy, cz) = tri
        d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(d) < 1e-12:
            return az
        w1 = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / d
        w2 = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / d
        w3 = 1.0 - w1 - w2
        w1 = min(max(w1, 0.0), 1.0)
        w2 = min(max(w2, 0.0), 1.0)
        w3 = min(max(w3, 0.0), 1.0)
        s = w1 + w2 + w3
        return (w1 * az + w2 * bz + w3 * cz) / s if s > 0 else az

    def height(self, x, y, k=8):
        """Terrain height at (x, y) from the nearest triangles."""
        _, idx = self.kdtree.query([x, y], k=k)
        best_z, best_d = 0.0, 1e18
        for i in np.atleast_1d(idx):
            d = float(np.hypot(*(self.centroids[i] - (x, y))))
            if d < best_d:
                best_d = d
                best_z = self._tri_height(self.tris[i], x, y)
        return best_z

    def slope_deg(self, x, y, d=0.75):
        hx = self.height(x + d, y) - self.height(x - d, y)
        hy = self.height(x, y + d) - self.height(x, y - d)
        return math.degrees(math.atan(math.hypot(hx, hy) / (2 * d)))


# ------------------------------------------------------------ placement ---
def parse_existing_trees(world_text):
    """(x, y, z) of every existing model://tree/tree include."""
    pts = []
    for m in re.finditer(
        r"<uri>model://tree/tree</uri>.*?<pose>\s*([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)",
        world_text, re.S,
    ):
        pts.append((float(m.group(1)), float(m.group(2)), float(m.group(3))))
    return pts


def far_enough(x, y, pts, d):
    return all((x - px) ** 2 + (y - py) ** 2 >= d * d for px, py in pts)


def place(rng, terrain, count, rules, existing_trees, placed, bounds, max_tries=400):
    """Rejection-sample `count` positions satisfying `rules`.

    rules: dict with keys min_existing, min_same, min_other (list of
    (points, dist)), spawn (x, y, r), origin_r, max_slope, sink,
    scale_fn, tilt.
    """
    out = []
    tries = 0
    while len(out) < count and tries < count * max_tries:
        tries += 1
        x = rng.uniform(-bounds, bounds)
        y = rng.uniform(-bounds, bounds)
        sx, sy, sr = rules["spawn"]
        if (x - sx) ** 2 + (y - sy) ** 2 < sr * sr:
            continue
        if x * x + y * y < rules["origin_r"] ** 2:
            continue
        if not far_enough(x, y, existing_trees, rules["min_existing"]):
            continue
        if not far_enough(x, y, [p[:2] for p in placed.get("tree", [])], rules.get("min_tree", 0)):
            continue
        if not far_enough(x, y, [p[:2] for p in out], rules["min_same"]):
            continue
        ok = True
        for pts, d in rules.get("min_other", []):
            if not far_enough(x, y, pts, d):
                ok = False
                break
        if not ok:
            continue
        if rules["max_slope"] is not None and terrain.slope_deg(x, y) > rules["max_slope"]:
            continue
        z = terrain.height(x, y) - rules["sink"]
        scale = rules["scale_fn"](rng)
        roll = float(np.clip(rng.normal(0, rules["tilt"]), -2 * rules["tilt"], 2 * rules["tilt"]))
        pitch = float(np.clip(rng.normal(0, rules["tilt"]), -2 * rules["tilt"], 2 * rules["tilt"]))
        yaw = float(rng.uniform(0, 2 * math.pi))
        out.append((x, y, z, roll, pitch, yaw, scale))
    if len(out) < count:
        print(f"  warning: only placed {len(out)}/{count} (spacing rules too tight?)")
    return out


def include_block(uri, name, p, indent="        "):
    x, y, z, roll, pitch, yaw, scale = p
    return (
        f"{indent}<include>\n"
        f"{indent}    <uri>{uri}</uri>\n"
        f"{indent}    <name>{name}</name>\n"
        f"{indent}    <pose>{x:.4f} {y:.4f} {z:.4f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>\n"
        f"{indent}    <scale>{scale:.3f} {scale:.3f} {scale:.3f}</scale>\n"
        f"{indent}</include>\n"
    )


# ----------------------------------------------------------------- main ---
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("world", help="path to the .world file to modify")
    ap.add_argument("--trees", type=int, default=35)
    ap.add_argument("--saplings", type=int, default=0,
                    help="Poly Haven fir saplings (models/fir_sapling/)")
    ap.add_argument("--ferns", "--bushes", dest="bushes", type=int, default=12,
                    help="leafy bushes (models/bush/, Poly Haven didelta_spinosa)")
    ap.add_argument("--bush-scale", type=float, nargs=2, default=(0.6, 1.1),
                    metavar=("MIN", "MAX"), help="bush scale range (default 0.6 1.1)")
    ap.add_argument("--grass", type=int, default=50)
    ap.add_argument("--rocks", type=int, default=10)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--small-frac", type=float, default=0.4,
                    help="fraction of new trees that are small/young (scale 0.45-0.70)")
    ap.add_argument("--spawn-x", type=float, default=0.0)
    ap.add_argument("--spawn-y", type=float, default=20.0)
    ap.add_argument("--spawn-r", type=float, default=6.0,
                    help="clearing radius around the robot spawn")
    ap.add_argument("--bounds", type=float, default=23.5,
                    help="placement limit (+/- m) inside the map edges")
    args = ap.parse_args()

    world_path = Path(args.world)
    repo = Path(__file__).resolve().parent.parent
    text = world_path.read_text()

    # Ground model -> collision STL for height sampling.
    m = re.search(r"<uri>model://(ground-[\w-]+)</uri>", text)
    if not m:
        sys.exit("no ground model include found in world file")
    stl = repo / "models" / m.group(1) / "mesh" / "terrain.stl"
    terrain = Terrain(stl)

    # Existing trees are parsed OUTSIDE the generated block, so re-runs
    # don't treat the previous generation as obstacles.
    parse_text = text
    if BEGIN in text:
        pre, rest = text.split(BEGIN, 1)
        _, post = rest.split(END, 1)
        parse_text = pre + post
    existing = parse_existing_trees(parse_text)
    print(f"existing trees: {len(existing)}")
    # Sanity: sampled terrain height should match the z of existing trees.
    for x, y, z in existing[:5]:
        print(f"  check tree at ({x:7.2f},{y:7.2f}): include z={z:.2f} "
              f"sampled z={terrain.height(x, y):.2f}")

    rng = np.random.default_rng(args.seed)
    spawn = (args.spawn_x, args.spawn_y, args.spawn_r)
    placed = {}

    # Deterministic size mix: exactly round(trees * small_frac) small trees,
    # the rest split 2:1 medium:large, shuffled so sizes mix spatially.
    n_small = round(args.trees * args.small_frac)
    n_rest = args.trees - n_small
    n_med = round(n_rest * 2.0 / 3.0)
    classes = (["small"] * n_small + ["medium"] * n_med
               + ["large"] * (n_rest - n_med))
    rng.shuffle(classes)

    def tree_scale(r):
        cls = classes.pop(0) if classes else "medium"
        if cls == "small":
            return float(r.uniform(0.45, 0.70))   # young/small trees
        if cls == "medium":
            return float(r.uniform(0.80, 1.10))
        return float(r.uniform(1.20, 1.60))

    specs = [
        ("tree", ["model://tree/tree"], args.trees, 101, dict(
            min_existing=4.0, min_same=4.5, min_tree=4.5, min_other=[],
            spawn=spawn, origin_r=3.5, max_slope=30.0, sink=0.25,
            scale_fn=tree_scale, tilt=0.03)),
        ("sapling", ["model://fir_sapling/fir_sapling_a",
                     "model://fir_sapling/fir_sapling_b",
                     "model://fir_sapling/fir_sapling_c"], args.saplings, 1, dict(
            min_existing=1.5, min_same=1.2, min_tree=1.5, min_other=[],
            spawn=(spawn[0], spawn[1], 5.0), origin_r=2.0, max_slope=30.0, sink=0.05,
            scale_fn=lambda r: float(r.uniform(0.8, 1.4)), tilt=0.04)),
        ("bush", ["model://bush/bush_large", "model://bush/bush_medium",
                  "model://bush/bush_small"], args.bushes, 1, dict(
            min_existing=2.0, min_same=2.5, min_tree=2.0, min_other=[],
            spawn=(spawn[0], spawn[1], 5.0), origin_r=2.5, max_slope=35.0, sink=0.10,
            scale_fn=lambda r: float(r.uniform(*args.bush_scale)), tilt=0.05)),
        ("rock", ["model://rock/rock"], args.rocks, 1, dict(
            min_existing=2.5, min_same=3.0, min_tree=2.5, min_other=[],
            spawn=spawn, origin_r=3.5, max_slope=35.0, sink=0.05,
            scale_fn=lambda r: float(r.uniform(0.5, 1.4)), tilt=0.05)),
        ("grass", ["model://grass_tuft/grass_tuft_small_a",
                   "model://grass_tuft/grass_tuft_mid_a",
                   "model://grass_tuft/grass_tuft_mid_b",
                   "model://grass_tuft/grass_tuft_mid_c",
                   "model://grass_tuft/grass_tuft_large_a",
                   "model://grass_tuft/grass_tuft_large_b",
                   "model://grass_tuft/grass_tuft_tall_a",
                   "model://grass_tuft/grass_tuft_tall_b"], args.grass, 1, dict(
            min_existing=0.4, min_same=0.5, min_tree=0.4, min_other=[],
            spawn=(spawn[0], spawn[1], 2.0), origin_r=1.0, max_slope=None, sink=0.01,
            scale_fn=lambda r: float(r.uniform(0.8, 1.6)), tilt=0.08)),
    ]

    blocks = []
    for kind, uris, count, start, rules in specs:
        if count <= 0:
            continue
        # keep clear of already-placed kinds
        rules = dict(rules)
        others = []
        for other_kind, d in (("sapling", 0.6), ("rock", 1.0), ("bush", 0.8)):
            if other_kind in placed and kind != other_kind:
                others.append(([p[:2] for p in placed[other_kind]], d))
        rules["min_other"] = others
        pts = place(rng, terrain, count, rules, [(x, y) for x, y, _ in existing],
                    placed, args.bounds)
        placed[kind] = pts
        for i, p in enumerate(pts):
            uri = uris[i % len(uris)]  # round-robin over variants
            blocks.append(include_block(uri, f"{kind}_{start + i}", p))
        zs = [p[2] for p in pts]
        print(f"{kind}: placed {len(pts)}"
              + (f" (z {min(zs):.2f}..{max(zs):.2f})" if zs else ""))

    block = BEGIN + "\n" + "".join(blocks) + END + "\n"

    # Replace an existing generated block, or insert before the fog include.
    if BEGIN in text:
        pre, rest = text.split(BEGIN, 1)
        _, post = rest.split(END, 1)
        text = pre + block + post.lstrip("\n")
    else:
        fog = text.find('model://Fog Generator')
        if fog != -1:
            ins = text.rfind("<include>", 0, fog)
            ins = text.rfind("\n", 0, ins) + 1
        else:
            ins = text.rfind("</world>")
        text = text[:ins] + block + "\n" + text[ins:]

    world_path.write_text(text)
    print(f"wrote {world_path} ({len(blocks)} new includes)")


if __name__ == "__main__":
    main()
