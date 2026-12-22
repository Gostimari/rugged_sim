#!/usr/bin/env python3
"""
Prepare a Poly Haven glTF vegetation asset for gz-sim.

Poly Haven glTF downloads are Y-up, multi-variant (several root nodes side
by side) and reference external .bin/texture files. gz-sim models in this
repo are Z-up, single-variant, self-contained .glb (see models/tree).

This tool splits each root-node variant into its own .glb, bakes a +90 deg
X rotation (Y-up -> Z-up), recenters the variant so its base sits at z=0
and it is centered on x/y, embeds the needed .bin slices and textures, and
writes one self-contained .glb per variant.

Usage:
    python3 scripts/prepare_vegetation_model.py /path/to/asset_1k.gltf \
        --out-dir /tmp/out --prefix fir_sapling

Produces <out-dir>/<prefix>_a.glb, <prefix>_b.glb, ... (one per variant,
named after the root node when available). Textures are embedded, so each
glb is fully self-contained. License of the source asset remains whatever
it was (Poly Haven assets are CC0).
"""
import argparse
import json
import struct
from pathlib import Path

import numpy as np

Q_X90 = (0.7071068, 0.0, 0.0, 0.7071068)  # +90 deg about X: +Y -> +Z


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_rot_matrix(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def node_local_matrix(n):
    if "matrix" in n:
        return np.array(n["matrix"]).reshape(4, 4).T
    M = np.eye(4)
    if "scale" in n:
        M[:3, :3] = np.diag(n["scale"])
    if "rotation" in n:
        M[:3, :3] = M[:3, :3] @ quat_rot_matrix(n["rotation"])
    if "translation" in n:
        M[:3, 3] = n["translation"]
    return M


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("gltf", help="path to the .gltf file (with .bin/textures alongside)")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--prefix", required=True, help="output file prefix")
    args = ap.parse_args()

    gltf_path = Path(args.gltf)
    base = gltf_path.parent
    g = json.loads(gltf_path.read_text())
    assert not any("sparse" in a for a in g.get("accessors", [])), "sparse accessors unsupported"

    bin_data = b""
    for b in g.get("buffers", []):
        if "uri" in b:
            bin_data += (base / b["uri"]).read_bytes()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    scene_roots = g["scenes"][g.get("scene", 0)]["nodes"]
    for root_idx in scene_roots:
        root = g["nodes"][root_idx]
        name = root.get("name", f"variant{root_idx}")
        # collect subtree node indices (depth-first)
        subtree = []
        stack = [root_idx]
        while stack:
            i = stack.pop()
            subtree.append(i)
            stack.extend(g["nodes"][i].get("children", []))

        # world matrix of the root (parents above scene root are identity)
        M_root = node_local_matrix(root)

        # gather used meshes/materials/accessors/bufferViews/images
        mesh_ids, mat_ids = [], set()
        for i in subtree:
            n = g["nodes"][i]
            if "mesh" in n:
                mesh_ids.append(n["mesh"])
                for p in g["meshes"][n["mesh"]]["primitives"]:
                    if "material" in p:
                        mat_ids.add(p["material"])
        acc_ids, bv_ids = set(), set()
        for mi in mesh_ids:
            for p in g["meshes"][mi]["primitives"]:
                for ai in list(p["attributes"].values()) + ([p["indices"]] if "indices" in p else []):
                    acc_ids.add(ai)
                    bv_ids.add(g["accessors"][ai].get("bufferView"))
        img_ids = set()
        for mi in mat_ids:
            mat = g["materials"][mi]
            pbr = mat.get("pbrMetallicRoughness", {})
            for key in ("baseColorTexture", "metallicRoughnessTexture"):
                if key in pbr:
                    img_ids.add(g["textures"][pbr[key]["index"]]["source"])
            for key in ("normalTexture", "occlusionTexture", "emissiveTexture"):
                if key in mat:
                    img_ids.add(g["textures"][mat[key]["index"]]["source"])
        for ii in img_ids:
            bv_ids.add(g["images"][ii].get("bufferView"))
        bv_ids.discard(None)

        # slice the bin: copy used bufferViews into a fresh buffer
        new_bin = bytearray()
        bv_map = {}  # old bv index -> new bv index
        new_bvs = []
        for old_i in sorted(bv_ids):
            bv = dict(g["bufferViews"][old_i])
            off = bv.get("byteOffset", 0)
            data = bin_data[off:off + bv["byteLength"]]
            while len(new_bin) % 4:
                new_bin.append(0)
            bv["byteOffset"] = len(new_bin)
            bv["buffer"] = 0
            new_bin += data
            bv_map[old_i] = len(new_bvs)
            new_bvs.append(bv)
        while len(new_bin) % 4:
            new_bin.append(0)

        # remap accessors
        acc_map = {}
        new_accs = []
        for old_i in sorted(acc_ids):
            acc = dict(g["accessors"][old_i])
            if "bufferView" in acc:
                acc["bufferView"] = bv_map[acc["bufferView"]]
            acc_map[old_i] = len(new_accs)
            new_accs.append(acc)

        # remap images (embed as bufferViews into the same buffer)
        img_map = {}
        new_imgs = []
        for old_i in sorted(img_ids):
            img = dict(g["images"][old_i])
            if "uri" in img:
                raw = (base / img["uri"]).read_bytes()
                while len(new_bin) % 4:
                    new_bin.append(0)
                new_bvs.append({"buffer": 0, "byteOffset": len(new_bin),
                                "byteLength": len(raw)})
                new_bin += raw
                img["bufferView"] = len(new_bvs) - 1
                del img["uri"]
                ext = Path(g["images"][old_i]["uri"]).suffix.lower()
                img["mimeType"] = "image/png" if ext == ".png" else "image/jpeg"
            elif "bufferView" in img:
                img["bufferView"] = bv_map[img["bufferView"]]
            img_map[old_i] = len(new_imgs)
            new_imgs.append(img)

        # remap textures / materials / meshes / nodes
        tex_map, new_texs = {}, []
        for old_i, t in enumerate(g.get("textures", [])):
            if t.get("source") in img_map:
                t = dict(t)
                t["source"] = img_map[t["source"]]
                tex_map[old_i] = len(new_texs)
                new_texs.append(t)
        mat_map, new_mats = {}, []
        for old_i in sorted(mat_ids):
            mat = json.loads(json.dumps(g["materials"][old_i]))  # deep copy
            pbr = mat.get("pbrMetallicRoughness", {})
            for key in ("baseColorTexture", "metallicRoughnessTexture"):
                if key in pbr:
                    pbr[key]["index"] = tex_map[pbr[key]["index"]]
            for key in ("normalTexture", "occlusionTexture", "emissiveTexture"):
                if key in mat:
                    mat[key]["index"] = tex_map[mat[key]["index"]]
            mat_map[old_i] = len(new_mats)
            new_mats.append(mat)
        mesh_map, new_meshes = {}, []
        for old_i in mesh_ids:
            mesh = json.loads(json.dumps(g["meshes"][old_i]))
            for p in mesh["primitives"]:
                p["attributes"] = {k: acc_map[v] for k, v in p["attributes"].items()}
                if "indices" in p:
                    p["indices"] = acc_map[p["indices"]]
                if "material" in p:
                    p["material"] = mat_map[p["material"]]
            mesh_map[old_i] = len(new_meshes)
            new_meshes.append(mesh)

        # rebuild the subtree with remapped indices, root gets the Z-up bake
        node_map = {}
        new_nodes = []
        for i in subtree:  # subtree is DFS preorder-ish; build map first
            node_map[i] = len(new_nodes)
            new_nodes.append(None)
        for i in subtree:
            n = json.loads(json.dumps(g["nodes"][i]))
            if "mesh" in n:
                n["mesh"] = mesh_map[n["mesh"]]
            if "children" in n:
                n["children"] = [node_map[c] for c in n["children"]]
            new_nodes[node_map[i]] = n
        new_root = new_nodes[node_map[root_idx]]
        # bake Y-up -> Z-up and recenter: world = T(offset) * Rx90 * M_root * v
        R = quat_rot_matrix(Q_X90)
        # bbox of the variant in rotated space: world = Rx90 * M_root * v
        mn = np.array([1e18] * 3)
        mx = np.array([-1e18] * 3)
        for i in subtree:
            n = g["nodes"][i]
            if "mesh" not in n:
                continue
            M = M_root if i == root_idx else M_root @ node_local_matrix(n)
            for p in g["meshes"][n["mesh"]]["primitives"]:
                acc = g["accessors"][p["attributes"]["POSITION"]]
                corners = np.array([[x, y, z] for x in (acc["min"][0], acc["max"][0])
                                    for y in (acc["min"][1], acc["max"][1])
                                    for z in (acc["min"][2], acc["max"][2])])
                w = (R @ (M[:3, :3] @ corners.T + M[:3, 3:4])).T
                mn = np.minimum(mn, w.min(axis=0))
                mx = np.maximum(mx, w.max(axis=0))
        center = (mn + mx) / 2.0
        offset = np.array([-center[0], -center[1], -mn[2]])
        # output root transform: T(offset) * Rx90 * M_root, as a glTF
        # (column-major) matrix so the root's original scale/rotation survives
        M_out = np.eye(4)
        M_out[:3, :3] = R @ M_root[:3, :3]
        M_out[:3, 3] = R @ M_root[:3, 3] + offset
        new_root.clear()
        new_root["matrix"] = [float(v) for v in M_out.T.flatten()]  # column-major
        if "mesh" in g["nodes"][root_idx]:
            new_root["mesh"] = mesh_map[g["nodes"][root_idx]["mesh"]]
        if "children" in g["nodes"][root_idx]:
            new_root["children"] = [node_map[c] for c in g["nodes"][root_idx]["children"]]
        new_root["name"] = name

        out = {
            "asset": g.get("asset", {"version": "2.0"}),
            "scene": 0,
            "scenes": [{"nodes": [node_map[root_idx]]}],
            "nodes": new_nodes,
            "meshes": new_meshes,
            "materials": new_mats,
            "accessors": new_accs,
            "bufferViews": new_bvs,
            "buffers": [{"byteLength": len(new_bin)}],
        }
        if new_texs:
            out["textures"] = new_texs
        if new_imgs:
            out["images"] = new_imgs
        if g.get("samplers"):
            used_samplers = sorted({t.get("sampler", 0) for t in new_texs})
            out["samplers"] = [g["samplers"][s] for s in used_samplers]
            remap = {s: i for i, s in enumerate(used_samplers)}
            for t in out["textures"]:
                if "sampler" in t:
                    t["sampler"] = remap[t["sampler"]]

        # pack glb
        js = json.dumps(out, separators=(",", ":")).encode()
        while len(js) % 4:
            js += b" "
        bin_bytes = bytes(new_bin)
        total = 12 + 8 + len(js) + 8 + len(bin_bytes)
        safe = "".join(c if c.isalnum() else "_" for c in name)
        out_path = out_dir / f"{args.prefix}_{safe}.glb"
        with open(out_path, "wb") as f:
            f.write(struct.pack("<III", 0x46546C67, 2, total))
            f.write(struct.pack("<II", len(js), 0x4E4F534A))
            f.write(js)
            f.write(struct.pack("<II", len(bin_bytes), 0x004E4942))
            f.write(bin_bytes)
        tris = sum(new_accs[p["indices"]]["count"] // 3 if "indices" in p else
                   new_accs[p["attributes"]["POSITION"]]["count"] // 3
                   for m in new_meshes for p in m["primitives"])
        print(f"{out_path.name}: {tris} tris, {out_path.stat().st_size} bytes, "
              f"bbox size={np.round(mx - mn, 2)}")


if __name__ == "__main__":
    main()
