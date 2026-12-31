#!/usr/bin/env python3
"""
Export Gazebo SDF worlds (worlds/*.world) and robot track parameters
(urdf/bunker.xacro, urdf/vl400.xacro) into Unity-friendly JSON manifests under
unity/Assets/StreamingAssets/.

Usage:
    python3 scripts/export_unity_manifests.py
"""
import json
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
WORLDS_DIR = REPO_ROOT / "worlds"
MODELS_DIR = REPO_ROOT / "models"
URDF_DIR = REPO_ROOT / "urdf"
OUT_WORLDS_DIR = REPO_ROOT / "unity" / "Assets" / "StreamingAssets" / "Worlds"
OUT_ROBOTS_DIR = REPO_ROOT / "unity" / "Assets" / "StreamingAssets" / "Robots"

SPAWN_POSES = {
    "forest_ground-50-easy.world":   [0.0, 20.0, 4.1],
    "forest_ground-50-medium.world": [0.0, 20.0, 4.9],
    "forest_ground-50-hard.world":   [0.0, 20.0, 5.6],
    "forest_ground-100-easy.world":  [0.0, 20.0, 4.1],
    "forest_ground-100-medium.world":[0.0, 20.0, 4.9],
    "forest_ground-100-hard.world":  [0.0, 20.0, 5.6],
    "forest_ground-200-easy.world":  [0.0, 40.0, 4.6],
    "forest_ground-200-medium.world":[0.0, 40.0, 5.1],
    "forest_ground-200-hard.world":  [0.0, 40.0, 5.7],
}


def parse_floats(text, expected, default):
    if not text:
        return list(default)
    vals = [float(v) for v in text.strip().split()]
    if len(vals) < expected:
        return list(default)
    return vals[:expected]


def resolve_model_uri(uri: str, base_dir: Path | None = None) -> str:
    if uri.startswith("model://"):
        rel = uri[len("model://"):]
        return f"models/{rel}"
    if base_dir is not None:
        resolved = (base_dir / uri).resolve()
        try:
            return resolved.relative_to(REPO_ROOT).as_posix()
        except ValueError:
            return resolved.as_posix()
    return uri


def parse_model_sdf(model_dir: Path, cache: dict) -> dict:
    key = model_dir.resolve().as_posix()
    if key in cache:
        return cache[key]

    sdf_path = model_dir / "model.sdf"
    info = {
        "static": True,
        "visuals": [],
        "collisions": [],
    }
    if not sdf_path.exists():
        cache[key] = info
        return info

    root = ET.parse(sdf_path).getroot()
    model = root.find("model")
    if model is None:
        cache[key] = info
        return info

    static_text = model.findtext("static", "true").strip().lower()
    info["static"] = static_text in ("true", "1")

    for link in model.findall("link"):
        link_pose = parse_floats(link.findtext("pose"), 6, [0, 0, 0, 0, 0, 0])

        for vis in link.findall("visual"):
            vis_entry = {
                "name": vis.attrib.get("name", "visual"),
                "pose": parse_floats(vis.findtext("pose"), 6, link_pose),
                "castShadows": vis.findtext("cast_shadows", "true").strip().lower() in ("true", "1"),
                "meshUri": "",
                "albedoMap": "",
                "normalMap": "",
            }
            mesh_uri = vis.findtext("./geometry/mesh/uri")
            if mesh_uri:
                vis_entry["meshUri"] = resolve_model_uri(mesh_uri.strip(), model_dir)
            albedo = vis.findtext("./material/pbr/metal/albedo_map")
            if albedo:
                vis_entry["albedoMap"] = resolve_model_uri(albedo.strip(), model_dir)
            normal = vis.findtext("./material/pbr/metal/normal_map")
            if normal:
                vis_entry["normalMap"] = resolve_model_uri(normal.strip(), model_dir)
            info["visuals"].append(vis_entry)

        for col in link.findall("collision"):
            col_entry = {
                "name": col.attrib.get("name", "collision"),
                "pose": parse_floats(col.findtext("pose"), 6, link_pose),
                "shape": "",
                "size": [0.0, 0.0, 0.0],
                "radius": 0.0,
                "length": 0.0,
                "meshUri": "",
                "mu": 1.0,
                "mu2": 1.0,
            }
            geom = col.find("geometry")
            if geom is not None:
                box = geom.find("box")
                cyl = geom.find("cylinder")
                sph = geom.find("sphere")
                mesh = geom.find("mesh")
                if box is not None:
                    col_entry["shape"] = "box"
                    col_entry["size"] = parse_floats(box.findtext("size"), 3, [1, 1, 1])
                elif cyl is not None:
                    col_entry["shape"] = "cylinder"
                    col_entry["radius"] = float(cyl.findtext("radius", "0.5"))
                    col_entry["length"] = float(cyl.findtext("length", "1.0"))
                elif sph is not None:
                    col_entry["shape"] = "sphere"
                    col_entry["radius"] = float(sph.findtext("radius", "0.5"))
                elif mesh is not None:
                    col_entry["shape"] = "mesh"
                    uri = mesh.findtext("uri")
                    if uri:
                        col_entry["meshUri"] = resolve_model_uri(uri.strip(), model_dir)

            mu = col.findtext("./surface/friction/ode/mu")
            mu2 = col.findtext("./surface/friction/ode/mu2")
            if mu:
                col_entry["mu"] = float(mu)
            if mu2:
                col_entry["mu2"] = float(mu2)
            info["collisions"].append(col_entry)

    cache[key] = info
    return info


def export_world(world_path: Path, model_cache: dict) -> tuple[str, int, list[str]]:
    root = ET.parse(world_path).getroot()
    world = root.find("world")
    if world is None:
        raise ValueError(f"No <world> tag in {world_path}")

    world_name = world.attrib.get("name", world_path.stem)
    gravity = parse_floats(world.findtext("gravity"), 3, [0.0, 0.0, -9.8])
    mag_field = parse_floats(world.findtext("magnetic_field"), 3, [5.5645e-6, 22.8758e-6, -42.3884e-6])

    sc = world.find("spherical_coordinates")
    spherical = {
        "surfaceModel": sc.findtext("surface_model", "EARTH_WGS84") if sc is not None else "EARTH_WGS84",
        "latitudeDeg": float(sc.findtext("latitude_deg", "40.191740")) if sc is not None else 40.191740,
        "longitudeDeg": float(sc.findtext("longitude_deg", "-8.415919")) if sc is not None else -8.415919,
        "elevationM": float(sc.findtext("elevation", "0")) if sc is not None else 0.0,
        "headingDeg": float(sc.findtext("heading_deg", "0")) if sc is not None else 0.0,
    }

    missing_models = []
    includes = []
    for inc in world.findall("include"):
        uri = inc.findtext("uri", "").strip()
        name = inc.findtext("name", "").strip()
        pose = parse_floats(inc.findtext("pose"), 6, [0, 0, 0, 0, 0, 0])
        scale = parse_floats(inc.findtext("scale"), 3, [1, 1, 1])

        rel = uri[len("model://"):] if uri.startswith("model://") else uri
        model_dir = MODELS_DIR / rel
        if not model_dir.exists():
            missing_models.append(f"{world_path.name}: {uri}")
            model_info = {"static": True, "visuals": [], "collisions": []}
        else:
            model_info = parse_model_sdf(model_dir, model_cache)

        includes.append({
            "name": name or rel.replace("/", "_"),
            "uri": uri,
            "pose": pose,
            "scale": scale,
            "isFogGenerator": "fog generator" in rel.lower(),
            "isStatic": model_info["static"],
            "visuals": model_info["visuals"],
            "collisions": model_info["collisions"],
        })

    spawn = SPAWN_POSES.get(world_path.name, [0.0, 0.0, 0.5])
    manifest = {
        "worldName": world_name,
        "sourceFile": f"worlds/{world_path.name}",
        "physicsStepSeconds": 0.004,
        "gravityRos": gravity,
        "magneticFieldRosTesla": mag_field,
        "sphericalCoordinates": spherical,
        "defaultSpawnPosRos": spawn,
        "includes": includes,
    }

    out_path = OUT_WORLDS_DIR / f"{world_name}.json"
    out_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return world_name, len(includes), missing_models


def export_robots():
    OUT_ROBOTS_DIR.mkdir(parents=True, exist_ok=True)

    bunker_xacro = (URDF_DIR / "bunker.xacro").read_text(encoding="utf-8")
    m = re.search(r'name="bk_loop_poly"\s+value="([^"]+)"', bunker_xacro)
    bk_poly = m.group(1) if m else ""

    bunker = {
        "robotName": "bunker",
        "urdfXacro": "urdf/bunker.xacro",
        "spawnZOffset": -1.4,
        "massKg": 41.0,
        "tracksSeparation": 0.449,
        "tracksHeight": 0.30,
        "steeringEfficiency": 0.5,
        "maxTrackSpeed": 1.5,
        "trackFrictionMu": 1.0,
        "plateCount": 12,
        "beltOffset": 0.0,
        "loopMode": "ExplicitPolygon",
        "centerXZ": [0.2639, 0.0957],
        "polygonXZ": bk_poly,
        "lidars": [
            {
                "name": "hesai_qt128",
                "topic": "/hesai/points",
                "frameId": "hesai_lidar",
                "patternCsv": "scan_patterns/hesai_qt128_rings.csv",
                "hz": 10,
                "minRange": 0.13,
                "maxRange": 61.0,
                "noiseStddev": 0.011,
                "quantization": 0.004,
                "dualReturn": True,
            }
        ],
    }

    vl400 = {
        "robotName": "vl400",
        "urdfXacro": "urdf/vl400.xacro",
        "spawnZOffset": 0.0,
        "massKg": 1900.0,
        "tracksSeparation": 1.66,
        "tracksHeight": 0.92,
        "steeringEfficiency": 0.5,
        "maxTrackSpeed": 2.0,
        "trackFrictionMu": 2.0,
        "plateCount": 12,
        "beltOffset": 0.03,
        "loopMode": "CircleHull",
        "centerXZ": [1.105, 0.4173],
        "circles": [
            {"x": 0.555, "z": 0.501, "r": 0.46},
            {"x": 1.005, "z": 0.501, "r": 0.46},
            {"x": 1.755, "z": 0.250, "r": 0.21},
        ],
        "lidars": [
            {
                "name": "livox_hap",
                "topic": "/livox/lidar/pointcloud2",
                "rawTopic": "/livox_hap_points",
                "frameId": "livox_hap_link",
                "patternCsv": "scan_patterns/HAP.csv",
                "hz": 10,
                "samples": 45300,
                "lineCount": 4,
                "minRange": 0.5,
                "maxRange": 150.0,
            }
        ],
    }

    (OUT_ROBOTS_DIR / "bunker.json").write_text(json.dumps(bunker, indent=2), encoding="utf-8")
    (OUT_ROBOTS_DIR / "vl400.json").write_text(json.dumps(vl400, indent=2), encoding="utf-8")


def main() -> int:
    OUT_WORLDS_DIR.mkdir(parents=True, exist_ok=True)
    world_files = sorted(WORLDS_DIR.glob("*.world"))
    if not world_files:
        print(f"No .world files found in {WORLDS_DIR}", file=sys.stderr)
        return 1

    model_cache = {}
    all_missing = []
    for wf in world_files:
        name, count, missing = export_world(wf, model_cache)
        print(f"Exported {name}.json ({count} includes)")
        all_missing.extend(missing)

    export_robots()
    print("Exported bunker.json and vl400.json")

    if all_missing:
        print("Missing models:", file=sys.stderr)
        for m in all_missing:
            print(f"  - {m}", file=sys.stderr)
        return 1

    print(f"Done: {len(world_files)} world manifests, 0 missing models.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
