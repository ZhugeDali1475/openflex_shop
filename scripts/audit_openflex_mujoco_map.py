#!/usr/bin/env python3
"""Audit a saved MuJoCo LiDAR map and its Nav2 conversion."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import re

import yaml


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def pcd_points(path: Path) -> int:
    header = []
    with path.open("rb") as stream:
        for _ in range(64):
            line = stream.readline()
            if not line:
                break
            decoded = line.decode("ascii", errors="ignore").strip()
            header.append(decoded)
            if decoded.startswith("DATA "):
                break
    values = {}
    for line in header:
        parts = line.split()
        if len(parts) >= 2 and parts[0] in {"POINTS", "WIDTH", "HEIGHT"}:
            try:
                values[parts[0]] = int(parts[1])
            except ValueError:
                pass
    points = values.get("POINTS")
    if points is None:
        points = values.get("WIDTH", 0) * values.get("HEIGHT", 0)
    if points <= 0:
        raise ValueError(f"PCD has no positive point count: {path}")
    return points


def pgm_dimensions(path: Path) -> tuple[int, int]:
    """Read the binary/text PGM dimensions without loading the image."""

    tokens = []
    with path.open("rb") as stream:
        while len(tokens) < 4:
            line = stream.readline()
            if not line:
                break
            decoded = line.decode("ascii", errors="ignore").strip()
            if not decoded or decoded.startswith("#"):
                continue
            tokens.extend(decoded.split())
    if len(tokens) < 4 or tokens[0] not in {"P2", "P5"}:
        raise ValueError("map image is not a supported PGM")
    width, height = int(tokens[1]), int(tokens[2])
    if width <= 0 or height <= 0:
        raise ValueError("map image dimensions must be positive")
    return width, height


def audit(map3d: Path, map2d: Path, *, run_report: Path | None = None) -> dict:
    pcd = map3d / "map.pcd"
    poses = map3d / "poses.txt"
    map_yaml = map2d / "map.yaml"
    if not pcd.is_file() or not poses.is_file() or not map_yaml.is_file():
        raise FileNotFoundError("expected map.pcd, poses.txt and map.yaml")
    document = yaml.safe_load(map_yaml.read_text(encoding="utf-8")) or {}
    image_name = document.get("image")
    if not isinstance(image_name, str) or not (map2d / image_name).is_file():
        raise ValueError("map.yaml image does not resolve to a file")
    grid_width, grid_height = pgm_dimensions(map2d / image_name)
    if grid_width * grid_height > 25_000_000:
        raise ValueError("map image is implausibly large; reject divergent pose output")
    pose_lines = [line for line in poses.read_text(encoding="utf-8").splitlines()
                  if line.strip() and not line.lstrip().startswith("#")]
    if not pose_lines:
        raise ValueError("poses.txt has no keyframes")
    for line in pose_lines:
        if len(line.split()) < 8:
            raise ValueError("poses.txt contains an incomplete keyframe")
    files = [pcd, poses, map_yaml, map2d / image_name]
    report = {
        "scope": "mujoco_sensor_only_frozen_map_NOT_PHYSICAL",
        "map_3d": str(map3d),
        "map_2d": str(map2d),
        "pcd_points": pcd_points(pcd),
        "keyframes": len(pose_lines),
        "map_yaml": document,
        "grid_width": grid_width,
        "grid_height": grid_height,
        "files": {str(path.relative_to(map3d.parent.parent)): {
            "sha256": sha256(path), "bytes": path.stat().st_size} for path in files},
        "target_pose_used": False,
        "sim_object_identity_used": False,
        "oracle_used": False,
        "physical_verification": False,
        "robot_motion_executed": True,
    }
    if run_report is not None:
        report["collection_report"] = json.loads(run_report.read_text(encoding="utf-8"))
    encoded = json.dumps(report, ensure_ascii=False)
    forbidden = re.compile(r"(?:thesis_item|mujoco_object_id|object_nominal_pose|nominal_pose)", re.I)
    if forbidden.search(encoded):
        raise ValueError("map audit contains a simulator target identity or nominal pose")
    manifest = map3d / "map_manifest.json"
    if manifest.exists():
        raise FileExistsError(f"refusing to overwrite {manifest}")
    manifest.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return report


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-3d", type=Path, required=True)
    parser.add_argument("--map-2d", type=Path, required=True)
    parser.add_argument("--run-report", type=Path)
    arguments = parser.parse_args(argv)
    report = audit(arguments.map_3d, arguments.map_2d, run_report=arguments.run_report)
    print(json.dumps({"result": "PASS", "pcd_points": report["pcd_points"],
                      "keyframes": report["keyframes"],
                      "manifest": str(arguments.map_3d / "map_manifest.json")}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

