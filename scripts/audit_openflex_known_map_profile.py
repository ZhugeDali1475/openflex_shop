#!/usr/bin/env python3
"""Audit and freeze the static assets used by a known-map mission.

The command does not build a map from MuJoCo truth and does not start ROS.  It
checks that the selected profile resolves to existing static assets, hashes
them, derives the shelf viewpoints, and writes a new audit record.  The target
slot and simulator identity are deliberately absent from the output.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"
sys.path.insert(0, str(BRIDGE))

from openflex_roboos_bridge.known_map_contract import load_known_map_profile  # noqa: E402


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def audit(profile_path: Path, *, root: Path, output: Path) -> dict:
    profile = load_known_map_profile(profile_path, root=root, require_files=True)
    viewpoints = profile.build_viewpoints(root=root)
    paths = {
        "navigation_map": profile.resolve_path(profile.navigation_map_path, root=root),
        "static_scene": profile.resolve_path(profile.static_scene_path, root=root),
    }
    if profile.pointcloud_map_path is not None:
        paths["pointcloud_map"] = profile.resolve_path(profile.pointcloud_map_path, root=root)
    assets = {
        name: {"path": str(path), "sha256": sha256(path), "bytes": path.stat().st_size}
        for name, path in paths.items()
    }
    record = {
        "scope": "known_static_map_preparation_NOT_UNKNOWN_MAP_EXPLORATION",
        "profile": profile.to_dict(),
        "assets": assets,
        "viewpoints": [viewpoint.to_dict() for viewpoint in viewpoints],
        "target_pose_used": False,
        "mujoco_object_id_used": False,
        "oracle_used": False,
        "ros_started": False,
        "robot_motion_executed": False,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError(f"refusing to overwrite known-map audit: {output}")
    output.write_text(json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                      encoding="utf-8")
    return record


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, default=ROOT /
                        "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/"
                        "known_map_profile.yaml")
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args(argv)
    record = audit(arguments.profile, root=arguments.root, output=arguments.output)
    print(json.dumps({"profile_id": record["profile"]["profile_id"],
                      "assets": len(record["assets"]),
                      "viewpoints": len(record["viewpoints"]),
                      "output": str(arguments.output)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

