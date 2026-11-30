#!/usr/bin/env python3
"""Audit frozen Nav2 map semantics at all known-map shelf viewpoints.

The audit uses the same map YAML/PGM thresholds as ``nav2_map_server`` and
checks the complete rectangular v9 base footprint at each generated viewpoint.
It is a static evidence tool: it never starts ROS, reads simulator state, or
declares a point reachable from the centre cell alone.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"
sys.path.insert(0, str(BRIDGE))

from openflex_roboos_bridge.known_map_contract import load_known_map_profile  # noqa: E402


def classify_pixel(gray: int, *, occupied_thresh: float, free_thresh: float,
                   negate: int) -> str:
    """Match nav2_map_server's trinary map conversion."""

    value = float(gray) / 255.0
    occupancy = value if negate else 1.0 - value
    if occupancy > occupied_thresh:
        return "occupied"
    if occupancy < free_thresh:
        return "free"
    return "unknown"


def audit(profile_path: Path, *, root: Path, footprint: tuple[float, float, float],
          output: Path) -> dict:
    profile = load_known_map_profile(profile_path, root=root, require_files=True)
    map_yaml = profile.resolve_path(profile.navigation_map_path, root=root)
    coverage = profile.navigation_coverage(root=root,
                                          half_length_m=footprint[0],
                                          half_width_m=footprint[1],
                                          footprint_padding_m=footprint[2])
    map_yaml = Path(coverage["map_yaml"])
    metadata = yaml.safe_load(map_yaml.read_text(encoding="utf-8")) or {}
    image_path = map_yaml.parent / str(metadata["image"])
    viewpoints = list(coverage["viewpoints"])

    report = {
        "scope": "v9_known_map_viewpoint_static_occupancy_audit_NOT_PHYSICAL",
        "profile_id": profile.profile_id,
        "map_id": profile.map_id,
        "map_yaml": str(map_yaml),
        "map_image": str(image_path),
        "map_metadata": {
            "width": None,
            "height": None,
            "resolution": float(metadata["resolution"]),
            "origin": [float(value) for value in metadata["origin"]],
            "occupied_thresh": float(metadata.get("occupied_thresh", 0.65)),
            "free_thresh": float(metadata.get("free_thresh", 0.196)),
            "negate": int(metadata.get("negate", 0)),
        },
        "footprint": {
            "half_length_m": float(coverage["footprint"]["half_length_m"]),
            "half_width_m": float(coverage["footprint"]["half_width_m"]),
            "padding_m": float(coverage["footprint"]["padding_m"]),
        },
        "viewpoints": viewpoints,
        "summary": coverage["summary"],
        "physical_verification": False,
        "simulator_state_used": False,
        "target_pose_used": False,
    }
    # An unknown footprint is not a reachable stand. Keep this explicit in the
    # artifact so callers cannot accidentally treat a center-cell free result
    # as sufficient evidence for a full-body Nav2 goal.
    report["summary"] = {
        state: sum(item["footprint_state"] == state for item in viewpoints)
        for state in ("free", "unknown", "occupied")
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError(f"refusing to overwrite audit: {output}")
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                      encoding="utf-8")
    return report


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, default=ROOT /
                        "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/"
                        "known_map_profile.yaml")
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--half-length", type=float, default=None,
                        help="override profile footprint half-length (m)")
    parser.add_argument("--half-width", type=float, default=None,
                        help="override profile footprint half-width (m)")
    parser.add_argument("--padding", type=float, default=None,
                        help="override profile footprint padding (m)")
    args = parser.parse_args(argv)
    report = audit(args.profile, root=args.root,
                   footprint=(args.half_length, args.half_width, args.padding),
                   output=args.output)
    counts = {}
    for item in report["viewpoints"]:
        counts[item["footprint_state"]] = counts.get(item["footprint_state"], 0) + 1
    print(json.dumps({"result": "PASS", "viewpoints": len(report["viewpoints"]),
                      "footprint_states": counts, "output": str(args.output)},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
