#!/usr/bin/env python3
"""G4 feasibility gate: is the corrected E1 outcome a geometric degeneracy?

Reads the G1 scene-effect diagnostics and decomposes each method's 36 frozen
conditions into:

  reachable       IK succeeds with collision checking OFF and no world scene;
  constrained_ok  IK succeeds with collision checking ON *and* the frozen
                  shelf/local-obstacle scene applied;
  blocked         reachable but blocked once the collision scene is applied;
  planned_ok      a plan-only path was produced inside the frozen scene.

If ``constrained_ok`` or ``planned_ok`` is non-zero for a method, genuine
collision-free feasible solutions exist, so a low E1 success rate is an honest
"hard task" result rather than a degenerate/unreachable geometry.  Evidence
only; not an E1 result.
"""

from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path

METHODS = (
    "hierarchical_routed",
    "hierarchical_no_route",
    "hierarchical_no_analytic_correction",
    "direct_full_space",
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diagnosis-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    report: dict = {"scope": "E1_G4_FEASIBILITY_GATE_NOT_RESULTS", "methods": {}}
    exposed = False
    for name in METHODS:
        path = args.diagnosis_dir / f"scene_effect_{name}.json"
        if not path.exists():
            report["methods"][name] = {"present": False}
            continue
        rows = json.loads(path.read_text(encoding="utf-8"))["rows"]
        reach = [r for r in rows if r["reach_ik"] == "success"]
        scene_ok = [r for r in rows if r["scene_ik"] == "success"]
        planned_ok = [r for r in rows if r["scene_plan"] == "success"]
        blocked = [r["index"] for r in reach if r["scene_ik"] != "success"]
        feasible = bool(scene_ok or planned_ok)
        exposed = exposed or feasible
        report["methods"][name] = {
            "present": True,
            "conditions": len(rows),
            "reachable": len(reach),
            "constrained_ok": len(scene_ok),
            "planned_ok": len(planned_ok),
            "blocked_by_collision_scene": len(blocked),
            "genuine_collision_free_solution_exists": feasible,
            "constrained_ok_conditions": [
                {"index": r["index"], "height": r["height"], "depth": r["depth"],
                 "side": r["side"], "obstacle": r["obstacle"]}
                for r in scene_ok
            ],
        }
    report["verdict"] = {
        "any_method_has_collision_free_solution": exposed,
        "interpretation": (
            "low E1 success is a hard-task result, not degenerate geometry"
            if exposed else
            "no collision-free feasible solution found; verify scene/target geometry"
        ),
    }
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report["verdict"], ensure_ascii=False))
    return 0 if exposed else 1


if __name__ == "__main__":
    raise SystemExit(main())
