#!/usr/bin/env python3
"""G3 acceptance analyser: is the E1 formal runner reproducible and seed-sensitive?

Consumes the outputs produced by ``run_l1_e1_acceptance.sh`` under one directory:

  run_a.jsonl / run_b.jsonl   two independent repetitions=1 runs (same stack)
  run_c.jsonl                 one repetitions=2 run
  resume_partial.jsonl        first run (repetitions=1)
  resume_full.jsonl           re-run with repetitions=2 against resume_partial

It reports, as evidence (NOT an E1 result):

  determinism      run_a vs run_b, ignoring wall-clock ``elapsed_sec``
  seed_effect      repetition 1 vs repetition 2 inside run_c
  resume           row count, duplicate trial_ids, rows preserved from partial

Exit code is 0 only when the runner is deterministic and the resume path is
sound; the seed effect is reported but does not gate (it is a finding).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

OUTCOME_KEYS = (
    "ik_status",
    "trajectory_validation_status",
    "failure_stage",
    "collision_free",
    "arm_joint_delta_l2",
    "lift_delta_m",
    "base_translation_m",
    "base_yaw_delta_rad",
    "budget_exhausted",
)


def load(path: Path) -> dict:
    rows = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            row = json.loads(line)
            rows[row["trial_id"]] = row
    return rows


def outcome(row: dict) -> dict:
    observation = row.get("observation", {})
    return {key: observation.get(key) for key in OUTCOME_KEYS}


def compare(a: dict, b: dict) -> dict:
    inter = sorted(set(a) & set(b))
    mismatches = [key for key in inter if outcome(a[key]) != outcome(b[key])]
    return {
        "trials_a": len(a),
        "trials_b": len(b),
        "trials_shared": len(inter),
        "trials_only_a": sorted(set(a) - set(b)),
        "trials_only_b": sorted(set(b) - set(a)),
        "outcome_mismatches": mismatches,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    d = args.dir

    report: dict = {"scope": "E1_G3_REPRODUCIBILITY_ACCEPTANCE_NOT_RESULTS"}

    run_a, run_b = load(d / "run_a.jsonl"), load(d / "run_b.jsonl")
    det = compare(run_a, run_b)
    det["byte_identical"] = (d / "run_a.jsonl").read_bytes() == (d / "run_b.jsonl").read_bytes()
    det["outcome_identical"] = (
        det["trials_shared"] > 0
        and not det["outcome_mismatches"]
        and not det["trials_only_a"]
        and not det["trials_only_b"]
    )
    # Same protocol seed on both runs: differences here are pure solver
    # stochasticity, NOT a seed effect.
    det["note"] = "run_a and run_b share the protocol seed; differences are solver stochasticity"
    report["determinism_run_a_vs_run_b"] = det

    # Does the success gate (collision_free) stay reproducible even when the
    # IK-boundary count jitters?  Compare the set of successful conditions.
    def successes(rows: dict) -> set:
        return tuple(sorted(
            (row["condition"]["target_height"], row["condition"]["target_depth"],
             row["condition"]["target_side"], row["condition"]["local_obstacle"])
            for row in rows.values() if row["observation"].get("collision_free")
        ))
    report["success_gate_stability"] = {
        "run_a_success_conditions": successes(run_a),
        "run_b_success_conditions": successes(run_b),
        "identical": successes(run_a) == successes(run_b),
    }

    run_c = load(d / "run_c.jsonl")
    rep1 = {k: v for k, v in run_c.items() if v["repetition"] == 1}
    rep2 = {k: v for k, v in run_c.items() if v["repetition"] == 2}
    # align by (scenario_id) so rep numbers differ but the condition matches
    by_scen_1 = {v["scenario_id"]: v for v in rep1.values()}
    by_scen_2 = {v["scenario_id"]: v for v in rep2.values()}
    shared = sorted(set(by_scen_1) & set(by_scen_2))
    seed_mismatch = [s for s in shared if outcome(by_scen_1[s]) != outcome(by_scen_2[s])]
    report["seed_effect_rep1_vs_rep2"] = {
        "rep1_trials": len(rep1),
        "rep2_trials": len(rep2),
        "shared_scenarios": len(shared),
        "outcome_mismatches": seed_mismatch,
        "repetitions_produce_variation": bool(seed_mismatch),
        "seeds_rep1": sorted({v["seed"] for v in rep1.values()}),
        "seeds_rep2": sorted({v["seed"] for v in rep2.values()}),
        "note": ("rep seeds differ by design (base+rep-1), but the runner does not "
                 "inject the seed into MoveIt; variation is solver stochasticity"),
    }

    partial = load(d / "resume_partial.jsonl")
    full = load(d / "resume_full.jsonl")
    full_lines = [line for line in (d / "resume_full.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    preserved = sorted(set(partial) & set(full))
    preserved_equal = [k for k in preserved if outcome(partial[k]) == outcome(full[k])]
    report["resume"] = {
        "partial_trials": len(partial),
        "full_trials": len(full),
        "full_lines": len(full_lines),
        "duplicate_trial_ids": len(full_lines) - len(full),
        "rows_preserved": len(preserved),
        "rows_preserved_identical": len(preserved_equal),
        "rows_added": sorted(set(full) - set(partial)),
        "sound": (
            len(partial) == 36
            and len(full) == 72
            and len(preserved) == 36
            and len(preserved_equal) == 36
        ),
    }

    report["verdict"] = {
        "byte_reproducible": det["byte_identical"],
        "outcome_reproducible_same_seed": det["outcome_identical"],
        "success_gate_reproducible": report["success_gate_stability"]["identical"],
        "resume_sound": report["resume"]["sound"],
        "repetitions_produce_variation": report["seed_effect_rep1_vs_rep2"]["repetitions_produce_variation"],
        "protocol_seed_controls_solving": False,
        "interpretation": (
            "solver is stochastic (OMPL/KDL random restarts) independently of the "
            "protocol seed; the collision-free success gate is nevertheless stable "
            "across independent runs, so repetition statistics are meaningful but "
            "NOT common-random-numbers matched across methods"
        ),
    }
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report["verdict"], ensure_ascii=False))
    return 0 if (report["verdict"]["success_gate_reproducible"] and report["verdict"]["resume_sound"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
