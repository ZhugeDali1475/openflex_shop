#!/usr/bin/env python3
"""Run one frozen-v9 E1 solver strategy into ``openflex_l1_results``-compatible rows.

Unlike ``run_l1_e1_moveit_batch.py`` (which writes a per-method 36-row observation
file), this runner binds every query to its exact frozen protocol trial
(``trial_id``/``scenario_id``/``seed``/``condition``) and validates the record
with ``openflex_l1_results.validate_result`` before writing it.  It is plan-only:
no controller, base bridge, grasp executor or Oracle is started, and no motion
command is ever sent.

Method switching is owned by the MoveIt launch (``sim_moveit.launch.py``); the
``--method`` argument selects which protocol rows to emit and must match the
strategy the running ``move_group`` was launched with.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import rclpy
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import run_l1_e1_moveit_batch as batchmod  # noqa: E402  (reuse Batch + METHODS)
from openflex_l1_results import validate_result  # noqa: E402

ARM_PREFIXES = ("openarmx_left_joint", "openarmx_right_joint")


def git_revision() -> str:
    try:
        return subprocess.check_output(
            ["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True
        ).strip()
    except Exception:
        return "unknown"


def file_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else ""


def collect_versions(frozen_path: Path, protocol_path: Path, frozen: dict) -> dict:
    """Pin every artifact that determines the observed plan-only behaviour."""
    root = ROOT
    return {
        "git_revision": git_revision(),
        "frozen_manifest_sha256": file_sha256(frozen_path),
        "protocol_manifest_sha256": file_sha256(protocol_path),
        "scene_state_sha256": frozen["initial_state"]["robot_state"]["state_sha256"],
        "geometry_sha256": frozen["scene_geometry"]["geometry_sha256"],
        "sim_moveit_launch_sha256": file_sha256(
            root / "openflex_ws/src/openflex_integrated/openarmx_integrated_moveit_config/launch/sim_moveit.launch.py"
        ),
        "scene_xml_sha256": file_sha256(
            root / "local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml"
        ),
        "mujoco_v9_config_sha256": file_sha256(
            root / "openflex_ws/install_v2/openflex_thesis_mujoco/share/openflex_thesis_mujoco/config/mujoco_v9_nav2.yaml"
        ),
        "openflex_kinematics_so_sha256": file_sha256(
            root / "openflex_ws/build_v2/openarmx_integrated_moveit_config/libopenflex_kinematics.so"
        ),
    }


def frozen_index(frozen: dict) -> dict:
    return {
        (c["height"], c["depth"], c["side"], c["obstacle"]): c
        for c in frozen["conditions"]
    }


def condition_frozen_key(condition: dict) -> tuple:
    return (
        condition["target_height"],
        condition["target_depth"],
        condition["target_side"],
        condition["local_obstacle"],
    )


def motion_costs(start_positions: dict, start_base_xy_yaw: list, trajectory) -> dict:
    """Measure motion metrics from a plan-only trajectory (no execution).

    ``arm_joint_delta_l2`` is the L2 norm of the arm joint change from the
    frozen initial state to the last planned point; ``lift_delta_m`` is the
    lift-joint change; the base metrics come from the plan's
    ``base_planar_joint`` transform and are reported relative to the frozen
    base, so a plan that solves via base motion is not silently reported as
    zero base motion.
    """
    metrics = {
        "arm_joint_delta_l2": 0.0,
        "lift_delta_m": 0.0,
        "base_translation_m": 0.0,
        "base_yaw_delta_rad": 0.0,
    }
    if trajectory is None:
        return metrics
    joint = getattr(trajectory, "joint_trajectory", None)
    points = getattr(joint, "points", None) if joint else None
    if points:
        names = list(joint.joint_names)
        last = {name: float(value) for name, value in zip(names, points[-1].positions)}
        arm = [
            last[name] - float(start_positions[name])
            for name in names
            if name.startswith(ARM_PREFIXES) and name in start_positions
        ]
        metrics["arm_joint_delta_l2"] = math.sqrt(sum(delta * delta for delta in arm))
        metrics["lift_delta_m"] = abs(
            last.get("lift_joint", 0.0) - float(start_positions.get("lift_joint", 0.0))
        )
    multi = getattr(trajectory, "multi_dof_joint_trajectory", None)
    multi_points = getattr(multi, "points", None) if multi else None
    if multi_points and "base_planar_joint" in list(multi.joint_names):
        index = list(multi.joint_names).index("base_planar_joint")
        transform = multi_points[-1].transforms[index]
        dx = transform.translation.x - float(start_base_xy_yaw[0])
        dy = transform.translation.y - float(start_base_xy_yaw[1])
        metrics["base_translation_m"] = math.sqrt(dx * dx + dy * dy)
        yaw = 2.0 * math.atan2(transform.rotation.z, transform.rotation.w)
        delta = yaw - float(start_base_xy_yaw[2])
        metrics["base_yaw_delta_rad"] = abs(math.atan2(math.sin(delta), math.cos(delta)))
    return metrics


def build_row(protocol_row: dict, observation: dict, provenance: dict) -> dict:
    return {
        "trial_id": protocol_row["trial_id"],
        "experiment": protocol_row["experiment"],
        "protocol_version": protocol_row["protocol_version"],
        "condition": protocol_row["condition"],
        "repetition": protocol_row["repetition"],
        "scenario_id": protocol_row["scenario_id"],
        "seed": protocol_row["seed"],
        "status": "observed",
        "observation": observation,
        "provenance": provenance,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frozen-manifest", type=Path, required=True)
    parser.add_argument("--protocol-manifest", type=Path, required=True,
                        help="JSONL produced by audit_openflex_l1_protocol.py --manifest")
    parser.add_argument("--method", choices=sorted(batchmod.METHODS), required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--repetitions", type=int, default=10)
    parser.add_argument("--truncate", action="store_true",
                        help="overwrite an existing output instead of resuming completed trials")
    args = parser.parse_args()

    frozen = yaml.safe_load(args.frozen_manifest.read_text(encoding="utf-8"))
    frozen_by_key = frozen_index(frozen)
    start_positions = frozen["initial_state"]["robot_state"]["joint_positions"]
    start_base = frozen["initial_state"]["robot_state"]["base_planar_joint"]["xy_yaw"]
    frozen_sha = hashlib.sha256(args.frozen_manifest.read_bytes()).hexdigest()
    state_sha = frozen["initial_state"]["robot_state"]["state_sha256"]
    revision = git_revision()

    protocol_rows = [json.loads(line) for line in
                     args.protocol_manifest.read_text(encoding="utf-8").splitlines() if line.strip()]
    selected = [
        row for row in protocol_rows
        if row["experiment"].startswith("E1_")
        and row["condition"]["method"] == args.method
        and row["repetition"] <= args.repetitions
    ]
    selected.sort(key=lambda row: (row["repetition"], row["trial_id"]))
    print(f"[formal] method={args.method} rows={len(selected)} "
          f"(repetitions<={args.repetitions})", flush=True)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    versions = collect_versions(args.frozen_manifest, args.protocol_manifest, frozen)
    versions.update({"scope": "E1_FORMAL_RUN_VERSION_MANIFEST", "method": args.method,
                     "repetitions": args.repetitions, "output": str(args.output)})
    args.output.with_suffix(args.output.suffix + ".run_manifest.json").write_text(
        json.dumps(versions, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    done: set[str] = set()
    resume = args.output.exists() and not args.truncate
    if resume:
        for line in args.output.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            row = json.loads(line)
            provenance = row.get("provenance") or {}
            if (provenance.get("scene_hash") != frozen_sha
                    or provenance.get("start_state_hash") != state_sha
                    or provenance.get("code_revision") != revision):
                raise SystemExit("existing output provenance does not match this run; refusing to resume")
            done.add(row["trial_id"])
        print(f"[formal] resuming with {len(done)} completed trial(s)", flush=True)
    pending = [row for row in selected if row["trial_id"] not in done]

    rclpy.init()
    node = batchmod.Batch(frozen)
    written = 0
    try:
        node.wait_ready()
        with args.output.open("a" if resume else "w", encoding="utf-8") as stream:
            for protocol_row in pending:
                condition = protocol_row["condition"]
                frozen_condition = frozen_by_key[condition_frozen_key(condition)]
                provenance = {
                    "backend": "moveit_plan_only_openflex_ik",
                    "code_revision": revision,
                    "scene_hash": frozen_sha,
                    "start_state_hash": state_sha,
                    "seed": protocol_row["seed"],
                }
                started = time.monotonic()
                ik_status = "harness_error"
                plan_status = "not_run"
                failure_stage = "harness"
                collision_free = False
                metrics = motion_costs(start_positions, start_base, None)
                try:
                    node.apply_scene(frozen_condition)
                    ik = node.run_ik(frozen_condition)
                    if ik is None or ik.error_code.val != batchmod.MoveItErrorCodes.SUCCESS:
                        ik_status = "failure" if ik is None else f"moveit_error_{ik.error_code.val}"
                        failure_stage = "ik"
                    else:
                        ik_status = "success"
                        plan = node.run_plan(frozen_condition)
                        stages = batchmod.MoveItErrorCodes.SUCCESS
                        if plan is None:
                            plan_status = "no_result"
                            failure_stage = "plan"
                        elif plan.error_code.val != stages:
                            plan_status = f"moveit_error_{plan.error_code.val}"
                            failure_stage = "plan"
                        else:
                            plan_status = "success"
                            failure_stage = "none"
                            collision_free = True
                            metrics = motion_costs(
                                start_positions, start_base, plan.planned_trajectory
                            )
                except Exception as error:  # noqa: BLE001
                    failure_stage = "harness"
                    plan_status = f"harness_error:{type(error).__name__}"
                    ik_status = "harness_error"
                elapsed = time.monotonic() - started
                observation = {
                    "ik_status": ik_status,
                    "trajectory_validation_status": plan_status,
                    "failure_stage": failure_stage,
                    "elapsed_sec": elapsed,
                    "arm_joint_delta_l2": metrics["arm_joint_delta_l2"],
                    "lift_delta_m": metrics["lift_delta_m"],
                    "base_translation_m": metrics["base_translation_m"],
                    "base_yaw_delta_rad": metrics["base_yaw_delta_rad"],
                    "collision_free": collision_free,
                    "budget_exhausted": elapsed > float(frozen["common_execution_contract"]["budget"]["wall_time_sec"]),
                }
                row = build_row(protocol_row, observation, provenance)
                validate_result(row, protocol_row)
                stream.write(json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n")
                stream.flush()
                written += 1
                if written % 12 == 0:
                    print(f"[formal] {written}/{len(pending)} written", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    summary = {"scope": "E1_FORMAL_MOVEIT_PLAN_ONLY", "method": args.method,
               "rows_total": len(selected), "rows_written_this_run": written,
               "rows_already_present": len(done), "output": str(args.output)}
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    return 0 if (len(done) + written) == len(selected) else 1


if __name__ == "__main__":
    raise SystemExit(main())
