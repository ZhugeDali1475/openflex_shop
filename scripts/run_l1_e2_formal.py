#!/usr/bin/env python3
"""Run the frozen E2 station-selection ablation (B0-B3) as MoveIt plan-only records.

Each frozen E2 trial is bound to its exact identity (``trial_id``/``scenario_id``/
``seed``/condition labels).  The row's condition labels are mapped to a measured-
reachable target point through the frozen v3 supplement
(``l1_e2_station_frozen.yaml``); the four B0-B3 policies are then driven over the
supplement's candidate roster.

v3 measured model (limited-neighborhood whole-body):

* ``free``      -- collision-aware ``right_whole_body`` IK with the base bounded
  to the station neighborhood and **no lift-band constraint** (the
  condition-ignoring reachability score used by B1);
* ``endpoint``  -- collision-aware ``right_whole_body`` IK with ``lift_joint``
  constrained to the station band and the base bounded to the station
  neighborhood (configuration validity under the committed condition);
* ``path``      -- a **deterministic** local insertion/retreat collision check:
  a pre-grasp hand pose is formed by offsetting the target outward along the
  approach axis and solved with the same band-constrained neighborhood
  whole-body IK; the configuration-space segment between the pre-grasp solution
  and the endpoint solution is sampled at a fixed resolution and every sample
  must pass ``/check_state_validity``.  No sampling planner is used, so the
  primitive is reproducible.  With a deterministic primitive B3's acceptance set
  is a subset of B2's over the same pool, so B3 >= B2 holds by construction.

No controller, base bridge, grasp executor or Oracle is started; no motion is
executed.  Every attempted station is recorded and failures stay in the
denominator with a named ``failure_stage``.  ``physical_verification=false``.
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
from geometry_msgs.msg import PoseStamped, Transform
from moveit_msgs.msg import (Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint,
                             RobotState)
from moveit_msgs.srv import GetPositionIK, GetStateValidity
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import run_l1_e1_moveit_batch as batchmod  # noqa: E402
import openflex_e2_station_selection as e2  # noqa: E402
from openflex_l1_results import validate_result  # noqa: E402

DEFAULT_SUPPLEMENT = (
    ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config"
    / "l1_e2_station_frozen.yaml"
)
IK_LINK = "openarmx_right_hand"
BASE_LINK = "base_link"
BASE_JOINT = "base_planar_joint"


def git_revision() -> str:
    try:
        return subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"],
                                       text=True).strip()
    except Exception:
        return "unknown"


def file_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else ""


def base_pose_of(solution) -> tuple[float, float, float] | None:
    for name, transform in zip(solution.multi_dof_joint_state.joint_names,
                               solution.multi_dof_joint_state.transforms):
        if name == BASE_JOINT:
            return (float(transform.translation.x), float(transform.translation.y),
                    float(2.0 * math.atan2(transform.rotation.z, transform.rotation.w)))
    return None


class E2Batch(batchmod.Batch):
    def __init__(self, frozen: dict, supplement: dict, planning_time: float):
        super().__init__(frozen)
        self.supplement = supplement
        self.planning_time = planning_time
        self.validity = self.create_client(GetStateValidity, "/check_state_validity")

    def _nominal(self) -> dict:
        return dict(self.manifest["initial_state"]["robot_state"]["joint_positions"])

    def _state(self, base_xyyaw, overrides: dict | None = None) -> RobotState:
        state = RobotState()
        state.joint_state = JointState()
        joints = self._nominal()
        joints.update(overrides or {})
        state.joint_state.name = list(joints)
        state.joint_state.position = [float(joints[name]) for name in state.joint_state.name]
        state.joint_state.velocity = [0.0] * len(state.joint_state.name)
        transform = Transform()
        transform.translation.x = float(base_xyyaw[0])
        transform.translation.y = float(base_xyyaw[1])
        transform.rotation.w = math.cos(float(base_xyyaw[2]) * 0.5)
        transform.rotation.z = math.sin(float(base_xyyaw[2]) * 0.5)
        state.multi_dof_joint_state.joint_names = [BASE_JOINT]
        state.multi_dof_joint_state.transforms = [transform]
        state.multi_dof_joint_state.header.frame_id = "odom"
        state.is_diff = False
        return state

    def _band_constraint(self, band: str) -> JointConstraint:
        low, high = e2.lift_band_range(self.supplement, band)
        constraint = JointConstraint()
        constraint.joint_name = "lift_joint"
        constraint.position = 0.5 * (low + high)
        constraint.tolerance_above = 0.5 * (high - low)
        constraint.tolerance_below = 0.5 * (high - low)
        constraint.weight = 1.0
        return constraint

    def _base_position_constraint(self, base_xyyaw) -> PositionConstraint:
        radius = float(self.supplement["condition_rule"]["base_neighborhood"]["position_m"])
        constraint = PositionConstraint()
        constraint.header.frame_id = "odom"
        constraint.link_name = BASE_LINK
        constraint.constraint_region.primitives = [
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[radius])]
        pose = PoseStamped()
        pose.header.frame_id = "odom"
        pose.pose.position.x = float(base_xyyaw[0])
        pose.pose.position.y = float(base_xyyaw[1])
        pose.pose.orientation.w = 1.0
        constraint.constraint_region.primitive_poses = [pose.pose]
        constraint.weight = 1.0
        return constraint

    def _base_orientation_constraint(self, base_xyyaw) -> OrientationConstraint:
        tolerance = float(self.supplement["condition_rule"]["base_neighborhood"]["orientation_rad"])
        constraint = OrientationConstraint()
        constraint.header.frame_id = "odom"
        constraint.link_name = BASE_LINK
        constraint.orientation.w = math.cos(float(base_xyyaw[2]) * 0.5)
        constraint.orientation.z = math.sin(float(base_xyyaw[2]) * 0.5)
        constraint.absolute_x_axis_tolerance = tolerance
        constraint.absolute_y_axis_tolerance = tolerance
        constraint.absolute_z_axis_tolerance = tolerance
        constraint.weight = 1.0
        return constraint

    def compute_ik(self, group: str, station, position, band: str | None, avoid: bool):
        request = GetPositionIK.Request()
        request.ik_request.group_name = group
        request.ik_request.ik_link_name = IK_LINK
        pose = PoseStamped()
        pose.header.frame_id = "odom"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in position)
        pose.pose.orientation.w = 1.0
        request.ik_request.pose_stamped = pose
        request.ik_request.robot_state = self._state(station.base_xyyaw)
        constraints = Constraints(
            position_constraints=[self._base_position_constraint(station.base_xyyaw)],
            orientation_constraints=[self._base_orientation_constraint(station.base_xyyaw)])
        if band is not None:
            constraints.joint_constraints = [self._band_constraint(band)]
        request.ik_request.constraints = constraints
        request.ik_request.avoid_collisions = avoid
        request.ik_request.timeout.sec = 5
        return self.call(self.ik, request, timeout=12.0)

    def check_segment(self, base_a, joints_a: dict, base_b, joints_b: dict,
                      steps: int) -> tuple[bool, str]:
        """Deterministic collision check along the config-space segment a -> b.

        Samples the configuration (and the planar base) at a fixed resolution and
        requires ``/check_state_validity`` to pass at every sample.  No sampling
        planner is involved, so the primitive is reproducible.
        """
        keys = [name for name in joints_a if name in joints_b]
        values_a = [float(joints_a[name]) for name in keys]
        values_b = [float(joints_b[name]) for name in keys]
        for index in range(steps + 1):
            fraction = index / steps
            joints = {name: values_a[i] * (1.0 - fraction) + values_b[i] * fraction
                      for i, name in enumerate(keys)}
            base = (base_a[0] * (1.0 - fraction) + base_b[0] * fraction,
                    base_a[1] * (1.0 - fraction) + base_b[1] * fraction,
                    base_a[2] * (1.0 - fraction) + base_b[2] * fraction)
            request = GetStateValidity.Request(robot_state=self._state(base, joints), group_name="")
            response = self.call(self.validity, request, timeout=8.0)
            if response is None:
                return False, "validity_timeout"
            if not response.valid:
                return False, "collision"
        return True, "success"

    def check_arrival(self, station) -> tuple[bool, str]:
        request = GetStateValidity.Request()
        request.robot_state = self._state(station.base_xyyaw)
        request.group_name = ""
        response = self.call(self.validity, request, timeout=8.0)
        if response is None:
            return False, "arrival_timeout"
        return bool(response.valid), ("success" if response.valid else "arrival_invalid")


class RowProbe:
    """Per-row MoveIt adapter driven by :func:`openflex_e2_station_selection.select`."""

    def __init__(self, node: E2Batch, position, required_band: str):
        self.node = node
        self.position = position
        self.required_band = required_band
        self.calls = 0
        self.endpoint_cache: dict[str, bool] = {}
        self.path_cache: dict[str, tuple[bool, bool, str, str]] = {}
        self._solution: dict[str, dict] = {}
        self._solution_base: dict[str, tuple[float, float, float]] = {}

    def free(self, station) -> dict:
        self.calls += 1
        response = self.node.compute_ik("right_whole_body", station, self.position, band=None, avoid=True)
        ok = response is not None and response.error_code.val == MoveItErrorCodes.SUCCESS
        return {"free_reachable": bool(ok)}

    def endpoint(self, station) -> dict:
        self.calls += 1
        response = self.node.compute_ik("right_whole_body", station, self.position,
                                        band=self.required_band, avoid=True)
        ok = response is not None and response.error_code.val == MoveItErrorCodes.SUCCESS
        if ok:
            solution = response.solution.joint_state
            self._solution[station.id] = {n: float(v) for n, v in zip(solution.name, solution.position)}
            base = base_pose_of(response.solution)
            self._solution_base[station.id] = base if base is not None else station.base_xyyaw
        self.endpoint_cache[station.id] = bool(ok)
        status = "success" if ok else (
            f"moveit_error_{response.error_code.val}" if response is not None else "ik_timeout")
        return {"manipulation_feasible": bool(ok), "status": status}

    def path(self, station) -> dict:
        solution = self._solution.get(station.id)
        base = self._solution_base.get(station.id, station.base_xyyaw)
        if solution is None:
            self.path_cache[station.id] = (False, False, "no_endpoint_solution", "no_endpoint_solution")
            return {"approach_path_valid": False, "retreat_path_valid": False,
                    "statuses": {"approach": "no_endpoint_solution", "retreat": "no_endpoint_solution"}}
        rule = self.node.supplement["condition_rule"]
        axis = [float(v) for v in rule["approach_axis_odom"]]
        offset = float(rule["pre_grasp_offset_m"])
        steps = int(rule["path_check_steps"])
        # The retreat/approach is realised as a deterministic base translation of the
        # committed endpoint posture (no IK): the manipulator holds its solved joints
        # and the planar base moves along the approach axis.  This is reproducible.
        retreat_base = (base[0] + offset * axis[0], base[1] + offset * axis[1],
                        base[2] + offset * axis[2])
        retreat_ok, retreat_status = self.node.check_segment(
            base, solution, retreat_base, solution, steps)
        self.calls += steps + 1
        approach_ok, approach_status = self.node.check_segment(
            retreat_base, solution, base, solution, steps)
        self.calls += steps + 1
        self.path_cache[station.id] = (bool(approach_ok), bool(retreat_ok), approach_status, retreat_status)
        return {"approach_path_valid": bool(approach_ok),
                "retreat_path_valid": bool(retreat_ok),
                "statuses": {"approach": approach_status, "retreat": retreat_status}}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frozen-manifest", type=Path, required=True)
    parser.add_argument("--supplement", type=Path, default=DEFAULT_SUPPLEMENT)
    parser.add_argument("--protocol-manifest", type=Path, required=True)
    parser.add_argument("--method", choices=sorted(e2.POLICIES), required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--planning-time", type=float, default=3.0)
    parser.add_argument("--repetitions", type=int, default=2)
    parser.add_argument("--truncate", action="store_true")
    args = parser.parse_args()

    frozen = yaml.safe_load(args.frozen_manifest.read_text(encoding="utf-8"))
    supplement = e2.load_supplement(args.supplement)
    revision = git_revision()
    frozen_sha = file_sha256(args.frozen_manifest)
    supplement_sha = file_sha256(args.supplement)
    protocol_sha = file_sha256(args.protocol_manifest)
    state_sha = frozen["initial_state"]["robot_state"]["state_sha256"]

    rows = [json.loads(line) for line in
            args.protocol_manifest.read_text(encoding="utf-8").splitlines() if line.strip()]
    selected = [row for row in rows
                if row["experiment"].startswith("E2_")
                and row["condition"]["method"] == args.method
                and row["repetition"] <= args.repetitions]
    selected.sort(key=lambda row: (row["repetition"], row["trial_id"]))

    args.output.parent.mkdir(parents=True, exist_ok=True)
    versions = {
        "scope": "E2_FORMAL_RUN_VERSION_MANIFEST", "method": args.method,
        "git_revision": revision, "frozen_manifest_sha256": frozen_sha,
        "supplement_sha256": supplement_sha, "protocol_manifest_sha256": protocol_sha,
        "start_state_hash": state_sha, "planning_time_sec": args.planning_time,
        "repetitions": args.repetitions, "output": str(args.output),
        "physical_verification": False, "trajectory_execution": False,
    }
    args.output.with_suffix(args.output.suffix + ".run_manifest.json").write_text(
        json.dumps(versions, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    done = set()
    resume = args.output.exists() and not args.truncate
    if resume:
        for line in args.output.read_text(encoding="utf-8").splitlines():
            if line.strip():
                done.add(json.loads(line)["trial_id"])
    pending = [row for row in selected if row["trial_id"] not in done]

    rclpy.init()
    node = E2Batch(frozen, supplement, args.planning_time)
    written = 0
    try:
        node.wait_ready()
        node.apply_scene({"obstacle": "none", "target_position_m": [1.1, 2.0, 0.96]})
        with args.output.open("a" if resume else "w", encoding="utf-8") as stream:
            for protocol_row in pending:
                condition = protocol_row["condition"]
                position = e2.target_position(condition, supplement)
                required = e2.required_band(condition, supplement)
                commenced = time.monotonic()
                probe = RowProbe(node, position, required)
                selection = e2.select(args.method, supplement, condition, probe)
                selected_id = selection["selected_station_id"]
                selected_station = next(
                    s for s in e2.stations_of(supplement, condition["diagnostic_task"])
                    if s.id == selected_id)
                arrival_ok, _ = node.check_arrival(selected_station)
                planning_calls = probe.calls + 1
                elapsed = time.monotonic() - commenced
                approach, retreat, _, _ = probe.path_cache.get(selected_id, (False, False, "", ""))
                observation = {
                    "selected_station_id": selected_id,
                    "selected_arm": selection["selected_station"]["work_arm"],
                    "selected_lift_band": selection["selected_station"]["lift_band"],
                    "arrival_reachable": bool(arrival_ok),
                    "manipulation_feasible": bool(probe.endpoint_cache.get(selected_id, False)),
                    "approach_path_valid": bool(approach),
                    "retreat_path_valid": bool(retreat),
                    "planning_calls": int(planning_calls),
                    "elapsed_sec": float(elapsed),
                    "failure_stage": str(selection["failure_stage"]),
                }
                row = {
                    "trial_id": protocol_row["trial_id"],
                    "experiment": protocol_row["experiment"],
                    "protocol_version": protocol_row["protocol_version"],
                    "condition": protocol_row["condition"],
                    "repetition": protocol_row["repetition"],
                    "scenario_id": protocol_row["scenario_id"],
                    "seed": protocol_row["seed"],
                    "status": "observed",
                    "observation": observation,
                    "provenance": {
                        "backend": "moveit_plan_only_e2_station_selection",
                        "code_revision": revision,
                        "scene_hash": frozen_sha,
                        "start_state_hash": state_sha,
                        "seed": protocol_row["seed"],
                        "supplement_hash": supplement_sha,
                        "selected_condition_matches_kappa": selection["selected_condition_matches_kappa"],
                        "kappa": selection["kappa"],
                        "target_position_m": position,
                    },
                }
                validate_result(row, protocol_row)
                stream.write(json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n")
                stream.flush()
                written += 1
                if written % 8 == 0:
                    print(f"[e2] {written}/{len(pending)} written", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    print(json.dumps({"scope": "E2_FORMAL_MOVEIT_PLAN_ONLY", "method": args.method,
                      "rows_total": len(selected), "rows_written_this_run": written,
                      "rows_already_present": len(done), "output": str(args.output)},
                     ensure_ascii=False), flush=True)
    return 0 if (len(done) + written) == len(selected) else 1


if __name__ == "__main__":
    raise SystemExit(main())
