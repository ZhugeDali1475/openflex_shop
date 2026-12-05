#!/usr/bin/env python3
"""Stage 8.6 D1 reliability: D1-a vertical extraction + D1-b station docking.

D1-a: The frozen Stage-7 delivery probe retreats by time-reversing the audited
place plan.  Stage-8 failure review showed the payload is upright before the
retreat but dragged/toppled during it: the empty gripper retraces the release
path at payload height.  This probe first raises the prismatic ``lift_joint`` by
at least the payload height + 2 cm, then retraces the audited plan with the same
lift offset applied to every waypoint.

D1-b: The probe navigates to the P0 ``load_task_base_plan`` delivery cell instead
of the nominal semantic target, then re-checks the *measured* arrival against
``clamps_for_task`` and against the P0 IK/collision oracle.  When the arrival is
inside the window but the IK sample is unusable, or when the base is marginally
outside the window, it executes at most two bounded P3 nudges.

Neither the frozen probe nor the frozen scene/config is edited.  The derived
reverse path is *not* re-audited against MuJoCo; the report records that scope
explicitly, along with the measured lift, controller status, object displacement
and tilt.  Digital simulation only: ``physical_verification`` stays false.
"""

from copy import deepcopy
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import traceback

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from probe_openflex_end_to_end import (  # noqa: E402
    CARRY_TURN_ROW_Y,
    EndToEndProbe,
    KNOWN_DELIVERY_XY_YAW,
    OBSTACLE_CLEARANCE_M,
    PICKUP_VIEWPOINT_XY_YAW,
)
from probe_openflex_carry_deliver import (  # noqa: E402
    DELIVERY_OBJECT_HALF_SIZE,
    DELIVERY_SURFACE_CENTER_TOP,
    DELIVERY_SURFACE_HALF_XY,
    ControlMode,
)
import probe_openflex_carry_deliver as carry_deliver_module  # noqa: E402
import mobile_cerebellum as mc  # noqa: E402
from openflex_reliability_release import (  # noqa: E402
    DEFAULT_DROP_CLEARANCE_M as D1C_DROP_CLEARANCE_M,
    MIN_EDGE_MARGIN_M as D1C_MIN_EDGE_MARGIN_M,
    REACH_BAND_M as D1C_REACH_BAND_M,
    select_release_geometry,
)
from openflex_derived_place_probe import (  # noqa: E402
    D1D_PREPLACE_SAFETY_LIFT_M,
    D1D_TABLE_CLEARANCE_M,
    D1E_MAX_CANDIDATES,
    FROZEN_PLACE_PROBE_SHA256 as D1C_FROZEN_PLACE_SHA256,
    patch_sha256 as d1c_place_patch_sha256,
)
from openflex_reliability_candidates import (  # noqa: E402
    DEFAULT_MAX_CANDIDATES as D1E_DEFAULT_MAX_CANDIDATES,
    OUTCOME_PLACE_PLAN_REJECTED as D1E_OUTCOME_PLACE_PLAN_REJECTED,
    annotate_attempts as d1e_annotate_attempts,
    annotate_place_result as d1e_annotate_place_result,
    candidate_sequence,
    select_best_cell,
)
from openflex_reliability_docking import (  # noqa: E402
    DEFAULT_LOOKUP_XY_M,
    DEFAULT_LOOKUP_YAW_RAD,
    DEFAULT_TARGET_SEARCH_XY_M,
    DEFAULT_TARGET_SEARCH_YAW_RAD,
    OUTCOME_DOCKING_READY,
    OUTCOME_DOCKING_RESIDUAL,
    OUTCOME_MODE_REJECTED,
    OUTCOME_NAVIGATION_FAILED,
    OUTCOME_NO_FEASIBLE,
    OUTCOME_ODOMETRY_UNAVAILABLE,
    OUTCOME_SAFETY_STOP,
    classify_docking,
    load_feasibility_rows,
    nearest_feasibility,
    next_adjust_step,
    select_docking_target,
    summarize_plan,
)
from openflex_reliability_geometry import (  # noqa: E402
    DEFAULT_LIFT_DURATION_SEC,
    DEFAULT_LIFT_MAX_STEP_M,
    object_displacement_m,
    offset_lift_joint,
    required_lift_height,
    retreat_lift_offset,
    reverse_joint_trajectory_points,
    select_joint_positions,
    tilt_deg_from_quaternion,
    vertical_lift_plan,
)

LIFT_SETTLE_SEC = 0.30
LIFT_UNDERSHOOT_TOLERANCE_M = 0.005
D1A_MAX_DISPLACEMENT_M = 0.02

D1B_DEFAULT_FEASIBILITY_DIR = (
    ROOT / 'artifacts/stage8_5_success_rate/base_pose_feasibility/full_20261204_105201')
D1B_MAX_STEPS = 2
D1B_STEP_TIMEOUT_SEC = 60.0


def _duration_fields(seconds):
    """Split a non-negative float into ROS Duration sec/nanosec fields."""
    seconds = float(seconds)
    sec = int(math.floor(seconds))
    nanosec = int(round((seconds - sec) * 1.0e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return sec, nanosec


def _joint_trajectory(joint_names, points):
    """Convert plain ``{positions, time_from_start_sec}`` points to ROS."""
    trajectory = JointTrajectory()
    trajectory.joint_names = [str(name) for name in joint_names]
    for point in points:
        message = JointTrajectoryPoint()
        message.positions = [float(value) for value in point['positions']]
        sec, nanosec = _duration_fields(point['time_from_start_sec'])
        message.time_from_start = Duration(sec=sec, nanosec=nanosec)
        trajectory.points.append(message)
    return trajectory


def _plain_points(joint_trajectory):
    """Normalise an ordereddict joint trajectory into the pure helper format."""
    names = [str(name) for name in joint_trajectory.get('joint_names') or []]
    points = []
    for point in joint_trajectory.get('points') or []:
        stamp = point.get('time_from_start') or {}
        elapsed = (float(stamp.get('sec', 0))
                   + float(stamp.get('nanosec', 0)) / 1.0e9)
        points.append({
            'positions': [float(value) for value in point['positions']],
            'time_from_start_sec': elapsed,
        })
    return names, points


class ReliabilityProbe(EndToEndProbe):
    """Stage 8.6 reliability probe: D1-a lift retreat + D1-b docking."""

    def __init__(self):
        super().__init__()
        self.retreat_lift_height = None  # optional >= minimum override
        self.feasibility_dir = None      # None disables D1-b (legacy path)
        self.d1b_max_steps = D1B_MAX_STEPS
        self.docking_timeout_sec = D1B_STEP_TIMEOUT_SEC
        self.d1b_lookup_xy_m = DEFAULT_LOOKUP_XY_M
        self.d1b_lookup_yaw_rad = DEFAULT_LOOKUP_YAW_RAD
        self.d1b_target_search_xy_m = DEFAULT_TARGET_SEARCH_XY_M
        self.d1b_target_search_yaw_rad = DEFAULT_TARGET_SEARCH_YAW_RAD
        self.d1b_state = {}
        # D1-c: two-phase set-down (closed descend -> open) with a bounded drop
        # and a >=2 cm in-surface edge margin.
        self.d1c_enabled = True
        self.d1c_drop_clearance_m = D1C_DROP_CLEARANCE_M
        self.d1c_min_edge_margin_m = D1C_MIN_EDGE_MARGIN_M
        self.d1c_reach_band_m = D1C_REACH_BAND_M
        self.d1c_state = {}
        # D1-c needs the arm to descend closed to the settled contact height; the
        # frozen place planner stops at the first pre-place-feasible yaw and then
        # rejects the plan because the place IK needs a different yaw.  Route the
        # planning through the derived strict-yaw-search probe (source-patched in
        # memory, frozen SHA asserted) so the bounded set-down can be realised.
        self.d1c_strict_yaw_search = True
        # D1-e: rank the admissible P0 cells by joint margin / manipulability and
        # dock to the best-conditioned one (bounded candidate list <=4).
        self.d1e_enabled = True
        self.d1e_max_candidates = D1E_DEFAULT_MAX_CANDIDATES
        self.d1e_state = {}

    # -- D1-b plan / docking ------------------------------------------------
    def _prepare_d1b(self, delivery_xy_yaw):
        """Load the P0 delivery cell and its IK/collision oracle."""
        state = {
            'enabled': self.feasibility_dir is not None,
            'nominal_delivery_xy_yaw': list(delivery_xy_yaw),
            'target_xyyaw': list(delivery_xy_yaw),
            'ok': True, 'outcome': None, 'plan': None, 'clamps': None,
            'rows': None, 'feasibility_dir': None,
            'max_steps': int(self.d1b_max_steps),
        }
        if not state['enabled']:
            state['outcome'] = 'd1b_disabled'
            return state
        state['feasibility_dir'] = str(Path(self.feasibility_dir).resolve())
        try:
            plan = mc.load_task_base_plan(self.feasibility_dir, 'delivery')
            state['plan'] = summarize_plan(plan)
            state['clamps'] = mc.clamps_for_task(plan)
            state['rows'] = load_feasibility_rows(
                self.feasibility_dir, 'delivery', plan=plan)
        except Exception as error:
            state['ok'] = False
            state['outcome'] = OUTCOME_NO_FEASIBLE
            state['error'] = f'{type(error).__name__}: {error}'
            return state
        if plan.get('fallback') or not plan.get('base_xyyaw'):
            state['ok'] = False
            state['outcome'] = OUTCOME_NO_FEASIBLE
            state['reason'] = 'p0_plan_fallback_without_validated_window'
            return state
        if plan.get('station_quality') in ('isolated', 'infeasible'):
            state['ok'] = False
            state['outcome'] = OUTCOME_NO_FEASIBLE
            state['reason'] = f"station_quality={plan.get('station_quality')}"
            return state
        target = select_docking_target(
            plan, state['rows'], self.d1b_target_search_xy_m,
            self.d1b_target_search_yaw_rad)
        state['target_selection'] = target
        state['plan_center_xyyaw'] = target['plan_center_xyyaw']
        if not target['ok']:
            # No contact-free feasible cell near the P0 centre: the station
            # cannot be authorised, so fail closed before any motion.
            state['ok'] = False
            state['outcome'] = OUTCOME_NO_FEASIBLE
            state['reason'] = 'no_contact_free_feasible_p0_cell'
            return state
        state['target_xyyaw'] = [float(value) for value in target['target_xyyaw']]
        # D1-e: the delivery station is P0-fragmented, so among the admissible
        # cells in the same bounded docking window the nearest one can be the
        # worst-conditioned.  Rank the admissible cells by joint margin /
        # manipulability and dock to the best; keep the bounded (<=4) ordered
        # candidate list for the dry-run retries.  This never widens the D1-b
        # admissibility gate -- it only selects among cells D1-b already accepts.
        if self.d1e_enabled:
            selection = select_best_cell(
                state['rows'], state['plan_center_xyyaw'],
                self.d1b_target_search_xy_m, self.d1b_target_search_yaw_rad,
                limit=self.d1e_max_candidates)
            self.d1e_state['selection'] = selection
            self.d1e_state['max_candidates'] = int(self.d1e_max_candidates)
            self.d1e_state['candidate_sequence'] = candidate_sequence(selection)
            if selection.get('ok'):
                state['target_xyyaw'] = [
                    float(value) for value in selection['target_xyyaw']]
        state['outcome'] = 'd1b_plan_ready'
        return state

    def _d1e_report(self):
        return deepcopy(self.d1e_state)

    def _d1b_report(self):
        return {key: deepcopy(value) for key, value in self.d1b_state.items()
                if key != 'rows'}

    # -- D1-c release geometry ----------------------------------------------
    def _d1c_geometry(self):
        """Release centre for the measured docked base (cached per run).

        The release is the shallowest in-band reach whose object footprint keeps
        a >= 2 cm margin to the table edge; the settled height plus the bounded
        drop is the place target, so the gripper descends closed onto the table
        and only then opens.
        """
        cached = self.d1c_state.get('geometry')
        if cached is not None:
            return cached
        base = self._base_pose()
        if base is None:
            geometry = {'ok': False, 'reason': 'base_odometry_unavailable'}
        else:
            geometry = select_release_geometry(
                base, DELIVERY_SURFACE_CENTER_TOP, DELIVERY_SURFACE_HALF_XY,
                DELIVERY_OBJECT_HALF_SIZE, reach_band_m=self.d1c_reach_band_m,
                target_margin_m=self.d1c_min_edge_margin_m,
                drop_m=self.d1c_drop_clearance_m)
        self.d1c_state['geometry'] = geometry
        return geometry

    def _d1c_report(self):
        return deepcopy(self.d1c_state)

    def _d1e_annotate_place_result(self, result):
        """Record the bound-ranked candidate plan and name exhaustion.

        The bounded (<=4) dry-run retries themselves stay in the frozen
        ``place_planning_attempts`` list (one record per attempt); D1-e only
        annotates which bound-ranked candidate set was tried and names the
        exhausted plan ``place_plan_rejected`` instead of leaving the frozen
        terminal ambiguous.
        """
        annotated = d1e_annotate_place_result(
            result, self.d1e_enabled, self.d1e_state)
        attempts = getattr(self, '_place_planning_attempts', None)
        if self.d1e_enabled and isinstance(attempts, list):
            d1e_annotate_attempts(attempts, True, self.d1e_state)
            self.d1e_state['attempts'] = len(attempts)
            if isinstance(result, dict):
                self.d1e_state['outcome'] = result.get('d1e_outcome')
                self.d1e_state['place_paths_valid'] = bool(
                    result.get('place_paths_valid'))
        return annotated

    def _run_place_probe(self, extra_arguments, label):
        """Plan the place phase onto the D1-c low release centre.

        The frozen executor derives ``preplace`` and ``place`` from
        ``release_center_map`` and then commands the release at
        ``release_center_map[2] - DELIVERY_DROP_CLEARANCE_M``.  D1-c keeps the
        drop bounded (<= 2 mm) and picks a deeper release centre, so the derived
        place target is injected through the place probe's ``--target-xyz`` and
        the module clearance is set to the same bounded drop (a runtime patch of
        the frozen module global, never an edit of it).
        """
        if not self.d1c_enabled:
            return self._d1e_annotate_place_result(
                super()._run_place_probe(extra_arguments, label))
        geometry = self._d1c_geometry()
        if not geometry.get('ok'):
            self.d1c_state['outcome'] = 'd1c_release_geometry_unavailable'
            return {
                'place_paths_valid': False,
                'blocked_at': f"d1c_release_geometry:{geometry.get('reason')}",
                'error': geometry.get('reason'),
                'd1c': deepcopy(geometry),
            }
        self.d1c_state['outcome'] = 'd1c_release_geometry_ready'
        carry_deliver_module.DELIVERY_DROP_CLEARANCE_M = self.d1c_drop_clearance_m
        x, y = geometry['release_center_xy']
        extra = list(extra_arguments) + [
            '--target-xyz', repr(float(x)), repr(float(y)),
            repr(float(geometry['release_center_z']))]
        if not self.d1c_strict_yaw_search:
            return self._d1e_annotate_place_result(
                super()._run_place_probe(extra, label))
        # The frozen planner accepts the first pre-place-feasible yaw and then
        # never retries the place IK there; the derived probe keeps the frozen
        # source but requires both the pre-place and place IK to resolve before
        # accepting a yaw (D1-c) and adds the D1-d table-gap guard + pre-place
        # safety lift.  Swap only the probe script module-global; restore it
        # afterwards so no other phase is affected.
        original_script = carry_deliver_module.PLACE_PROBE_SCRIPT
        carry_deliver_module.PLACE_PROBE_SCRIPT = 'probe_openflex_release_place.py'
        self.d1c_state['place_probe'] = {
            'script': 'probe_openflex_release_place.py',
            'strict_yaw_search': True,
            'frozen_source_sha256': D1C_FROZEN_PLACE_SHA256,
            'derived_patch_sha256': d1c_place_patch_sha256(),
            'table_clearance_m': D1D_TABLE_CLEARANCE_M,
            'preplace_safety_lift_m': D1D_PREPLACE_SAFETY_LIFT_M,
            'candidate_ranking': 'joint_margin_manipulability',
            'max_candidates': D1E_MAX_CANDIDATES,
        }
        try:
            result = super()._run_place_probe(extra, label)
        finally:
            carry_deliver_module.PLACE_PROBE_SCRIPT = original_script
        return self._d1e_annotate_place_result(result)

    def _dock_delivery_base(self, target):
        """Check the measured arrival, then execute <=2 bounded P3 nudges."""
        state = self.d1b_state
        clamps = state['clamps']
        rows = state['rows']
        result = {
            'target_xyyaw': [float(value) for value in target],
            'ok': False, 'outcome': None, 'steps': [], 'checks': [],
            'window': deepcopy(clamps), 'max_steps': int(self.d1b_max_steps),
            'lookup_xy_m': self.d1b_lookup_xy_m,
            'lookup_yaw_rad': self.d1b_lookup_yaw_rad,
            'initial_xyyaw': None, 'final_xyyaw': None,
            'initial_error': None, 'final_error': None,
        }
        current = self._base_pose()
        if current is None:
            result['outcome'] = OUTCOME_ODOMETRY_UNAVAILABLE
            return result
        result['initial_xyyaw'] = list(current)
        result['initial_error'] = mc.pose_error(current, target)

        for attempt in range(self.d1b_max_steps + 1):
            inside = mc.within_window(
                current, target, clamps['xy_tolerance_m'],
                clamps['yaw_tolerance_rad'])
            lookup = nearest_feasibility(
                rows, current, self.d1b_lookup_xy_m, self.d1b_lookup_yaw_rad)
            result['checks'].append({
                'attempt': attempt, 'xyyaw': list(current),
                'inside_window': bool(inside), 'ik': lookup,
            })
            if inside:
                result['outcome'] = classify_docking(
                    True, lookup, attempt, self.d1b_max_steps)
                result['ok'] = result['outcome'] == OUTCOME_DOCKING_READY
                break
            if attempt >= self.d1b_max_steps:
                result['outcome'] = OUTCOME_DOCKING_RESIDUAL
                break

            planned = next_adjust_step(
                current, target, clamps, self.d1b_max_steps - attempt)
            if not planned.get('ok') or planned.get('step') is None:
                result['outcome'] = OUTCOME_DOCKING_RESIDUAL
                break
            step = planned['step']
            composed = mc.compose_adjust(
                current, step['dx_m'], step['dy_m'], step['dyaw_rad'])
            mode = self._ensure_mode(
                ControlMode.NAV2, 'd1b delivery docking: bounded base adjust',
                timeout_sec=20.0)
            if not mode.get('accepted'):
                result['outcome'] = OUTCOME_MODE_REJECTED
                result['mode'] = mode
                break
            wrapper, error = self._navigate(
                composed['target_xyyaw'], timeout_sec=self.docking_timeout_sec)
            entry = {
                'attempt': attempt, 'step': deepcopy(step),
                'composed': deepcopy(composed),
                'target_xyyaw': list(composed['target_xyyaw']),
                'error': error,
            }
            if wrapper is None:
                entry.update(ok=False, status=None)
                result['steps'].append(entry)
                result['outcome'] = OUTCOME_NAVIGATION_FAILED
                break
            entry['status'] = int(wrapper.status)
            entry['ok'] = bool(wrapper.status == GoalStatus.STATUS_SUCCEEDED)
            arrived = self._base_pose()
            if arrived is not None:
                entry['arrived_xyyaw'] = list(arrived)
            diagnostic, _ = self._fresh_diagnostic(timeout_sec=1.0)
            if diagnostic is not None:
                entry['safety_stop'] = diagnostic.get('safety_stop')
                if diagnostic.get('safety_stop') is not None:
                    result['outcome'] = OUTCOME_SAFETY_STOP
            result['steps'].append(entry)
            if result['outcome'] == OUTCOME_SAFETY_STOP:
                break
            if not entry['ok']:
                result['outcome'] = OUTCOME_NAVIGATION_FAILED
                break
            current = arrived if arrived is not None else self._base_pose()
            if current is None:
                result['outcome'] = OUTCOME_ODOMETRY_UNAVAILABLE
                break

        if current is not None:
            result['final_xyyaw'] = list(current)
            result['final_error'] = mc.pose_error(current, target)
            result['final_inside_window'] = mc.within_window(
                current, target, clamps['xy_tolerance_m'],
                clamps['yaw_tolerance_rad'])
            result['final_ik'] = nearest_feasibility(
                rows, current, self.d1b_lookup_xy_m,
                self.d1b_lookup_yaw_rad)
        result['steps_used'] = len(result['steps'])
        return result

    # -- overrides: D1-b station docking ------------------------------------
    def _d1b_fail_closed_report(self, delivery_xy_yaw, execute):
        state = self.d1b_state
        return {
            'scope': 'stage8_end_to_end_known_map_closed_loop',
            'mode': 'execute' if execute else 'plan_only',
            'physical_verification': False, 'object_memory_used': False,
            'delivery_xy_yaw': list(delivery_xy_yaw),
            'end_to_end_success': False, 'fail_closed': True,
            'failure_reasons': [
                f"d1b:{state.get('outcome') or 'docking_plan_unavailable'}"],
            'evaluation': {'physical_verification': False,
                           'backend': 'MuJoCo_integration_of_stages_6_and_7_NOT_PHYSICAL'},
            'd1b': self._d1b_report(),
        }

    def run(self, shelf_scene_path, color, execute, output,
            obstacle_margin_m=OBSTACLE_CLEARANCE_M, phase='deliver',
            pickup_xy_yaw=PICKUP_VIEWPOINT_XY_YAW,
            delivery_xy_yaw=KNOWN_DELIVERY_XY_YAW,
            turn_row_y=CARRY_TURN_ROW_Y):
        """Navigate to the P0 delivery cell before running the frozen loop."""
        self.d1b_state = self._prepare_d1b(delivery_xy_yaw)
        self.d1c_state = {}
        state = self.d1b_state
        if state.get('enabled') and not state.get('ok'):
            # Fail closed before any motion: an unqualified station cannot be
            # authorised, so no grasp/carry/deliver is attempted.
            return self._d1b_fail_closed_report(delivery_xy_yaw, execute)
        target = delivery_xy_yaw
        if state.get('ok') and state.get('target_xyyaw'):
            target = tuple(state['target_xyyaw'])
        report = super().run(
            shelf_scene_path, color, execute, output, obstacle_margin_m,
            phase, pickup_xy_yaw, target, turn_row_y)
        report['d1b'] = self._d1b_report()
        report['d1e'] = self._d1e_report()
        closed = report.get('closed_loop')
        if isinstance(closed, dict):
            target = closed.get('delivery_target_map')
            geometry = self.d1c_state.get('geometry') or {}
            if target and geometry.get('release_center_z') is not None:
                self.d1c_state['realized_drop_m'] = float(
                    geometry['release_center_z']) - float(target[2])
                self.d1c_state['commanded_target_map'] = [
                    float(value) for value in target]
            closed['d1c'] = self._d1c_report()
        report['d1c'] = self._d1c_report()
        return report

    def carry_and_report(self, grasp_report, phase, execute, output,
                         delivery_xy_yaw=KNOWN_DELIVERY_XY_YAW,
                         turn_row_y=CARRY_TURN_ROW_Y):
        """Dock the measured carry arrival onto the P0 cell, then let place run."""
        report = super().carry_and_report(
            grasp_report, phase, execute, output, delivery_xy_yaw, turn_row_y)
        state = self.d1b_state
        if not state.get('enabled') or not state.get('ok'):
            return report
        if not execute or phase != 'deliver':
            return report

        reasons = list(report.get('failure_reasons') or [])
        arrival_only = bool(
            not report.get('carry_success')
            and 'delivery_arrival_out_of_tolerance' in reasons
            and 'carry_waypoint_failed' not in reasons
            and 'attachment_not_retained_after_carry' not in reasons
            and report.get('safety_stop') is None)
        if not (report.get('carry_success') or arrival_only):
            return report

        docking = self._dock_delivery_base(state['target_xyyaw'])
        state['docking'] = docking
        report['d1b_docking'] = deepcopy(docking)
        if docking.get('ok'):
            # The base is now inside the P0 window with a feasible IK sample;
            # the carry tolerance miss is replaced by the measured dock result.
            report['carry_success'] = True
            report['carry_recovered_by_d1b'] = True
            report['fail_closed'] = False
            report['failure_reasons'] = [
                reason for reason in reasons
                if reason != 'delivery_arrival_out_of_tolerance']
            report['arrival_error_xy_m'] = (docking.get('final_error') or {}).get(
                'distance_m')
            report['arrival_error_yaw_rad'] = (docking.get('final_error') or {}).get(
                'dyaw_rad')
        else:
            report['carry_success'] = False
            report['fail_closed'] = True
            report['failure_reasons'] = reasons + [
                f"d1b_docking:{docking.get('outcome')}"]
        return report

    # -- D1-a helpers -------------------------------------------------------
    def _measured_retreat_joints(self):
        """Fresh measured positions for the 8 joints the retreat commands."""
        self.pause(0.15)
        joints = self.fresh('joints')
        return select_joint_positions(joints.name, joints.position)

    def _capture_object_state(self, report, label):
        """Record the released payload pose/velocity at one named boundary."""
        diagnostic, _ = self._fresh_diagnostic(timeout_sec=3.0)
        if diagnostic is None:
            return None
        pose = diagnostic.get('object_pose') or {}
        report[f'object_pose_{label}'] = pose
        report[f'object_velocity_{label}'] = diagnostic.get(
            'object_velocity_linear_angular')
        report[f'delivery_support_contact_{label}'] = diagnostic.get(
            'delivery_support_contact')
        report[f'attached_arm_{label}'] = diagnostic.get('attached_arm')
        return pose

    @staticmethod
    def _object_metrics(before_pose, after_pose):
        metrics = {}
        before = (before_pose or {}).get('position_m')
        after = (after_pose or {}).get('position_m')
        if before and after:
            metrics['object_displacement_m'] = object_displacement_m(before, after)
        orientation = (after_pose or {}).get('orientation_xyzw')
        if orientation:
            metrics['object_tilt_after_deg'] = tilt_deg_from_quaternion(orientation)
        return metrics

    @staticmethod
    def _d1a_acceptance(metrics):
        displacement = metrics.get('object_displacement_m')
        tilt = metrics.get('object_tilt_after_deg')
        return {
            'displacement_within_2cm': bool(
                displacement is not None and displacement <= D1A_MAX_DISPLACEMENT_M),
            'tilt_within_1deg': bool(tilt is not None and tilt <= 1.0),
            'measured': metrics,
        }

    # -- D1-a override ------------------------------------------------------
    def _retreat_by_reversing_plan(self, place_report, report):
        """Lift clear of the released payload, then retrace the audited plan."""
        reliability = report.setdefault('reliability', {})
        reliability['strategy'] = 'vertical_lift_then_reverse_audited_place_plan'
        report['retreat_strategy'] = reliability['strategy']
        phases = place_report.get('phases') or []
        if not phases:
            report['failure_reasons'].append('retreat_no_audited_plan_to_reverse')
            reliability['retreat_ok'] = False
            return False

        # Reproduce the frozen diagnostic boundary so post-retreat failures are
        # still attributable to release vs retreat.
        before_pose = self._capture_object_state(report, 'before_retreat')

        # 1. Vertical extraction: the prismatic lift is in the right-arm chain,
        #    so holding every arm joint fixed gives a pure +z TCP rise.
        try:
            joint_names, positions = self._measured_retreat_joints()
        except Exception as error:
            report['failure_reasons'].append(
                f'retreat_joint_state_unavailable:{error}')
            reliability['retreat_ok'] = False
            return False
        payload_height = 2.0 * float(DELIVERY_OBJECT_HALF_SIZE[2])
        required_height = required_lift_height(payload_height)
        requested_height = required_height
        if self.retreat_lift_height is not None:
            requested_height = max(required_height, float(self.retreat_lift_height))
        try:
            lift_plan = vertical_lift_plan(
                joint_names, positions, requested_height,
                duration_sec=DEFAULT_LIFT_DURATION_SEC,
                max_step_m=DEFAULT_LIFT_MAX_STEP_M)
        except Exception as error:
            report['failure_reasons'].append(
                f'retreat_vertical_lift_plan_failed:{error}')
            reliability['retreat_ok'] = False
            return False

        reliability['vertical_lift_request'] = {
            'payload_height_m': payload_height,
            'required_height_m': required_height,
            'requested_height_m': requested_height,
            'start_lift_m': lift_plan['start_lift_m'],
            'target_lift_m': lift_plan['target_lift_m'],
            'planned_height_m': lift_plan['achieved_height_m'],
            'clamped': bool(lift_plan['clamped']),
            'duration_sec': DEFAULT_LIFT_DURATION_SEC,
            'planned_points': len(lift_plan['points']),
        }
        if lift_plan['clamped']:
            report['failure_reasons'].append(
                'retreat_vertical_lift_range_clamped')
            reliability['retreat_ok'] = False
            return False

        lift_entry = {
            'phase': 'vertical_lift', 'ok': False,
            'requested_height_m': requested_height,
            'planned_height_m': lift_plan['achieved_height_m'],
            'start_lift_m': lift_plan['start_lift_m'],
            'target_lift_m': lift_plan['target_lift_m'],
        }
        lift_entry = self._execute_trajectory_object(
            _joint_trajectory(lift_plan['joint_names'], lift_plan['points']),
            lift_entry, 'retreat:vertical_lift')
        report['retreat_phases'].append(lift_entry)
        reliability['vertical_lift'] = deepcopy(lift_entry)
        if not lift_entry.get('ok'):
            report['failure_reasons'].append('retreat_vertical_lift_failed')
            reliability['retreat_ok'] = False
            return False

        self.pause(LIFT_SETTLE_SEC)
        after_lift_pose = self._capture_object_state(report, 'after_vertical_lift')
        lift_metrics = self._object_metrics(before_pose, after_lift_pose)
        reliability['object_metrics_after_lift'] = lift_metrics
        reliability['d1a_after_lift'] = self._d1a_acceptance(lift_metrics)

        # 2. Confirm the commanded rise actually appeared in measured joints.
        try:
            after_names, after_positions = self._measured_retreat_joints()
        except Exception as error:
            report['failure_reasons'].append(
                f'retreat_joint_state_unavailable_after_lift:{error}')
            reliability['retreat_ok'] = False
            return False
        if after_names != joint_names:
            report['failure_reasons'].append('retreat_joint_order_changed')
            reliability['retreat_ok'] = False
            return False
        measured_height = after_positions[0] - lift_plan['start_lift_m']
        reliability['measured_lift_height_m'] = measured_height
        if measured_height + LIFT_UNDERSHOOT_TOLERANCE_M < required_height:
            report['failure_reasons'].append(
                'retreat_vertical_lift_undershoot')
            reliability['retreat_ok'] = False
            return False

        # 3. Retrace the audited plan with a uniform lift offset, so the
        #    frozen executor's 0.02 m start-drift gate sees the lifted pose.
        offset = None
        ok = True
        for phase in reversed(phases):
            joint_trajectory = (phase.get('planning_response', {})
                                .get('trajectory', {})
                                .get('joint_trajectory'))
            if not joint_trajectory:
                report['failure_reasons'].append(
                    f"retreat_missing_trajectory:{phase.get('phase')}")
                ok = False
                break
            source_names, source_points = _plain_points(joint_trajectory)
            if source_names != joint_names:
                report['failure_reasons'].append(
                    f"retreat_joint_mismatch:{phase.get('phase')}")
                ok = False
                break
            reversed_points = reverse_joint_trajectory_points(source_points)
            if offset is None:
                offset = retreat_lift_offset(
                    joint_names, reversed_points[0]['positions'], after_positions)
                reliability['retreat_lift_offset_m'] = offset
            shifted_points = offset_lift_joint(
                joint_names, reversed_points, offset)
            audited = bool(phase.get('trajectory_samples_valid')
                           and phase.get('mujoco_environment_samples_valid'))
            entry = {
                'phase': f"reverse:{phase.get('phase')}", 'ok': False,
                'trajectory_samples_valid': bool(
                    phase.get('trajectory_samples_valid')),
                'mujoco_environment_samples_valid': bool(
                    phase.get('mujoco_environment_samples_valid')),
                'source_trajectory_audited': audited,
                'audit_scope': 'derived_uniform_lift_offset_of_audited_plan',
                'lift_offset_m': offset,
            }
            entry = self._execute_trajectory_object(
                _joint_trajectory(joint_names, shifted_points),
                entry, f"retreat:reverse:{phase.get('phase')}")
            report['retreat_phases'].append(entry)
            if not entry.get('ok'):
                ok = False
                break

        # 4. Measure the D1-a acceptance metrics after the arm has cleared.
        self.pause(LIFT_SETTLE_SEC)
        after_retreat_pose = self._capture_object_state(report, 'after_retreat')
        retreat_metrics = self._object_metrics(before_pose, after_retreat_pose)
        reliability['object_metrics_after_retreat'] = retreat_metrics
        reliability['d1a_acceptance'] = self._d1a_acceptance(retreat_metrics)
        reliability['retreat_ok'] = bool(ok)
        return ok


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--shelf-scene', type=Path, required=True)
    parser.add_argument('--scene-model', type=Path, default=None,
                        help='frozen v9 MJCF scene, used by the place planning probe')
    parser.add_argument('--scene-config', type=Path, default=None,
                        help='frozen runtime config, used by the place planning probe')
    parser.add_argument('--color', default='red')
    parser.add_argument('--execute', action='store_true',
                        help='actually run the closed loop; default is plan-only')
    parser.add_argument('--obstacle-margin', type=float, default=OBSTACLE_CLEARANCE_M)
    parser.add_argument('--grasp-point',
                        choices=('centroid', 'aabb_center', 'centroid_aabb_z',
                                 'support_top_mid'),
                        default='support_top_mid')
    parser.add_argument('--retreat-lift-height', type=float, default=None,
                        help='D1-a override; never below the payload-clearance minimum')
    parser.add_argument('--feasibility-dir', type=Path,
                        default=D1B_DEFAULT_FEASIBILITY_DIR,
                        help='D1-b P0 delivery-cell plan + IK/collision oracle')
    parser.add_argument('--disable-d1b', action='store_true',
                        help='skip D1-b docking (legacy stage-8 path)')
    parser.add_argument('--d1b-max-steps', type=int, default=D1B_MAX_STEPS)
    parser.add_argument('--docking-timeout', type=float,
                        default=D1B_STEP_TIMEOUT_SEC)
    parser.add_argument('--d1b-lookup-xy-m', type=float,
                        default=DEFAULT_LOOKUP_XY_M)
    parser.add_argument('--d1b-lookup-yaw-deg', type=float,
                        default=math.degrees(DEFAULT_LOOKUP_YAW_RAD))
    parser.add_argument('--d1b-search-xy-m', type=float,
                        default=DEFAULT_TARGET_SEARCH_XY_M,
                        help='D1-b contact-free target search radius around '
                             'the P0 plan centre')
    parser.add_argument('--d1b-search-yaw-deg', type=float,
                        default=math.degrees(DEFAULT_TARGET_SEARCH_YAW_RAD),
                        help='D1-b contact-free target search yaw radius')
    parser.add_argument('--release-drop-clearance', type=float,
                        default=D1C_DROP_CLEARANCE_M,
                        help='D1-c set-down clearance (<= 2 mm); the gripper '
                             'descends closed to settled height + this before opening')
    parser.add_argument('--d1c-min-edge-margin', type=float,
                        default=D1C_MIN_EDGE_MARGIN_M,
                        help='D1-c minimum in-surface edge margin incl. object half-size')
    parser.add_argument('--disable-d1c', action='store_true',
                        help='skip the D1-c low/two-phase release (legacy 15 mm drop)')
    parser.add_argument('--d1c-frozen-place-search', action='store_true',
                        help='D1-c: keep the frozen first-feasible yaw search '
                             'instead of the derived strict-yaw-search probe')
    parser.add_argument('--disable-d1e', action='store_true',
                        help='D1-e: keep the D1-b nearest contact-free P0 cell '
                             'instead of the best joint-margin/manipulability one')
    parser.add_argument('--d1e-max-candidates', type=int,
                        default=D1E_DEFAULT_MAX_CANDIDATES,
                        help='D1-e: bounded ordered candidate set size (<= 4)')
    parser.add_argument('--pickup-x', type=float, default=PICKUP_VIEWPOINT_XY_YAW[0])
    parser.add_argument('--pickup-y', type=float, default=PICKUP_VIEWPOINT_XY_YAW[1])
    parser.add_argument('--pickup-yaw', type=float, default=PICKUP_VIEWPOINT_XY_YAW[2])
    parser.add_argument('--delivery-x', type=float, default=KNOWN_DELIVERY_XY_YAW[0])
    parser.add_argument('--delivery-y', type=float, default=KNOWN_DELIVERY_XY_YAW[1])
    parser.add_argument('--delivery-yaw', type=float, default=KNOWN_DELIVERY_XY_YAW[2])
    parser.add_argument('--turn-row-y', type=float, default=CARRY_TURN_ROW_Y)
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=83')
    shelf_scene = arguments.shelf_scene.expanduser().resolve(strict=True)
    output = arguments.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = ReliabilityProbe()
    node.grasp_point_mode = arguments.grasp_point
    node.retreat_lift_height = arguments.retreat_lift_height
    node.d1b_max_steps = max(0, int(arguments.d1b_max_steps))
    node.docking_timeout_sec = float(arguments.docking_timeout)
    node.d1b_lookup_xy_m = float(arguments.d1b_lookup_xy_m)
    node.d1b_lookup_yaw_rad = math.radians(float(arguments.d1b_lookup_yaw_deg))
    node.d1b_target_search_xy_m = float(arguments.d1b_search_xy_m)
    node.d1b_target_search_yaw_rad = math.radians(
        float(arguments.d1b_search_yaw_deg))
    node.d1c_enabled = not arguments.disable_d1c
    node.d1c_strict_yaw_search = not arguments.d1c_frozen_place_search
    node.d1c_drop_clearance_m = float(arguments.release_drop_clearance)
    node.d1c_min_edge_margin_m = float(arguments.d1c_min_edge_margin)
    node.d1e_enabled = not arguments.disable_d1e
    node.d1e_max_candidates = max(1, int(arguments.d1e_max_candidates))
    if arguments.disable_d1b:
        node.feasibility_dir = None
    else:
        node.feasibility_dir = arguments.feasibility_dir.expanduser().resolve()
        if not node.feasibility_dir.is_dir():
            raise RuntimeError(
                f'D1-b feasibility dir missing: {node.feasibility_dir}')
    if arguments.scene_model is not None:
        node.scene_model = arguments.scene_model.expanduser().resolve(strict=True)
    if arguments.scene_config is not None:
        node.scene_config = arguments.scene_config.expanduser().resolve(strict=True)
    try:
        report = node.run(
            shelf_scene, arguments.color, arguments.execute, output,
            arguments.obstacle_margin, 'deliver',
            (arguments.pickup_x, arguments.pickup_y, arguments.pickup_yaw),
            (arguments.delivery_x, arguments.delivery_y, arguments.delivery_yaw),
            arguments.turn_row_y)
        report['shelf_scene_sha256'] = hashlib.sha256(
            shelf_scene.read_bytes()).hexdigest()
        report['probe_source_sha256'] = hashlib.sha256(
            Path(__file__).read_bytes()).hexdigest()
        report['reliability_geometry_sha256'] = hashlib.sha256(
            (ROOT / 'scripts' / 'openflex_reliability_geometry.py').read_bytes()
        ).hexdigest()
        report['reliability_docking_sha256'] = hashlib.sha256(
            (ROOT / 'scripts' / 'openflex_reliability_docking.py').read_bytes()
        ).hexdigest()
        report['reliability_release_sha256'] = hashlib.sha256(
            (ROOT / 'scripts' / 'openflex_reliability_release.py').read_bytes()
        ).hexdigest()
        report['reliability_derived_place_sha256'] = hashlib.sha256(
            (ROOT / 'scripts' / 'openflex_derived_place_probe.py').read_bytes()
        ).hexdigest()
        report['reliability_place_runner_sha256'] = hashlib.sha256(
            (ROOT / 'scripts' / 'probe_openflex_release_place.py').read_bytes()
        ).hexdigest()
        report['reliability_candidates_sha256'] = hashlib.sha256(
            (ROOT / 'scripts' / 'openflex_reliability_candidates.py').read_bytes()
        ).hexdigest()
        if node.scene_model is not None:
            report['scene_model_sha256'] = hashlib.sha256(
                node.scene_model.read_bytes()).hexdigest()
        result = report
    except Exception as error:
        result = {'scope': 'stage8_6_d1a_d1b_reliability',
                  'mode': 'execute' if arguments.execute else 'plan_only',
                  'physical_verification': False, 'object_memory_used': False,
                  'fail_closed': True, 'failure_reasons': [f'probe_exception:{error}'],
                  'error': str(error), 'traceback': traceback.format_exc(),
                  'd1b': node._d1b_report()}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (output / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2, default=str) + '\n')
    print(output / 'result.json')


if __name__ == '__main__':
    main()