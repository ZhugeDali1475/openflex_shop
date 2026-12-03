#!/usr/bin/env python3
"""Stage 8: end-to-end known-map closed loop (happy path).

Simulation-only integration of the already-verified stages, on the **frozen E1
truth-map stack plus the deterministic navigation baseline** (explicitly NOT
Nav2; the formal v9 Nav2 claim stays Stage-3-owned).  One run executes, in
order:

1. **search / approach** - the deterministic ``/navigate_to_pose`` baseline
   drives the robot from its frozen home pose ``initial_base_pose`` to the
   registered red-visible pickup viewpoint (entering the aisle on-axis first, so
   the base never rotates inside the shelf channel);
2. **unique red candidate + grasp** - the Stage-6 online visual grasp probe
   resolves the unique red candidate from a *fresh* synchronized frame and
   executes ``pregrasp -> grasp -> liftoff -> retreat`` with an independent
   ``GraspStatus`` attachment verification;
3. **carry + place + release + retreat** - the Stage-7 verified carry to the
   known delivery table, the audited ``preplace``/``place`` trajectory and an
   actual-pose release, a reverse-retrace retreat and an independent
   ``object_settled_on_surface`` release verification.

No stage is re-verified here beyond its own contract; this probe only shows the
three segments run back-to-back in one process with the base ownership handed
between the baseline and the arbiter.  Failures stay in the denominator.
``physical_verification=false``; no hardware.
"""

from copy import deepcopy
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_thesis_mujoco'))
from probe_openflex_visual_grasp_execute import (  # noqa: E402
    OBSTACLE_CLEARANCE_M,
    OnlineVisualGraspExecuteProbe,
)
import probe_openflex_visual_grasp_execute as visual_grasp_module  # noqa: E402
from probe_openflex_carry_deliver import (  # noqa: E402
    CARRY_TURN_ROW_Y,
    KNOWN_DELIVERY_XY_YAW,
    CarryDeliverProbe,
)

try:
    from openflex_thesis_msgs.msg import ControlMode
except ImportError:  # pragma: no cover - resolved in the sourced ROS environment
    ControlMode = None

# Frozen known-map poses (from the frozen v9 runtime.yaml).
HOME_XY_YAW = (0.0, 3.6, -math.pi / 2.0)         # initial_base_pose (launch pose)
PICKUP_VIEWPOINT_XY_YAW = (0.25, 0.60, 0.0)      # verified Stage-6 grasp viewpoint
APPROACH_TIMEOUT_SEC = 240.0
APPROACH_SEGMENT_TIMEOUT_SEC = 180.0
# The reviewed place planner uses OMPL RRTConnect inside an 8 s x 3-attempt budget
# and samples base+IK candidates; on a near-constrained transport->preplace path it
# can intermittently return PLANNING_FAILED, land a sampled-colliding trajectory on
# the environment audit, or fail to draw a valid base+IK sample, even though a
# valid plan exists (`place_paths_valid` is false, no motion).  The forward probe is
# a *dry run* (the attached box travels in the per-request start_state; no scene is
# applied, nothing is executed), so retry it a bounded number of times and record
# every attempt.  Only the forward preplace/place block set is retried; a rejection
# outside it stops immediately.  Deterministic contract failures are not recoverable
# here and surface after the attempts are exhausted.
PLACE_PLAN_ATTEMPTS = 4
TRANSIENT_PLAN_BLOCKS = ('preplace_planning', 'place_planning',
                         'preplace_collision_audit', 'place_collision_audit',
                         'no_valid_base_and_ik_candidate')
# The Stage-6 grasp IK is near the reach boundary: the frozen viewpoint must be
# reached tightly, because a ~2 cm lateral/yaw offset (or ~1 mm of online cloud
# fit noise) can make the verified ``side_closing_vertical`` jaw infeasible and
# drop the grasp onto a degenerate fitted-orientation fallback.  Keep the
# approach strictly inside the baseline's own stopping tolerance.
APPROACH_POSITION_TOLERANCE_M = 0.02
APPROACH_YAW_TOLERANCE_RAD = 0.03
# The fitted-orientation fallback cannot jaw-bracket this tall box and was
# observed to *displace* the payload instead of grasping it.  Stage 8 executes
# only the jaw conventions the Stage-6 sweep validated; the raw fitted normal is
# excluded, so an unreachable jaw is a clean no-motion miss rather than a push.
EXCLUDED_GRASP_CONVENTIONS = ('approach_geometric',)
# On a clean grasp miss (no jaw convention admits IK at the current fit) the
# online cloud fit changes with the base pose, so re-observe from a few-millimetre
# base nudge and retry, bounded and fully recorded.  These offsets are small
# enough to keep the target framed and inside the reach envelope.
GRASP_NUDGES_XY = ((0.0, 0.0), (0.0, 0.005), (0.0, -0.005),
                   (0.005, 0.0), (-0.005, 0.0), (0.003, 0.003))
GRASP_NUDGE_NAV_TIMEOUT_SEC = 60.0


class EndToEndProbe(CarryDeliverProbe):
    def __init__(self):
        super().__init__()
        # Localise the convention filter to this probe's process.  ``_candidate_states``
        # resolves the tuple from its defining module, so patching the module global
        # is the minimal way to drop the fallback without editing the frozen probe.
        visual_grasp_module.GRASP_ORIENTATION_CONVENTIONS = tuple(
            name for name in visual_grasp_module.GRASP_ORIENTATION_CONVENTIONS
            if name not in EXCLUDED_GRASP_CONVENTIONS)
        self.grasp_attempts = []

    def _nudge_base(self, xyyaw):
        mode = self._ensure_mode(ControlMode.NAV2,
                                 'stage8 grasp retry: reposition base',
                                 timeout_sec=20.0)
        if not mode.get('accepted'):
            return {'ok': False, 'error': f"nav2_mode_rejected:{mode.get('message')}"}
        wrapper, error = self._navigate(xyyaw, timeout_sec=GRASP_NUDGE_NAV_TIMEOUT_SEC)
        if wrapper is None:
            return {'ok': False, 'target': list(xyyaw), 'error': error}
        final = self._base_pose()
        return {'ok': bool(wrapper.status == GoalStatus.STATUS_SUCCEEDED),
                'target': list(xyyaw), 'status': int(wrapper.status),
                'arrived_xy_yaw': list(final) if final is not None else None}

    def _grasp_then_carry_deliver(self, shelf_scene_path, color, execute, output,
                                  obstacle_margin_m, phase, pickup_xy_yaw,
                                  delivery_xy_yaw, turn_row_y):
        if not execute:
            return CarryDeliverProbe.run(
                self, shelf_scene_path, color, execute, output, obstacle_margin_m,
                phase, delivery_xy_yaw, turn_row_y)
        report = None
        attempts = []
        for index, (dx, dy) in enumerate(GRASP_NUDGES_XY):
            if index:
                nudge = (pickup_xy_yaw[0] + dx, pickup_xy_yaw[1] + dy,
                         pickup_xy_yaw[2])
                moved = self._nudge_base(nudge)
                if not moved.get('ok'):
                    attempts.append({'attempt': index,
                                     'nudge_xy': [dx, dy], **moved})
                    break
            # Stage 6 grasp owns the arm/gripper in MOVEIT mode through the arbiter.
            mode = self._ensure_mode(ControlMode.MOVEIT,
                                     'stage8 grasp attempt: MoveIt owns arm',
                                     timeout_sec=25.0)
            if not mode.get('accepted'):
                attempts.append({'attempt': index, 'nudge_xy': [dx, dy],
                                 'ok': False,
                                 'error': f"moveit_mode_rejected:{mode.get('message')}"})
                break
            self._wait_arm_control_valid(10.0)
            report = OnlineVisualGraspExecuteProbe.run(
                self, shelf_scene_path, color, execute, output, obstacle_margin_m)
            evaluation = report.get('evaluation') or {}
            attached = bool((report.get('diagnostic_after_grasp') or {}).get('attached_arm'))
            verified = bool(evaluation.get('independent_grasp_verified'))
            attempts.append({
                'attempt': index, 'nudge_xy': [dx, dy],
                'selected_candidate': report.get('selected_candidate'),
                'selected_orientation': report.get('selected_orientation'),
                'failure_reasons': report.get('failure_reasons'),
                'independent_grasp_verified': verified,
                'attached_arm': 'right' if attached else None,
            })
            if verified or attached:
                break
        self.grasp_attempts = attempts
        if report is None:
            report = {'fail_closed': True,
                      'failure_reasons': ['grasp_attempt_not_run'],
                      'evaluation': {'independent_grasp_verified': False}}
        carry_report = self.carry_and_report(
            report, phase, execute, output, delivery_xy_yaw, turn_row_y)
        if phase == 'deliver' and execute:
            return self.deliver_and_report(carry_report)
        return carry_report

    def _retreat_by_reversing_plan(self, place_report, report):
        # Diagnostic: record the payload pose the moment the bridge has verified a
        # settled release and before the retreat moves the arm, so a post-retreat
        # verification failure can be attributed to release vs. retreat.
        diagnostic, _ = self._fresh_diagnostic(timeout_sec=3.0)
        if diagnostic is not None:
            report['object_pose_before_retreat'] = diagnostic.get('object_pose')
            report['object_velocity_before_retreat'] = diagnostic.get(
                'object_velocity_linear_angular')
            report['delivery_support_contact_before_retreat'] = diagnostic.get(
                'delivery_support_contact')
            report['attached_arm_before_retreat'] = diagnostic.get('attached_arm')
        return CarryDeliverProbe._retreat_by_reversing_plan(self, place_report, report)

    def _run_place_probe(self, extra_arguments, label):
        attempts = []
        result = None
        for _ in range(PLACE_PLAN_ATTEMPTS):
            result = CarryDeliverProbe._run_place_probe(self, extra_arguments, label)
            attempts.append(CarryDeliverProbe._place_probe_summary(result))
            if result.get('place_paths_valid'):
                break
            if result.get('blocked_at') not in TRANSIENT_PLAN_BLOCKS:
                break
        self._place_planning_attempts = attempts
        return result

    def _approach_waypoints(self, pickup_xy_yaw, turn_row_y):
        # Enter the aisle on-axis at a y clear of the shelf (``turn_row_y``) with
        # the final yaw already set, then translate straight down the channel.
        px, py, pyaw = pickup_xy_yaw
        return [(px, turn_row_y, pyaw), (px, py, pyaw)]

    def _approach(self, pickup_xy_yaw, turn_row_y):
        report = {'viewpoint_map': list(pickup_xy_yaw),
                  'nav2_mode_request': None, 'waypoints': None,
                  'waypoint_results': [], 'arrival_xy_yaw': None,
                  'arrival_error_xy_m': None, 'arrival_error_yaw_rad': None,
                  'safety_stop': None, 'control_mode_after_approach': None,
                  'approach_ok': False}
        base = self._base_pose()
        report['start_xy_yaw'] = list(base) if base is not None else None
        waypoints = self._approach_waypoints(pickup_xy_yaw, turn_row_y)
        report['waypoints'] = [list(point) for point in waypoints]

        mode = self._ensure_mode(ControlMode.NAV2,
                                 'stage8 search: navigate to pickup viewpoint',
                                 timeout_sec=25.0)
        report['nav2_mode_request'] = mode
        if not mode.get('accepted'):
            report['error'] = f"nav2_mode_rejected:{mode.get('message')}"
            return report

        ok = True
        for index, waypoint in enumerate(waypoints):
            wrapper, error = self._navigate(
                waypoint, timeout_sec=APPROACH_SEGMENT_TIMEOUT_SEC)
            entry = {'index': index, 'waypoint': list(waypoint)}
            if wrapper is None:
                entry.update(ok=False, error=error)
                report['waypoint_results'].append(entry)
                ok = False
                break
            entry['status'] = int(wrapper.status)
            entry['ok'] = bool(wrapper.status == GoalStatus.STATUS_SUCCEEDED)
            arrived = self._base_pose()
            if arrived is not None:
                entry['arrived_xy_yaw'] = list(arrived)
            diagnostic, _ = self._fresh_diagnostic(timeout_sec=1.5)
            if diagnostic is not None:
                entry['safety_stop'] = diagnostic.get('safety_stop')
                if diagnostic.get('safety_stop') is not None:
                    report['safety_stop'] = diagnostic.get('safety_stop')
            entry['control_mode'] = self._latest_control_mode()
            report['waypoint_results'].append(entry)
            if not entry['ok'] or report['safety_stop'] is not None:
                ok = False
                break

        final = self._base_pose()
        if final is not None:
            report['arrival_xy_yaw'] = list(final)
            report['arrival_error_xy_m'] = float(math.hypot(
                final[0] - pickup_xy_yaw[0], final[1] - pickup_xy_yaw[1]))
            report['arrival_error_yaw_rad'] = float(abs(math.atan2(
                math.sin(final[2] - pickup_xy_yaw[2]),
                math.cos(final[2] - pickup_xy_yaw[2]))))
        report['control_mode_after_approach'] = self._latest_control_mode()
        report['approach_ok'] = bool(
            ok
            and report['arrival_error_xy_m'] is not None
            and report['arrival_error_xy_m'] <= APPROACH_POSITION_TOLERANCE_M
            and report['arrival_error_yaw_rad'] is not None
            and report['arrival_error_yaw_rad'] <= APPROACH_YAW_TOLERANCE_RAD
            and report['safety_stop'] is None)
        return report

    def run(self, shelf_scene_path, color, execute, output,
            obstacle_margin_m=OBSTACLE_CLEARANCE_M, phase='deliver',
            pickup_xy_yaw=PICKUP_VIEWPOINT_XY_YAW,
            delivery_xy_yaw=KNOWN_DELIVERY_XY_YAW,
            turn_row_y=CARRY_TURN_ROW_Y):
        report = {
            'scope': 'stage8_end_to_end_known_map_closed_loop',
            'mode': 'execute' if execute else 'plan_only',
            'physical_verification': False, 'object_memory_used': False,
            'navigation_regime':
                'frozen_e1_truth_map_stack_plus_deterministic_baseline_NOT_nav2',
            'localization_gate':
                'ground_truth_map_tf_under_e1_stack_no_lio_icp_gate',
            'home_xy_yaw': list(HOME_XY_YAW),
            'pickup_viewpoint_xy_yaw': list(pickup_xy_yaw),
            'delivery_xy_yaw': list(delivery_xy_yaw),
            'approach': None, 'search_leg': None, 'closed_loop': None,
            'place_planning_attempts': [], 'grasp_attempts': [],
            'end_to_end_success': False, 'fail_closed': False,
            'failure_reasons': [],
            'evaluation': {'physical_verification': False,
                           'backend': 'MuJoCo_integration_of_stages_6_and_7_NOT_PHYSICAL'},
        }
        reasons = report['failure_reasons']
        self._place_planning_attempts = []
        if not execute:
            report['fail_closed'] = True
            reasons.append('end_to_end_requires_execute')
            return report

        # 1. Search / approach leg (deterministic baseline).
        approach = self._approach(pickup_xy_yaw, turn_row_y)
        report['approach'] = approach
        if not approach.get('approach_ok'):
            report['fail_closed'] = True
            reasons.append('approach_failed:' + str(
                approach.get('error') or approach.get('safety_stop') or 'tolerance'))
            self._safe_hold('stage8: approach failed')
            return report
        report['search_leg'] = {'viewpoints_visited': [list(pickup_xy_yaw)]}

        # 2. Unique-candidate grasp + attach verify + carry + place/release/retreat
        #    + independent release verify (Stages 6 and 7 back-to-back).  The
        #    Stage-6 grasp is marginal at the reach boundary, so a clean IK miss is
        #    retried from a few-millimetre base nudge (recorded in grasp_attempts).
        closed = self._grasp_then_carry_deliver(
            shelf_scene_path, color, execute, output, obstacle_margin_m,
            phase, pickup_xy_yaw, delivery_xy_yaw, turn_row_y)
        report['closed_loop'] = closed
        report['grasp_attempts'] = getattr(self, 'grasp_attempts', [])
        report['place_planning_attempts'] = getattr(
            self, '_place_planning_attempts', [])
        grasp = ((closed.get('carry') or {}).get('grasp')) or {}
        grasp_evaluation = grasp.get('evaluation') or {}
        detection = grasp.get('detection') or {}
        report['search_leg'].update({
            'detection': detection,
            'unique_candidate_authorized': bool(detection.get('outcome') == 'authorized'),
            'independent_grasp_verified': bool(
                grasp_evaluation.get('independent_grasp_verified')),
        })
        report['evaluation']['object_id'] = (closed.get('evaluation') or {}).get('object_id')

        report['end_to_end_success'] = bool(
            closed.get('deliver_success')
            and report['search_leg']['unique_candidate_authorized']
            and report['search_leg']['independent_grasp_verified'])
        if not report['end_to_end_success']:
            report['fail_closed'] = True
            reasons.extend(
                f"closed_loop:{reason}" for reason in
                (closed.get('failure_reasons') or ['deliver_not_successful']))
            self._safe_hold('stage8: closed loop failed')
        else:
            self._safe_hold('stage8: end-to-end complete')
        return report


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
    node = EndToEndProbe()
    node.grasp_point_mode = arguments.grasp_point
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
        report['shelf_scene_sha256'] = hashlib.sha256(shelf_scene.read_bytes()).hexdigest()
        report['probe_source_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        if node.scene_model is not None:
            report['scene_model_sha256'] = hashlib.sha256(node.scene_model.read_bytes()).hexdigest()
        result = report
    except Exception as error:
        result = {'scope': 'stage8_end_to_end_known_map_closed_loop',
                  'mode': 'execute' if arguments.execute else 'plan_only',
                  'physical_verification': False, 'object_memory_used': False,
                  'fail_closed': True, 'failure_reasons': [f'probe_exception:{error}'],
                  'error': str(error), 'traceback': traceback.format_exc()}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (output / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2, default=str) + '\n')
    print(output / 'result.json')


if __name__ == '__main__':
    main()
