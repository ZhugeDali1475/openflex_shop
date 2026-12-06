#!/usr/bin/env python3
"""Stage 8.6 D3: natural-language ``search_and_pick`` on the v9 pure-vision chain.

This is a new derived probe.  It never edits the frozen Stage-6/7/8 probes or
the frozen v9 scene/config/assets.  It subclasses the audited
``ReliabilityProbe`` (D1) and replaces only the **search leg**:

* the deterministic "just go to the pickup viewpoint" approach is replaced by
  the **v9 known-map ``ActiveSearch``** over the frozen profile's
  ``route-reachable`` observation stands (``reachable_viewpoints()``), so the
  mission never drives the six named route-unreachable stands;
* each stand is observed with a fresh synchronized head-camera RGB-D frame and
  resolved by ``target_search_contract`` with ``object_id=None`` (the simulator
  identity is never used for selection), producing a pure-vision
  ``TargetObservation`` (``selected_object_id == null``);
* only after the search returns ``found`` does the inherited Stage-6 online
  visual grasp backend receive control; the Stage-7 carry / D1 placement chain
  then runs exactly as before.

The composite ``search_and_pick`` result is built by the ROS-free
``openflex_roboos_bridge.search_and_pick_result`` contract, so a found image
alone never becomes success: only an independently verified Stage-6 attachment
plus a safe stop produces ``outcome == "authorized"``.

Everything stays ``physical_verification=false``; failures are named and stay in
the denominator.
"""

from __future__ import annotations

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
import numpy as np
from action_msgs.msg import GoalStatus

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_thesis_mujoco'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_roboos_bridge'))

from probe_openflex_reliability import (  # noqa: E402
    D1B_DEFAULT_FEASIBILITY_DIR,
    D1B_MAX_STEPS,
    D1B_STEP_TIMEOUT_SEC,
    D1C_DROP_CLEARANCE_M,
    D1C_MIN_EDGE_MARGIN_M,
    D1E_DEFAULT_MAX_CANDIDATES,
    DEFAULT_LOOKUP_XY_M,
    DEFAULT_LOOKUP_YAW_RAD,
    DEFAULT_TARGET_SEARCH_XY_M,
    DEFAULT_TARGET_SEARCH_YAW_RAD,
    ReliabilityProbe,
)
from probe_openflex_end_to_end import (  # noqa: E402
    CARRY_TURN_ROW_Y,
    KNOWN_DELIVERY_XY_YAW,
    PICKUP_VIEWPOINT_XY_YAW,
)
from probe_openflex_visual_grasp_execute import (  # noqa: E402
    ACTIVE_ARM,
    CAMERA_FRAME,
    OBSTACLE_CLEARANCE_M,
)

from openflex_roboos_bridge.active_search import ActiveSearch  # noqa: E402
from openflex_roboos_bridge.known_map_contract import load_known_map_profile  # noqa: E402
from openflex_roboos_bridge.search_and_pick_result import (  # noqa: E402
    compose_search_and_pick_failure,
    compose_search_and_pick_result,
)
from openflex_roboos_bridge.target_search_contract import (  # noqa: E402
    CameraIntrinsics,
    CameraPose,
    analyze_frame,
    observation_from_resolution,
    resolve_search_target,
)

try:
    from openflex_thesis_msgs.msg import ControlMode
except ImportError:  # pragma: no cover - resolved in the sourced ROS environment
    ControlMode = None

DEFAULT_QUERY = '红色的快递盒'
DEFAULT_PROFILE = str(
    ROOT / 'openflex_ws/src/openflex_thesis/openflex_thesis_experiments'
    / 'config/known_map_profile.yaml')
SEARCH_TIMEOUT_SEC = 360.0
VIEWPOINT_NAV_TIMEOUT_SEC = 120.0
SETTLED_XY_M = 0.03
SETTLED_YAW_RAD = 0.05
# Freshness is measured in the receipt (wall monotonic) clock; the bridge may
# stamp frames in simulation time, a different domain from this node's clock.
MAX_FRAME_AGE_SEC = 2.0
# Full-frame usable-depth floor.  The authorized candidate already has a valid
# depth return; this only refuses a nearly depth-less frame (a broken/empty
# depth stream), so it is deliberately low yet still fail-closed.
MIN_DEPTH_VALID_FRACTION = 0.05


def rospy_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class D3SearchAndPickProbe(ReliabilityProbe):
    """D3 ``search_and_pick`` adapter over the v9 known-map search.

    The only behavioural change versus the D1 reliability probe is the search
    leg (:meth:`_approach` -> :meth:`_v9_known_map_search`).  Grasp, carry, place
    and every D1 gate are inherited unchanged.
    """

    def __init__(self):
        super().__init__()
        self.d3_query = DEFAULT_QUERY
        self.d3_color = 'red'
        self.d3_profile_path = None
        self.d3_profile_root = str(ROOT)
        self.d3_search_timeout_sec = SEARCH_TIMEOUT_SEC
        self.d3_viewpoint_nav_timeout_sec = VIEWPOINT_NAV_TIMEOUT_SEC
        self.d3_max_frame_age_sec = MAX_FRAME_AGE_SEC
        self.d3_min_depth_valid_fraction = MIN_DEPTH_VALID_FRACTION
        self.d3_search = None

    # -- v9 known-map search ------------------------------------------------
    def _settled_at(self, viewpoint) -> bool:
        base = self._base_pose()
        if base is None:
            return False
        dx = base[0] - float(viewpoint.position_xy[0])
        dy = base[1] - float(viewpoint.position_xy[1])
        dyaw = abs(math.atan2(math.sin(base[2] - float(viewpoint.yaw_rad)),
                              math.cos(base[2] - float(viewpoint.yaw_rad))))
        return math.hypot(dx, dy) <= SETTLED_XY_M and dyaw <= SETTLED_YAW_RAD

    def _analyze_at_viewpoint(self, query, color):
        """One fresh frame at the current stand -> pure-vision observation.

        Returns ``(resolution, observation_dict_or_None, depth_fraction,
        frame_receipt_monotonic, observation_error)``.  The observation is built
        by ``target_search_contract.observation_from_resolution`` so the camera
        and map coordinates come from the same audited back-projection as the
        v9 planner, and the identity is a frame-derived ``track_`` token with a
        null simulator object id.
        """
        color_message, depth_message, info_message, _joints, _odom, transform = \
            self._capture_frame()
        # Freshness is measured in the *receipt* clock (wall monotonic): the
        # bridge may stamp frames in simulation time, which is a different domain
        # from this standalone node's clock.  ``_capture_frame`` already gates
        # that the sample was received < 0.5 s ago, so this is a valid age.
        color_received_monotonic = float(self.samples['color'][1])
        rgb = np.frombuffer(color_message.data, dtype=np.uint8).reshape(
            color_message.height, color_message.width, 3).copy()
        depth = np.frombuffer(depth_message.data, dtype=np.uint16).reshape(
            depth_message.height, depth_message.width).copy()
        intrinsics = CameraIntrinsics.from_k(
            info_message.width, info_message.height, list(info_message.k))
        translation, rotation = transform.transform.translation, transform.transform.rotation
        camera_pose = CameraPose((translation.x, translation.y, translation.z),
                                 (rotation.x, rotation.y, rotation.z, rotation.w))
        analysis = analyze_frame(rgb, depth, intrinsics, camera_pose, color=color)
        resolution = resolve_search_target(analysis, query, color=color, object_id=None)
        depth_fraction = float(analysis.model_output.get('depth_valid_fraction', 0.0))
        observation = None
        observation_error = None
        if resolution.outcome == 'authorized':
            try:
                observation = observation_from_resolution(
                    resolution, intrinsics=intrinsics, camera_pose=camera_pose,
                    timestamp_sec=rospy_seconds(color_message.header.stamp),
                    camera_frame=CAMERA_FRAME, map_frame='map',
                    task_target=query, arm_name=ACTIVE_ARM, depth_frame_mm=depth)
            except Exception as error:  # noqa: BLE001 - named, fail-closed
                observation = None
                observation_error = f'{type(error).__name__}: {error}'
        return (resolution, observation.to_dict() if observation is not None else None,
                depth_fraction, color_received_monotonic, observation_error)

    def _v9_known_map_search(self) -> dict:
        report = {
            'scope': 'd3_v9_known_map_active_search',
            'request_id': f'd3_search_{int(time.time_ns())}',
            'query': self.d3_query, 'color': self.d3_color,
            'profile_path': self.d3_profile_path,
            'profile_root': self.d3_profile_root,
            'viewpoints_total': 0, 'viewpoints_observed': 0,
            'history': [], 'viewpoint_history': [],
            'outcome': None, 'detail': '',
            'target_observation': None, 'perception_track_id': None,
            'selected_object_id': None,
            'authorized': False, 'failure': None,
            'map_profile': None,
            'physical_verification': False, 'object_memory_used': False,
        }
        if not self.d3_profile_path:
            report['failure'] = 'no_route_reachable_viewpoint'
            report['detail'] = 'no known-map profile supplied'
            return report
        try:
            profile = load_known_map_profile(
                self.d3_profile_path, root=self.d3_profile_root, require_files=False)
            profile.validate_navigation_reachability(root=self.d3_profile_root)
            viewpoints = profile.reachable_viewpoints(root=self.d3_profile_root)
        except Exception as error:  # noqa: BLE001 - named, fail-closed
            report['failure'] = 'no_route_reachable_viewpoint'
            report['detail'] = f'{type(error).__name__}: {error}'
            return report
        report['map_profile'] = profile.to_dict()
        report['viewpoints_total'] = len(viewpoints)
        if not viewpoints:
            report['failure'] = 'no_route_reachable_viewpoint'
            report['detail'] = 'profile has no route-reachable viewpoint'
            return report

        search = ActiveSearch(
            viewpoints=viewpoints, max_frame_age_sec=float(self.d3_max_frame_age_sec),
            min_depth_valid_fraction=float(self.d3_min_depth_valid_fraction),
            deadline_sec=time.monotonic() + float(self.d3_search_timeout_sec))
        expected_mode = ('NAV2' if ControlMode is not None else None)
        while not search.finished:
            if time.monotonic() >= float(search.deadline_sec):
                report['failure'] = 'timeout'
                report['detail'] = 'd3 search deadline reached'
                break
            viewpoint = search.next_viewpoint()
            if viewpoint is None:
                break
            if ControlMode is not None:
                mode = self._ensure_mode(
                    ControlMode.NAV2,
                    'd3 v9 search: navigate to observation stand', timeout_sec=25.0)
                if not mode.get('accepted'):
                    report['failure'] = 'navigation_failure'
                    report['detail'] = f"nav2_mode_rejected:{mode.get('message')}"
                    break
            wrapper, error = self._navigate(
                (float(viewpoint.position_xy[0]), float(viewpoint.position_xy[1]),
                 float(viewpoint.yaw_rad)),
                timeout_sec=float(self.d3_viewpoint_nav_timeout_sec))
            entry = {'viewpoint_id': viewpoint.viewpoint_id,
                     'viewpoint': viewpoint.to_dict(),
                     'navigation_error': error,
                     'expected_control_mode': expected_mode}
            if wrapper is None:
                entry['ok'] = False
                report['viewpoint_history'].append(entry)
                report['failure'] = 'navigation_failure'
                report['detail'] = f'navigation failed at {viewpoint.viewpoint_id}: {error}'
                break
            entry['status'] = int(wrapper.status)
            entry['ok'] = bool(wrapper.status == GoalStatus.STATUS_SUCCEEDED)
            entry['settled'] = self._settled_at(viewpoint)
            arrived = self._base_pose()
            entry['arrived_xy_yaw'] = list(arrived) if arrived is not None else None
            diagnostic, _ = self._fresh_diagnostic(timeout_sec=1.5)
            if diagnostic is not None:
                entry['safety_stop'] = diagnostic.get('safety_stop')
            if not entry['ok'] or entry.get('safety_stop') is not None:
                report['viewpoint_history'].append(entry)
                report['failure'] = ('safety_stop' if entry.get('safety_stop') is not None
                                     else 'navigation_failure')
                report['detail'] = (
                    f'navigation failed at {viewpoint.viewpoint_id}: status={entry.get("status")}')
                break
            try:
                resolution, observation, depth_fraction, frame_received, obs_error = \
                    self._analyze_at_viewpoint(self.d3_query, self.d3_color)
            except Exception as error:  # noqa: BLE001 - named, fail-closed
                entry['observation_error'] = f'{type(error).__name__}: {error}'
                report['viewpoint_history'].append(entry)
                report['failure'] = 'localization_failure'
                report['detail'] = f'observation at {viewpoint.viewpoint_id} failed: {error}'
                break
            entry['resolution_outcome'] = resolution.outcome
            entry['resolution_reason'] = resolution.reason
            entry['selection_reason'] = resolution.selection_reason
            entry['depth_valid_fraction'] = depth_fraction
            entry['frame_received_monotonic'] = frame_received
            if obs_error is not None:
                # Authorized as a colour but not localizable into a graspable
                # observation: never submit it as a found target.
                entry['observation_error'] = obs_error
                report['viewpoint_history'].append(entry)
                report['failure'] = 'localization_failure'
                report['detail'] = (f'observation at {viewpoint.viewpoint_id} not '
                                    f'localizable: {obs_error}')
                break
            if observation is not None:
                entry['target_observation'] = observation
                report['target_observation'] = observation
                report['perception_track_id'] = observation.get('perception_track_id')
            decision = search.submit(
                viewpoint, frame_timestamp_sec=frame_received, now_sec=time.monotonic(),
                depth_valid_fraction=depth_fraction, resolution=resolution,
                settled=bool(entry['settled']))
            entry['decision'] = decision.to_dict()
            report['viewpoint_history'].append(entry)
            report['viewpoints_observed'] = search.report()['viewpoints_observed']
            if decision.finished:
                break

        machine = search.report()
        report['active_search_report'] = dict(machine)
        report['history'] = list(machine.get('history') or [])
        report['viewpoints_observed'] = machine.get('viewpoints_observed')
        report['viewpoints_total'] = machine.get('viewpoints_total', len(viewpoints))
        report['outcome'] = machine.get('outcome')
        if report['outcome'] == 'found' and report['target_observation'] is not None:
            report['authorized'] = True
            report['detail'] = report['detail'] or str(machine.get('detail') or '')
        elif report['outcome'] == 'found':
            # A found image that could not be turned into a pure-vision
            # observation is a localization failure, not a success.
            report['failure'] = 'localization_failure'
            report['detail'] = 'found candidate was not localizable into a visual observation'
        elif not report['failure'] and report['outcome'] is not None:
            report['detail'] = report['detail'] or str(machine.get('detail') or '')
        return report

    def _approach(self, pickup_xy_yaw, turn_row_y):
        """v9 known-map search first, then the inherited pickup approach."""
        self.d3_search = self._v9_known_map_search()
        if not self.d3_search.get('authorized'):
            return {'approach_ok': False,
                    'error': f"d3_search:{self.d3_search.get('failure') or 'not_authorized'}",
                    'd3_search': self.d3_search}
        report = super()._approach(pickup_xy_yaw, turn_row_y)
        report['d3_search'] = self.d3_search
        return report

    # -- run ----------------------------------------------------------------
    def _compose(self, report) -> dict:
        search = self.d3_search or {}
        closed = report.get('closed_loop') or {}
        carry = closed.get('carry') or {}
        grasp = carry.get('grasp') or {}
        evaluation = grasp.get('evaluation') or {}
        attached_arm = (evaluation.get('diagnostic_attached_arm')
                        or (grasp.get('diagnostic_after_grasp') or {}).get('attached_arm'))
        grasp_verified = bool(evaluation.get('independent_grasp_verified'))
        attachment_evidence_valid = bool(evaluation.get('attachment_evidence'))
        transport_safe = bool(carry.get('carry_success'))
        safety_stop = ((report.get('approach') or {}).get('safety_stop')
                       or carry.get('safety_stop')
                       or closed.get('safety_stop'))
        stopped = bool(
            report.get('end_to_end_success')
            or closed.get('deliver_success')
            or (grasp_verified and safety_stop is None))
        stopped_confirmed = bool(stopped and safety_stop is None)
        request_id = search.get('request_id') or f'd3_{int(time.time_ns())}'
        observation = search.get('target_observation')
        if observation is not None:
            return compose_search_and_pick_result(
                request_id=request_id, observation=observation, search_report=search,
                grasp={'grasp_verified': grasp_verified,
                       'transport_safe': transport_safe and carry.get('safety_stop') is None,
                       'attached_arm': attached_arm,
                       'attachment_evidence_valid': attachment_evidence_valid,
                       'fail_closed': bool(grasp.get('fail_closed')),
                       'evaluation_ref': 'closed_loop.carry.grasp.evaluation'},
                stopped_confirmed=stopped_confirmed,
                backend='stage6_online_visual_grasp_execute_NOT_PHYSICAL')
        return compose_search_and_pick_failure(
            request_id=request_id, search_report=search,
            detail='; '.join(report.get('failure_reasons') or []),
            stopped_confirmed=stopped_confirmed)

    def run(self, shelf_scene_path, color, execute, output,
            obstacle_margin_m=OBSTACLE_CLEARANCE_M, phase='deliver',
            pickup_xy_yaw=PICKUP_VIEWPOINT_XY_YAW,
            delivery_xy_yaw=KNOWN_DELIVERY_XY_YAW,
            turn_row_y=CARRY_TURN_ROW_Y):
        self.d3_color = color
        report = super().run(
            shelf_scene_path, color, execute, output, obstacle_margin_m, phase,
            pickup_xy_yaw, delivery_xy_yaw, turn_row_y)
        composite = self._compose(report)
        report['search_and_pick'] = composite
        report['d3'] = {
            'scope': 'd3_nl_v9_pure_vision_search_and_pick',
            'query': self.d3_query, 'color': color,
            'profile_path': self.d3_profile_path,
            'search': self.d3_search,
            'search_outcome': (self.d3_search or {}).get('outcome'),
            'authorized': bool((self.d3_search or {}).get('authorized')),
            'physical_verification': False,
        }
        return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--shelf-scene', type=Path, required=True)
    parser.add_argument('--scene-model', type=Path, default=None)
    parser.add_argument('--scene-config', type=Path, default=None)
    parser.add_argument('--query', default=DEFAULT_QUERY)
    parser.add_argument('--color', default='red')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--obstacle-margin', type=float, default=OBSTACLE_CLEARANCE_M)
    parser.add_argument('--grasp-point',
                        choices=('centroid', 'aabb_center', 'centroid_aabb_z',
                                 'support_top_mid'), default='support_top_mid')
    parser.add_argument('--retreat-lift-height', type=float, default=0.18)
    parser.add_argument('--feasibility-dir', type=Path,
                        default=D1B_DEFAULT_FEASIBILITY_DIR)
    parser.add_argument('--disable-d1b', action='store_true')
    parser.add_argument('--d1b-max-steps', type=int, default=D1B_MAX_STEPS)
    parser.add_argument('--docking-timeout', type=float, default=D1B_STEP_TIMEOUT_SEC)
    parser.add_argument('--d1b-lookup-xy-m', type=float, default=DEFAULT_LOOKUP_XY_M)
    parser.add_argument('--d1b-lookup-yaw-deg', type=float,
                        default=math.degrees(DEFAULT_LOOKUP_YAW_RAD))
    parser.add_argument('--d1b-search-xy-m', type=float, default=DEFAULT_TARGET_SEARCH_XY_M)
    parser.add_argument('--d1b-search-yaw-deg', type=float,
                        default=math.degrees(DEFAULT_TARGET_SEARCH_YAW_RAD))
    parser.add_argument('--release-drop-clearance', type=float, default=D1C_DROP_CLEARANCE_M)
    parser.add_argument('--d1c-min-edge-margin', type=float, default=D1C_MIN_EDGE_MARGIN_M)
    parser.add_argument('--disable-d1c', action='store_true')
    parser.add_argument('--d1c-frozen-place-search', action='store_true')
    parser.add_argument('--disable-d1e', action='store_true')
    parser.add_argument('--d1e-max-candidates', type=int, default=D1E_DEFAULT_MAX_CANDIDATES)
    parser.add_argument('--pickup-x', type=float, default=PICKUP_VIEWPOINT_XY_YAW[0])
    parser.add_argument('--pickup-y', type=float, default=PICKUP_VIEWPOINT_XY_YAW[1])
    parser.add_argument('--pickup-yaw', type=float, default=PICKUP_VIEWPOINT_XY_YAW[2])
    parser.add_argument('--delivery-x', type=float, default=KNOWN_DELIVERY_XY_YAW[0])
    parser.add_argument('--delivery-y', type=float, default=KNOWN_DELIVERY_XY_YAW[1])
    parser.add_argument('--delivery-yaw', type=float, default=KNOWN_DELIVERY_XY_YAW[2])
    parser.add_argument('--turn-row-y', type=float, default=CARRY_TURN_ROW_Y)
    parser.add_argument('--known-map-profile', type=Path, default=Path(DEFAULT_PROFILE))
    parser.add_argument('--known-map-root', type=Path, default=ROOT)
    parser.add_argument('--search-timeout', type=float, default=SEARCH_TIMEOUT_SEC)
    parser.add_argument('--viewpoint-nav-timeout', type=float, default=VIEWPOINT_NAV_TIMEOUT_SEC)
    parser.add_argument('--max-frame-age', type=float, default=MAX_FRAME_AGE_SEC)
    parser.add_argument('--min-depth-valid-fraction', type=float,
                        default=MIN_DEPTH_VALID_FRACTION)
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=83')
    shelf_scene = arguments.shelf_scene.expanduser().resolve(strict=True)
    output = arguments.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = D3SearchAndPickProbe()
    node.grasp_point_mode = arguments.grasp_point
    node.retreat_lift_height = arguments.retreat_lift_height
    node.d1b_max_steps = max(0, int(arguments.d1b_max_steps))
    node.docking_timeout_sec = float(arguments.docking_timeout)
    node.d1b_lookup_xy_m = float(arguments.d1b_lookup_xy_m)
    node.d1b_lookup_yaw_rad = math.radians(float(arguments.d1b_lookup_yaw_deg))
    node.d1b_target_search_xy_m = float(arguments.d1b_search_xy_m)
    node.d1b_target_search_yaw_rad = math.radians(float(arguments.d1b_search_yaw_deg))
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
            raise RuntimeError(f'D1-b feasibility dir missing: {node.feasibility_dir}')
    node.d3_query = arguments.query
    node.d3_color = arguments.color
    node.d3_profile_path = str(arguments.known_map_profile.expanduser().resolve())
    node.d3_profile_root = str(arguments.known_map_root.expanduser().resolve())
    node.d3_search_timeout_sec = float(arguments.search_timeout)
    node.d3_viewpoint_nav_timeout_sec = float(arguments.viewpoint_nav_timeout)
    node.d3_max_frame_age_sec = float(arguments.max_frame_age)
    node.d3_min_depth_valid_fraction = float(arguments.min_depth_valid_fraction)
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
        result = report
    except Exception as error:  # noqa: BLE001 - fail-closed, named
        result = {
            'scope': 'd3_nl_v9_pure_vision_search_and_pick',
            'mode': 'execute' if arguments.execute else 'plan_only',
            'physical_verification': False, 'object_memory_used': False,
            'fail_closed': True,
            'failure_reasons': [f'probe_exception:{error}'],
            'error': str(error), 'traceback': traceback.format_exc(),
        }
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (output / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2, default=str, allow_nan=False) + '\n')
    print(output / 'result.json')


if __name__ == '__main__':
    main()
