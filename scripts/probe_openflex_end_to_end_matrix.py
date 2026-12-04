#!/usr/bin/env python3
"""Stage 8 failure-injection matrix probe (Wave 1: search-leg conditions).

This is a thin, *additive* subclass of ``EndToEndProbe``.  It does not edit any
frozen Stage-6/7 probe.  It applies one deterministic injection selected by an
``--injection-json`` file:

* ``perception_edit`` - edits the live settled RGB-D frame with the Stage-3
  deterministic mechanism (``absent`` / ``wrong_class`` / ``occluded`` /
  ``ambiguous`` / ``invalid_depth``) and lets the *real* Stage-6 contract refuse;
* ``approach_order`` - visits the pickup viewpoint via a documented alternate
  (safe, on-axis) approach route before the normal approach;
* ``scene_variant`` - the caller passes a derived scene directory (random slot /
  unreachable grasp); the probe itself is unchanged.

Every run keeps the Stage-8 happy-path report fields and adds a ``matrix`` block
with the category, mechanism, the expected/observed named terminal and whether
the run fail-closed.  Success and failure both stay in the denominator.
"""

from __future__ import annotations

from copy import deepcopy
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import traceback

import rclpy

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_thesis_mujoco'))
sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_roboos_bridge'))

import probe_openflex_end_to_end as stage8_module  # noqa: E402
from probe_openflex_end_to_end import (  # noqa: E402
    EndToEndProbe,
    HOME_XY_YAW,
    KNOWN_DELIVERY_XY_YAW,
    CARRY_TURN_ROW_Y,
    PICKUP_VIEWPOINT_XY_YAW,
    OBSTACLE_CLEARANCE_M,
    APPROACH_TIMEOUT_SEC,
    APPROACH_SEGMENT_TIMEOUT_SEC,
)
from openflex_end_to_end_injection import (  # noqa: E402
    CATEGORY_EXPECTED_REASONS,
    EXPECTED_REASONS,
    approach_order_waypoints,
    edit_and_resolve,
    grasp_root_cause,
    reason_matches,
    summarize_place_candidates,
    unreachable_goal_waypoints,
)


class EndToEndMatrixProbe(EndToEndProbe):
    def __init__(self, injection=None):
        super().__init__()
        self.injection = dict(injection or {})
        self.kind = self.injection.get('kind')
        self.perception_injection = None
        # A perception-injected failure is deterministic under a fixed frame, so
        # do not run the Stage-8 millimetre nudge retries (they would only
        # re-navigate and re-hit the same edit).  This patches only the Stage-8
        # module global in this process; the frozen Stage-6/7 probes are untouched.
        category = (self.injection or {}).get('category')
        if self.kind == 'perception_edit' or category == 'unreachable_grasp':
            stage8_module.GRASP_NUDGES_XY = ((0.0, 0.0),)

    # -- perception injection ------------------------------------------------
    def _detect(self, color):
        context = super()._detect(color)
        if self.kind != 'perception_edit':
            return context
        edit = self.injection.get('edit')
        edited = edit_and_resolve(edit, context, color=color)
        context.update({
            'rgb': edited['rgb'],
            'depth_mm': edited['depth_mm'],
            'analysis': edited['analysis'],
            'resolution': edited['resolution'],
        })
        self.perception_injection = edited['perception_injection']
        return context

    # -- approach-order variation -------------------------------------------
    def _approach_waypoints(self, pickup_xy_yaw, turn_row_y):
        if self.kind == 'unreachable_goal':
            return unreachable_goal_waypoints(self.injection['unreachable_goal'])
        if self.kind != 'approach_order':
            return super()._approach_waypoints(pickup_xy_yaw, turn_row_y)
        return approach_order_waypoints(
            pickup_xy_yaw, turn_row_y,
            self.injection.get('pre_row_offset_m', 0.8))

    def _approach(self, pickup_xy_yaw, turn_row_y):
        report = super()._approach(pickup_xy_yaw, turn_row_y)
        if self.kind == 'unreachable_goal' and not report.get('approach_ok'):
            # Normalise the injected cell's terminal while keeping the raw
            # waypoint status/arrival/safety-stop evidence in the report.  A real
            # MuJoCo safety stop wins over the timeout attribution, and an
            # infrastructure failure (server unavailable / goal rejected) is
            # never relabelled as the injected navigation failure.
            failed = next((entry for entry in (report.get('waypoint_results') or [])
                           if not entry.get('ok')), None)
            raw_error = (failed or {}).get('error') or ''
            if report.get('safety_stop') is not None:
                report['error'] = 'mujoco_safety_stop'
            elif 'server unavailable' in raw_error or 'goal rejected' in raw_error:
                report['error'] = raw_error
            elif not report.get('error'):
                report['error'] = 'unreachable_goal'
        return report

    def run(self, shelf_scene_path, color, execute, output,
            obstacle_margin_m=OBSTACLE_CLEARANCE_M, phase='deliver',
            pickup_xy_yaw=PICKUP_VIEWPOINT_XY_YAW,
            delivery_xy_yaw=KNOWN_DELIVERY_XY_YAW,
            turn_row_y=CARRY_TURN_ROW_Y):
        report = super().run(
            shelf_scene_path, color, execute, output, obstacle_margin_m, phase,
            pickup_xy_yaw, delivery_xy_yaw, turn_row_y)
        report['matrix'] = self._matrix_block(report)
        return report

    # -- matrix bookkeeping --------------------------------------------------
    @staticmethod
    def _compact_reason(reason):
        """Keep a stable, short named terminal while the raw string stays in
        ``failure_reasons``.  ``approach_failed`` details are a large joint /
        contact dump, so reduce them to the response and contact bodies."""
        stage, _, detail = reason.partition(':')
        if stage == 'approach_failed' and detail.lstrip().startswith('{'):
            response = re.search(r"'response':\s*'([^']+)'", detail)
            bodies = re.search(r"'bodies':\s*\[([^\]]*)\]", detail)
            contact = ''
            if bodies:
                names = [part.strip().strip("'\"") for part in bodies.group(1).split(',')
                         if part.strip()]
                contact = ':contact=' + '+'.join(names)
            return 'approach_failed:' + (response.group(1) if response else 'unknown') + contact
        return reason

    def _observed_reason(self, report):
        search = report.get('search_leg') or {}
        detection = search.get('detection') or {}
        reasons = list(report.get('failure_reasons') or [])
        if detection.get('outcome') == 'failed' and detection.get('reason'):
            return detection.get('reason'), reasons
        if self.injection.get('category') == 'unreachable_grasp':
            # The frozen Stage-6 probe refuses the high-shelf candidate with the
            # real IK gate; the Stage-8 wrapper only propagates
            # ``upstream_carry_not_successful``.  Attribute the root cause, not
            # the propagation, while the full chain stays in ``failure_reasons``.
            root = grasp_root_cause(report)
            if root:
                return root, reasons
        # An authorized detection (``target_visible``) is not a failure terminal;
        # fall through to the first *named* failure reason, keeping its stage
        # prefix (e.g. ``approach_failed:...`` / ``closed_loop:...``) so an
        # early-leg failure is never reported without an attribution.
        for reason in reasons:
            if reason.startswith(('closed_loop:', 'approach_failed:',
                                  'detection:', 'probe_exception:')):
                return self._compact_reason(reason), reasons
        return None, reasons

    def _matrix_block(self, report):
        reason, reasons = self._observed_reason(report)
        category = self.injection.get('category', 'unknown')
        expected = list(
            self.injection.get('expected_reasons')
            or CATEGORY_EXPECTED_REASONS.get(category, [])
            or EXPECTED_REASONS.get(self.injection.get('edit'), []))
        block = {
            'scope': 'stage8_failure_injection_matrix',
            'category': category,
            'cell_id': self.injection.get('cell_id'),
            'repeat': self.injection.get('repeat'),
            'mechanism': self.injection.get('mechanism', self.kind),
            'expected_reasons': expected,
            'observed_reason': reason,
            'failure_reasons': reasons,
            'end_to_end_success': bool(report.get('end_to_end_success')),
            'fail_closed': bool(report.get('fail_closed')),
            'outcome': ('success' if report.get('end_to_end_success')
                        else ('fail_closed' if report.get('fail_closed')
                              else 'completed_without_success')),
            'physical_verification': False,
        }
        if self.perception_injection is not None:
            block['perception_injection'] = self.perception_injection
        closed = report.get('closed_loop') or {}
        plan = closed.get('place_plan') or {}
        if plan:
            place = {
                'place_paths_valid': plan.get('place_paths_valid'),
                'blocked_at': plan.get('blocked_at'),
                'release_rejected': plan.get('release_rejected'),
                'release_center_map': plan.get('release_center_map'),
                'destination_surface_geom': plan.get('destination_surface_geom'),
                'probe_result_path': plan.get('probe_result_path'),
            }
            probe_path = plan.get('probe_result_path')
            if probe_path and Path(probe_path).is_file():
                place['candidates'] = summarize_place_candidates(
                    json.loads(Path(probe_path).read_text()))
            block['place_plan'] = place
        if category == 'unreachable_grasp':
            root = grasp_root_cause(report)
            if root:
                block['root_cause'] = root
            block['grasp_attempts'] = [
                {'attempt': attempt.get('attempt'),
                 'failure_reasons': attempt.get('failure_reasons')}
                for attempt in (report.get('grasp_attempts') or [])]
        if category == 'navigation_failure':
            approach = report.get('approach') or {}
            failed = next((entry for entry in (approach.get('waypoint_results') or [])
                           if not entry.get('ok')), None)
            block['navigation'] = {
                'goal_xy_yaw': self.injection.get('unreachable_goal'),
                'timeout_sec': self.injection.get('nav_timeout_sec'),
                'raw_waypoint_status': (failed or {}).get('status'),
                'raw_waypoint_error': (failed or {}).get('error'),
                'arrived_xy_yaw': (failed or {}).get('arrived_xy_yaw'),
                'safety_stop': approach.get('safety_stop'),
            }
        if self.injection.get('blocker') is not None or self.injection.get('scene_dir'):
            scene_dir = self.injection.get('scene_dir')
            derivation_path = (Path(scene_dir) / 'derivation.json'
                               if scene_dir else None)
            if derivation_path is not None and derivation_path.is_file():
                scene_sha = report.get('scene_model_sha256')
                if scene_sha is None and getattr(self, 'scene_model', None) is not None:
                    scene_sha = hashlib.sha256(
                        Path(self.scene_model).read_bytes()).hexdigest()
                variant = {
                    'scene_dir': scene_dir,
                    'derivation_path': str(derivation_path),
                    'derivation_sha256': hashlib.sha256(
                        derivation_path.read_bytes()).hexdigest(),
                    'scene_model_sha256': scene_sha,
                }
                if self.injection.get('blocker') is not None:
                    variant['blocker'] = self.injection.get('blocker')
                block['scene_variant'] = variant
        # Attribution: a forced-failure cell passes when it fail-closed on an
        # expected named terminal (``*`` entries are named prefix families); a
        # condition cell records the observed terminal without forcing it.
        if expected:
            block['attribution_ok'] = bool(
                report.get('fail_closed') and reason_matches(reason, expected))
        else:
            # Condition cells (random slot / observation order) are allowed to
            # succeed; either a clean success or a named terminal is attributed.
            block['attribution_ok'] = bool(
                report.get('end_to_end_success') or reason is not None)
        return block


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--shelf-scene', type=Path, required=True)
    parser.add_argument('--scene-model', type=Path, default=None)
    parser.add_argument('--scene-config', type=Path, default=None)
    parser.add_argument('--color', default='red')
    parser.add_argument('--execute', action='store_true')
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
    parser.add_argument('--injection-json', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    arguments = parser.parse_args()

    if os.environ.get('ROS_DOMAIN_ID') != '83':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=83')
    injection = json.loads(arguments.injection_json.read_text())
    shelf_scene = arguments.shelf_scene.expanduser().resolve(strict=True)
    output = arguments.output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = EndToEndMatrixProbe(injection)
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
        report['injection'] = injection
        if node.scene_model is not None:
            report['scene_model_sha256'] = hashlib.sha256(node.scene_model.read_bytes()).hexdigest()
        result = report
    except Exception as error:
        result = {'scope': 'stage8_failure_injection_matrix',
                  'mode': 'execute' if arguments.execute else 'plan_only',
                  'physical_verification': False, 'object_memory_used': False,
                  'fail_closed': True, 'failure_reasons': [f'probe_exception:{error}'],
                  'error': str(error), 'traceback': traceback.format_exc(),
                  'injection': injection}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (output / 'result.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2, default=str) + '\n')
    print(output / 'result.json')


if __name__ == '__main__':
    main()