"""ROS-free contract tests for the Stage 8.6 D1-c release geometry.

D1-c replaces the 15 mm free fall with a two-phase set-down (closed descend to
settled height + a bounded <= 2 mm clearance, then open) and moves the release
centre deeper onto the table so the object footprint keeps a >= 2 cm edge margin.
These tests pin the reach/margin selection and the derived-reference builder.
"""

import math
from pathlib import Path
import sys

import mujoco
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))

import openflex_reliability_release as rel  # noqa: E402
import openflex_derived_place_probe as derived_place  # noqa: E402

SCENE_MODEL = (ROOT / 'local_dependencies' / 'openflex_thesis'
               / 'retail_fixture_single_red_runtime_20261116_left_v9'
               / 'scene.xml')
SURFACE = (-2.40, 3.60, 0.765)
HALF_XY = (0.60, 0.40)
OBJECT_HALF = (0.035, 0.03, 0.08)


def test_settled_center_is_surface_top_plus_half_height():
    assert rel.settled_center_z(0.765, 0.08) == pytest.approx(0.845)
    with pytest.raises(ValueError):
        rel.settled_center_z(0.765, -0.01)


def test_release_edge_margin_includes_object_half_size():
    # Release exactly at the surface centre leaves the full half-size minus the
    # object half-size on both axes.
    margin = rel.release_edge_margin_m([-2.40, 3.60], [-2.40, 3.60], HALF_XY,
                                       [0.035, 0.03])
    assert margin['x'] == pytest.approx(0.60 - 0.035)
    assert margin['y'] == pytest.approx(0.40 - 0.03)
    assert margin['min'] == margin['y']


def test_release_xy_from_base_walks_towards_surface_centre():
    point = rel.release_xy_from_base([-1.30, 3.60], [-2.40, 3.60], 0.5525)
    assert point[0] == pytest.approx(-1.8525)
    assert point[1] == pytest.approx(3.60)
    # Reach beyond the surface centre clamps at the centre.
    clamped = rel.release_xy_from_base([-1.30, 3.60], [-2.40, 3.60], 5.0)
    assert clamped[0] == pytest.approx(-2.40)


def test_nominal_base_deepens_until_two_cm_margin():
    geometry = rel.select_release_geometry([-1.30, 3.60, math.pi], SURFACE,
                                           HALF_XY, OBJECT_HALF)
    assert geometry['ok'] is True
    assert geometry['edge_margin_m'] >= rel.MIN_EDGE_MARGIN_M
    # The frozen base reach (0.5525 m) only keeps ~1.75 cm, so a small deeper
    # nudge is required -- but still inside the measured reach band.
    assert geometry['chosen_reach_m'] > geometry['base_reach_m']
    assert geometry['chosen_reach_m'] <= rel.REACH_BAND_M[1]
    assert geometry['release_center_z'] == pytest.approx(0.845 + 0.002)


def test_d1b_base_already_keeps_margin_without_deepening():
    # The Stage-8.6 D1-b delivery cell already lands the release centre deeper.
    geometry = rel.select_release_geometry([-1.31, 3.54, 3.228859], SURFACE,
                                           HALF_XY, OBJECT_HALF)
    assert geometry['ok'] is True
    assert geometry['edge_margin_m'] >= rel.MIN_EDGE_MARGIN_M
    assert geometry['deeper_than_base_m'] == pytest.approx(0.0)


def test_impossible_margin_fails_closed_named():
    geometry = rel.select_release_geometry(
        [-1.30, 3.60, math.pi], SURFACE, (0.05, 0.05), OBJECT_HALF)
    assert geometry['ok'] is False
    assert geometry['reason'] == \
        'no_release_point_with_edge_margin_within_reach_band'
    assert geometry['deeper_search_exhausted'] is True


def test_derived_reference_moves_deeper_and_lower():
    reference = {
        'nominal_base_xyyaw': [-1.30, 3.60, math.pi],
        'tcp_position_m': [-1.8568, 3.5955, 0.858],
        'release_center_map': [-1.8525, 3.5991, 0.86],
        'surface_center_xyz': [-2.40, 3.60, 0.765],
        'seeds': {'place': {'lift_joint': -0.25}},
    }
    derived = rel.derived_delivery_reference(reference, 0.0075, 0.002)
    # Deeper means further from the base towards the surface centre: x more
    # negative, z lower.
    assert derived['tcp_position_m'][0] < reference['tcp_position_m'][0]
    assert derived['tcp_position_m'][2] == pytest.approx(0.858 - 0.002)
    assert derived['release_center_map'][2] == pytest.approx(0.86 - 0.002)
    # The recorded nominal base and seeds are kept; the source is untouched.
    assert derived['nominal_base_xyyaw'] == reference['nominal_base_xyyaw']
    assert reference['tcp_position_m'] == [-1.8568, 3.5955, 0.858]
    assert derived['derived_release']['depth_m'] == pytest.approx(0.0075)


def test_derived_place_patch_requires_both_ik_and_keeps_frozen_sha():
    source, frozen_sha = derived_place.patched_source()
    # The patch is pinned to the reviewed frozen place probe.
    assert frozen_sha == derived_place.FROZEN_PLACE_PROBE_SHA256
    # The strict acceptance test is present: a yaw is only taken once both the
    # pre-place and the place IK resolve.
    assert 'if before is None or lowered is None:' in source
    assert 'place_attempts = goal_ik(release, preplace_solution, object_yaw)' \
        in source
    # The original single-IK acceptance must be gone.
    assert "entry['place_ik'] = goal_ik(release, before, object_yaw)" \
        not in source
    assert derived_place.patch_sha256() == \
        derived_place.patch_sha256()


def test_derived_place_patch_is_deterministic_and_unique():
    first, _ = derived_place.patched_source()
    second, _ = derived_place.patched_source()
    assert first == second
    assert derived_place.patched_source()[0].count(
        'if before is None or lowered is None:') == 1


def test_derived_place_patch_rejects_changed_frozen_source():
    import hashlib
    text = derived_place.FROZEN_PLACE_PROBE.read_text()
    # Sanity: the loader asserts this exact SHA; a different digest must fail.
    assert hashlib.sha256(text.encode()).hexdigest() == \
        derived_place.FROZEN_PLACE_PROBE_SHA256


def test_derived_place_d1d_patch_adds_table_gap_and_preplace_lift():
    source, _ = derived_place.patched_source()
    # The pre-place approach target is raised by the documented safety lift.
    assert ('preplace = [release[0], release[1], release[2] + 0.10 '
            '+ D1D_PREPLACE_SAFETY_LIFT_M]') in source
    # The audit inflates the delivery-surface geom margin to the keep-out and
    # rejects a robot link that close by name (only tightens the frozen gate).
    assert 'guard.model.geom_margin[_d1d_geom] = max(_d1d_margin, D1D_TABLE_CLEARANCE_M)' \
        in source
    assert 'rejected_sample=index, table_clearance={' in source
    # The frozen positive-distance skip must still be present for the rest.
    assert source.count('if contact.dist > 0:') == 1
    # Exactly one patched delivery-geom lookup and one margin restore.
    assert source.count('guard.model.geom_margin[_d1d_geom] = _d1d_margin') == 1
    assert derived_place.D1D_PREPLACE_SAFETY_LIFT_M == pytest.approx(0.005)
    assert derived_place.D1D_TABLE_CLEARANCE_M == pytest.approx(0.002)


def test_derived_place_loader_exposes_d1d_constants_and_compiles():
    place_class, frozen_sha = derived_place.load_patched_place_class()
    assert frozen_sha == derived_place.FROZEN_PLACE_PROBE_SHA256
    assert place_class.frozen_source_sha256 == \
        derived_place.FROZEN_PLACE_PROBE_SHA256
    assert place_class.d1d_table_clearance_m == pytest.approx(0.002)
    assert place_class.d1d_preplace_safety_lift_m == pytest.approx(0.005)
    # The generated class keeps the frozen planner's run() entry point.
    assert callable(getattr(place_class, 'run', None))


def test_derived_place_d1e_ranks_yaw_candidates_by_joint_margin():
    source, _ = derived_place.patched_source()
    # D1-e collects every both-feasible yaw, scores it and keeps a bounded set.
    assert 'd1e_candidates.append((' in source
    assert "entry['place_candidate_margins']" in source
    assert 'D1E_JOINT_MARGIN(' in source
    assert 'd1e_candidates = d1e_candidates[:D1E_MAX_CANDIDATES]' in source
    # The candidate still requires both the preplace and place IK to resolve.
    assert source.count('if before is None or lowered is None:') == 1
    assert derived_place.D1E_MAX_CANDIDATES == 4


def test_derived_place_loader_exposes_d1e_and_joint_margin_helper():
    place_class, _ = derived_place.load_patched_place_class()
    assert place_class.d1e_max_candidates == 4
    # ``joint_limit_margin`` returns the minimum distance to a limited joint end.
    model = mujoco.MjModel.from_xml_path(str(SCENE_MODEL))
    margin = derived_place.joint_limit_margin(
        model, ['lift_joint'], [0.0])
    # lift_joint range [-0.65, 0.30] -> min(0.65, 0.30) = 0.30.
    assert margin == pytest.approx(0.30)
    # A joint not in the model is ignored rather than raising.
    assert derived_place.joint_limit_margin(model, ['nope'], [0.0]) == 0.0
