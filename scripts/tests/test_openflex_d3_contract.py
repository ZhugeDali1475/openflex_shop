"""ROS-free contract tests for Stage 8.6 D3 (NL -> skill -> v9 pure vision).

Covers the four gates the plan names for D3:

* **tool Schema** -- the model-facing allow-list is exactly one source of truth
  and can never express a request id, a timeout, a free coordinate or the
  simulator object id;
* **identity gate** -- a pure-vision ``search_and_pick`` result carries only a
  frame-derived ``track_`` identity, and a simulator identity is a hard refusal;
* **cancel / timeout** -- the v9 ``ActiveSearch`` terminal vocabulary is folded
  onto named, fail-closed reasons that stay in the denominator;
* **MCP parameter validation** -- the advertised (host-managed) surface is
  projected onto the registered model-facing arguments, so a decomposed skill
  call is validated exactly as the live adapter validates it.

Nothing here touches ROS or MuJoCo.
"""

import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

from openflex_roboos_bridge.active_search import (  # noqa: E402
    AMBIGUOUS, CANCELLED, FOUND, INVALID_DEPTH, NOT_FOUND, NOT_SETTLED, STALE_FRAME,
    TIMEOUT, ActiveSearch,
)
from openflex_roboos_bridge.evidence_schema import _reject_nonnull_sim_fields  # noqa: E402
from openflex_roboos_bridge.shelf_viewpoints import Viewpoint  # noqa: E402
from openflex_roboos_bridge.search_and_pick_result import (  # noqa: E402
    MODEL_FACING_TOOLS,
    NAMED_SEARCH_FAILURES,
    SearchAndPickContractError,
    classify_search_report,
    compose_search_and_pick_failure,
    compose_search_and_pick_result,
    identity_gate,
    model_facing_tool_schemas,
    validate_skill_call,
)
from openflex_roboos_bridge.tool_surface import (  # noqa: E402
    MODEL_FACING_ARGUMENTS,
    REGISTERED_VALUES,
    model_facing_tools,
    validate_model_facing_surface,
)


class FakeResolution:
    def __init__(self, outcome, reason, track=None, detail="detail"):
        self.outcome = outcome
        self.reason = reason
        self.selection_reason = detail
        self.selected_perception_track_id = track
        self.selected_object_id = None


def _viewpoint(viewpoint_id, center_y):
    return Viewpoint(viewpoint_id, (0.0, center_y), 0.0, 0.75,
                     (center_y - 0.25, center_y + 0.25))


def _search(*viewpoints, **overrides):
    values = dict(viewpoints=viewpoints, max_frame_age_sec=2.0,
                  min_depth_valid_fraction=0.2)
    values.update(overrides)
    return ActiveSearch(**values)


# ---------------------------------------------------------------------------
# 1. tool Schema
# ---------------------------------------------------------------------------

def advertised():
    """Shape of the real FastMCP advertisement for the six model-facing tools."""
    schema = lambda properties: {  # noqa: E731
        'type': 'object', 'properties': properties}
    return {
        'get_robot_state': schema({}),
        'observe_scene': schema({}),
        'navigate_to_target': schema({
            'target_id': {'type': 'string'}, 'request_id': {'type': 'string'},
            'timeout_sec': {'type': 'number'}}),
        'grasp_object': schema({
            'perception_track_id': {'type': 'string'}, 'request_id': {'type': 'string'},
            'timeout_sec': {'type': 'number'}}),
        'place_to_affordance': schema({
            'object_id': {'type': 'string'}, 'affordance_id': {'type': 'string'},
            'request_id': {'type': 'string'}, 'timeout_sec': {'type': 'number'}}),
        'search_and_pick': schema({
            'query': {'type': 'string'}, 'request_id': {'type': 'string'},
            'timeout_sec': {'type': 'number'}, 'color': {'type': 'string'}}),
    }


def test_model_facing_schemas_match_the_projected_server_surface():
    schemas = model_facing_tool_schemas()
    assert set(schemas) == set(MODEL_FACING_TOOLS)
    surface = model_facing_tools(advertised())
    # The declared schema is byte-for-byte the projection of the server surface:
    # the same allow-list is advertised to the model and enforced by the adapter.
    for name in MODEL_FACING_TOOLS:
        assert schemas[name] == surface[name]
    assert validate_model_facing_surface(schemas) is True


def test_declared_schema_never_offers_a_request_id_timeout_or_coordinate():
    schemas = model_facing_tool_schemas()
    for name, schema in schemas.items():
        assert schema['additionalProperties'] is False
        assert set(schema['properties']) == set(MODEL_FACING_ARGUMENTS[name])
        assert set(schema['required']) == set(MODEL_FACING_ARGUMENTS[name])
        for forbidden in ('request_id', 'timeout_sec', 'x', 'y', 'pose', 'path'):
            assert forbidden not in schema['properties']
    query = schemas['search_and_pick']['properties']['query']
    assert query['minLength'] == 1 and query['maxLength'] == 200
    assert schemas['search_and_pick']['properties']['color']['enum'] == \
        list(REGISTERED_VALUES['color'])


# ---------------------------------------------------------------------------
# 2. identity gate
# ---------------------------------------------------------------------------

def test_identity_gate_accepts_only_a_frame_derived_visual_identity():
    identity = identity_gate({
        'perception_track_id': 'track_abc123', 'color': 'red',
        'selected_object_id': None, 'mujoco_object_id': None,
        'source': 'rgbd_full_frame_color_search'})
    assert identity['perception_track_id'] == 'track_abc123'
    assert identity['selected_object_id'] is None
    assert identity['identity_source'] == 'visual_frame_candidate'


@pytest.mark.parametrize('observation', [
    {'perception_track_id': 'mujoco_thesis_item_01', 'source': 'rgbd'},
    {'perception_track_id': 'thesis_item_01', 'source': 'rgbd'},
    {'perception_track_id': 'track_abc', 'selected_object_id': 'thesis_item_01'},
    {'perception_track_id': 'track_abc', 'object_id': 'thesis_item_01'},
    {'perception_track_id': 'track_abc', 'source': 'oracle_pose'},
    {'perception_track_id': 'track_abc', 'source': 'mujoco_diagnostic'},
    None, {},
])
def test_identity_gate_refuses_a_simulator_identity(observation):
    with pytest.raises(SearchAndPickContractError):
        identity_gate(observation)


def test_grasp_skill_call_never_carries_the_simulator_object_id():
    validate_skill_call('grasp_object', {'perception_track_id': 'track_abc'})
    with pytest.raises(SearchAndPickContractError):
        validate_skill_call('grasp_object', {'object_id': 'thesis_item_01'})
    with pytest.raises(SearchAndPickContractError):
        validate_skill_call('grasp_object',
                            {'perception_track_id': 'track_abc',
                             'request_id': 'r1'})


# ---------------------------------------------------------------------------
# 3. cancel / timeout and named failure folding
# ---------------------------------------------------------------------------

def test_named_failure_vocabulary_contains_the_plan_terms():
    for term in ('target_absent', 'wrong_class', 'target_occluded',
                 'ambiguous_candidates', 'invalid_depth'):
        assert term in NAMED_SEARCH_FAILURES


def test_search_terminals_fold_onto_named_failures():
    assert classify_search_report({'outcome': 'found', 'history': []}) is None
    assert classify_search_report({'outcome': 'not_found',
                                   'history': [{'resolution_reason': 'wrong_class'}]}) == 'wrong_class'
    assert classify_search_report({'outcome': 'not_found', 'history': []}) == 'target_absent'
    assert classify_search_report({'outcome': 'ambiguous', 'history': []}) == 'ambiguous_candidates'
    assert classify_search_report({'outcome': 'invalid_depth', 'history': []}) == 'invalid_depth'
    assert classify_search_report({'outcome': 'stale_frame', 'history': []}) == 'stale_frame'
    assert classify_search_report({'outcome': 'not_settled', 'history': []}) == 'not_settled'
    assert classify_search_report({'outcome': 'timeout', 'history': []}) == 'timeout'
    assert classify_search_report({'outcome': 'cancelled', 'history': []}) == 'cancelled'
    assert classify_search_report({'outcome': None,
                                   'failure': 'navigation_failure'}) == 'navigation_failure'
    assert classify_search_report({'outcome': None, 'failure': 'safety_stop'}) == 'safety_stop'
    assert classify_search_report(None) == 'target_absent'


def test_machine_terminals_and_cancel_paths_are_named():
    left, right = _viewpoint('vp_left', 0.0), _viewpoint('vp_right', 0.5)
    found = _search(left, right)
    decision = found.submit(left, frame_timestamp_sec=100.0, now_sec=100.1,
                            depth_valid_fraction=0.9,
                            resolution=FakeResolution('authorized', 'target_visible', 'track_1'))
    assert decision.outcome == FOUND
    assert classify_search_report(found.report()) is None

    ambiguous = _search(left, right)
    decision = ambiguous.submit(left, frame_timestamp_sec=100.0, now_sec=100.1,
                                depth_valid_fraction=0.9,
                                resolution=FakeResolution('failed', 'ambiguous_candidates'))
    assert decision.outcome == AMBIGUOUS
    assert classify_search_report(ambiguous.report()) == 'ambiguous_candidates'
    assert ambiguous.next_viewpoint() is None


def test_stale_frame_not_settled_invalid_depth_and_timeout_are_named():
    left = _viewpoint('vp_left', 0.0)
    stale = _search(left)
    decision = stale.submit(left, frame_timestamp_sec=100.0, now_sec=105.0,
                            depth_valid_fraction=0.9,
                            resolution=FakeResolution('failed', 'target_absent'))
    assert decision.outcome == STALE_FRAME
    assert classify_search_report(stale.report()) == 'stale_frame'

    unsettled = _search(left)
    decision = unsettled.submit(left, frame_timestamp_sec=100.0, now_sec=100.1,
                                depth_valid_fraction=0.9, settled=False,
                                resolution=FakeResolution('authorized', 'target_visible', 'track_1'))
    assert decision.outcome == NOT_SETTLED
    assert classify_search_report(unsettled.report()) == 'not_settled'

    shallow = _search(left)
    decision = shallow.submit(left, frame_timestamp_sec=100.0, now_sec=100.1,
                              depth_valid_fraction=0.0,
                              resolution=FakeResolution('authorized', 'target_visible', 'track_1'))
    assert decision.outcome == INVALID_DEPTH
    assert classify_search_report(shallow.report()) == 'invalid_depth'

    timed = _search(left, deadline_sec=100.5)
    decision = timed.submit(left, frame_timestamp_sec=100.0, now_sec=101.0,
                            depth_valid_fraction=0.9,
                            resolution=FakeResolution('failed', 'target_absent'))
    assert decision.outcome == TIMEOUT
    assert classify_search_report(timed.report()) == 'timeout'


def test_cancel_is_an_explicit_named_terminal():
    machine = _search(_viewpoint('vp_left', 0.0), _viewpoint('vp_right', 0.5))
    decision = machine.cancel('operator cancel')
    assert decision.outcome == CANCELLED
    assert machine.finished is True
    assert machine.next_viewpoint() is None
    assert classify_search_report(machine.report()) == 'cancelled'


def test_exhausted_viewpoints_are_not_found_not_a_silent_success():
    machine = _search(_viewpoint('vp_left', 0.0), _viewpoint('vp_right', 0.5))
    while not machine.finished:
        viewpoint = machine.next_viewpoint()
        machine.submit(viewpoint, frame_timestamp_sec=100.0, now_sec=100.1,
                       depth_valid_fraction=0.9,
                       resolution=FakeResolution('failed', 'target_absent'))
    assert machine.outcome == NOT_FOUND
    assert classify_search_report(machine.report()) == 'target_absent'


# ---------------------------------------------------------------------------
# 4. composite result: a found frame never becomes success on its own
# ---------------------------------------------------------------------------

def _happy_search_result():
    return compose_search_and_pick_result(
        request_id='r1',
        observation={'perception_track_id': 'track_abc123', 'color': 'red',
                     'source': 'rgbd_full_frame_color_search',
                     'selected_object_id': None, 'mujoco_object_id': None},
        search_report={'outcome': 'found', 'color': 'red', 'viewpoints_total': 6,
                       'viewpoints_observed': 1,
                       'history': [{'resolution_reason': 'target_visible'}]},
        grasp={'grasp_verified': True, 'transport_safe': True,
               'attached_arm': 'right', 'attachment_evidence_valid': True,
               'fail_closed': False, 'evaluation_ref': 'closed_loop.carry.grasp.evaluation'},
        stopped_confirmed=True,
        backend='stage6_online_visual_grasp_execute_NOT_PHYSICAL')


def test_happy_composite_is_authorized_and_carries_no_truth_identity():
    result = _happy_search_result()
    assert result['success'] is True
    search = result['search']
    assert search['outcome'] == 'authorized'
    assert search['attachment_verified'] is True
    assert search['grasp']['grasp_verified'] is True
    assert search['grasp']['transport_safe'] is True
    assert search['selected_object_id'] is None
    assert result['physical_verification'] is False
    assert 'thesis_item_01' not in json.dumps(search)
    # Any simulator-identity field in the perception object must be null.
    _reject_nonnull_sim_fields(search)


def test_a_found_frame_without_a_verified_grasp_is_fail_closed():
    result = compose_search_and_pick_result(
        request_id='r2',
        observation={'perception_track_id': 'track_abc123', 'color': 'red',
                     'source': 'rgbd_full_frame_color_search'},
        search_report={'outcome': 'found', 'history': []},
        grasp={'grasp_verified': False, 'transport_safe': False,
               'attached_arm': None, 'attachment_evidence_valid': False,
               'fail_closed': True},
        stopped_confirmed=True, backend='stage6')
    assert result['success'] is False
    assert result['search']['outcome'] == 'grasp_backend_failed'
    assert result['search']['attachment_verified'] is False


def test_unstopped_motion_is_not_authorized():
    result = _happy_search_result()
    unstoppable = compose_search_and_pick_result(
        request_id='r3',
        observation={'perception_track_id': 'track_abc123', 'source': 'rgbd'},
        search_report={'outcome': 'found', 'history': []},
        grasp={'grasp_verified': True, 'transport_safe': True,
               'attached_arm': 'right', 'attachment_evidence_valid': True,
               'fail_closed': False},
        stopped_confirmed=False, backend='stage6')
    assert unstoppable['success'] is False
    assert 'stopped_not_confirmed' in unstoppable['failure_reasons']
    assert result['success'] is True


def test_failed_search_composite_is_named_and_never_authorized():
    result = compose_search_and_pick_failure(
        request_id='r4',
        search_report={'outcome': None, 'failure': 'navigation_failure', 'history': []},
        detail='approach_failed')
    assert result['success'] is False
    assert result['search']['outcome'] == 'navigation_failure'
    assert result['search']['attachment_verified'] is False
    assert result['search']['perception_track_id'] is None
    assert result['search']['selected_object_id'] is None
    assert 'navigation_failure' in result['failure_reasons']


def test_sim_identity_is_a_hard_contract_violation_not_a_recovery():
    with pytest.raises(SearchAndPickContractError):
        compose_search_and_pick_result(
            request_id='r5',
            observation={'perception_track_id': 'mujoco_thesis_item_01',
                         'source': 'mujoco_diagnostic_only_NOT_PHYSICAL'},
            search_report={'outcome': 'found', 'history': []},
            grasp={'grasp_verified': True, 'transport_safe': True,
                   'attached_arm': 'right', 'attachment_evidence_valid': True},
            stopped_confirmed=True, backend='stage6')


# ---------------------------------------------------------------------------
# 5. MCP parameter validation / NL skill-call gate
# ---------------------------------------------------------------------------

def test_adapter_validates_registered_skill_calls_like_the_mcp_boundary():
    validate_skill_call('search_and_pick', {'query': '红色的商品', 'color': 'red'})
    validate_skill_call('navigate_to_target', {'target_id': 'pickup_zone'})
    validate_skill_call('get_robot_state', {})


@pytest.mark.parametrize('name,arguments', [
    ('search_and_pick', {'query': '红色的商品', 'color': 'red', 'timeout_sec': 90.0}),
    ('search_and_pick', {'query': '红色的商品', 'color': 'red', 'request_id': 'r1'}),
    ('search_and_pick', {'query': '红色的商品', 'color': 'red', 'x': 1.0}),
    ('search_and_pick', {'query': '红色的商品', 'color': 'red', 'pose': [0, 0, 0]}),
    ('search_and_pick', {'query': '红色的商品', 'color': 'purple'}),
    ('search_and_pick', {'query': '红色的商品', 'color': 'red', 'color2': 'blue'}),
    ('search_and_pick', {'query': '', 'color': 'red'}),
    ('search_and_pick', {'query': '   ', 'color': 'red'}),
    ('search_and_pick', {'color': 'red'}),
    ('search_and_pick', '红色的商品'),
    ('navigate_to_target', {'target_id': 'sim_delivery_top_right'}),
    ('navigate_to_target', {'target_id': 'pickup_zone', 'x': 1.0}),
    ('teleport_object', {'x': 1.0, 'y': 2.0, 'z': 3.0}),
    ('search_and_pick', {'query': '红色的商品', 'color': 'red', 'speed': float('inf')}),
])
def test_adapter_rejects_a_leaking_or_nonregistered_skill_call(name, arguments):
    with pytest.raises((SearchAndPickContractError, ValueError)):
        validate_skill_call(name, arguments)


def test_query_must_be_bounded_finite_natural_language():
    validate_skill_call('search_and_pick', {'query': 'x' * 200, 'color': 'red'})
    with pytest.raises(SearchAndPickContractError):
        validate_skill_call('search_and_pick', {'query': 'x' * 201, 'color': 'red'})


def test_mcp_server_advertisement_projects_to_the_registered_arguments():
    surface = model_facing_tools(advertised())
    assert set(surface) == set(MODEL_FACING_TOOLS)
    for tool in ('navigate_to_target', 'grasp_object', 'place_to_affordance', 'search_and_pick'):
        assert 'request_id' not in surface[tool]['properties']
        assert 'timeout_sec' not in surface[tool]['properties']
    grasp = surface['grasp_object']
    assert set(grasp['properties']) == {'perception_track_id'}
    assert 'object_id' not in grasp['properties']


def test_mcp_server_enable_gates_are_enforced_when_mcp_is_importable():
    pytest.importorskip('mcp')
    sys.path.insert(0, str(ROOT / 'openflex_ws/src/openflex_thesis/openflex_roboos_bridge'))
    from openflex_roboos_bridge import mcp_server  # noqa: E402

    with pytest.raises(ValueError, match='Manipulation requires'):
        mcp_server.create_server(enable_manipulation=True)
    with pytest.raises(ValueError, match='Placement requires'):
        mcp_server.create_server(enable_placement=True)
    # A fully enabled server advertises the composite skill for the host to query.
    server = mcp_server.create_server(enable_navigation=True, enable_manipulation=True,
                                      enable_placement=True)
    assert server is not None
