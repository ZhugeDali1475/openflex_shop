"""Offline contract tests for the isolated condition-B ``/localization_ok`` source.

The node itself needs rclpy, but the two behaviours that matter for safety are
pure functions of its state, so they are exercised through the unbound methods
with a lightweight stand-in.  The gate must accept *only* a fresh ground-truth
``map->odom`` transform and must fail closed otherwise.
"""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

tf2 = pytest.importorskip("tf2_msgs.msg")
geometry = pytest.importorskip("geometry_msgs.msg")
from publish_truth_localization_ok import TruthLocalizationOk  # noqa: E402


def _stand_in(freshness_sec=2.0):
    return SimpleNamespace(
        truth_parent="map", truth_child="odom",
        last_truth_wall=None, freshness_sec=freshness_sec)


def _transform(parent, child):
    transform = geometry.TransformStamped()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    return transform


def test_gate_is_closed_before_any_truth_tf_arrives():
    gate = _stand_in()
    assert TruthLocalizationOk._is_fresh(gate, 100.0) is False


def test_only_the_truth_map_to_odom_edge_opens_the_gate():
    gate = _stand_in()
    message = tf2.TFMessage()
    message.transforms = [_transform("odom", "base_link"),
                          _transform("base_link", "some_sensor")]
    TruthLocalizationOk._on_tf(gate, message)
    assert gate.last_truth_wall is None

    message = tf2.TFMessage()
    message.transforms = [_transform("map", "odom")]
    TruthLocalizationOk._on_tf(gate, message)
    assert gate.last_truth_wall is not None


def test_gate_fails_closed_as_the_truth_tf_goes_stale():
    gate = _stand_in(freshness_sec=2.0)
    gate.last_truth_wall = 100.0
    assert TruthLocalizationOk._is_fresh(gate, 100.0) is True
    assert TruthLocalizationOk._is_fresh(gate, 101.9) is True
    assert TruthLocalizationOk._is_fresh(gate, 102.1) is False
