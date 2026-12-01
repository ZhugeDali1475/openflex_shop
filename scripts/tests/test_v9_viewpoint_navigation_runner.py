"""Pure-helper tests for the v9 viewpoint navigation runner."""

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

from run_openflex_v9_viewpoint_navigation import (  # noqa: E402
    _quaternion_from_yaw,
    _yaw_error,
)


def test_quaternion_from_yaw_matches_ninety_degrees():
    qx, qy, qz, qw = _quaternion_from_yaw(-math.pi / 2.0)
    assert qx == 0.0 and qy == 0.0
    assert math.isclose(qz, -math.sqrt(0.5), rel_tol=1e-9)
    assert math.isclose(qw, math.sqrt(0.5), rel_tol=1e-9)


def test_yaw_error_wraps_around_pi():
    assert math.isclose(_yaw_error(0.0, 0.0), 0.0)
    assert math.isclose(_yaw_error(math.pi - 0.01, -math.pi + 0.01), 0.02, rel_tol=1e-6)
    assert math.isclose(_yaw_error(3.0, -3.0), 2.0 * math.pi - 6.0, rel_tol=1e-9)
