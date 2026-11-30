"""Boundary-aware shelf viewpoint tests.

The v9 room has an open ``y = 0`` floor edge: the simulated MID-360 can never
return a point below it, so a stand whose padded footprint overhangs that edge
can never be certified free.  ``generate_shelf_viewpoints`` therefore accepts a
navigable region and shifts the stand set until every padded footprint is inside
it, without losing lateral coverage of the shelf.
"""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "openflex_ws/src/openflex_thesis/openflex_roboos_bridge"))

from openflex_roboos_bridge.shelf_viewpoints import (  # noqa: E402
    ShelfViewpointError,
    generate_shelf_viewpoints,
)
from openflex_roboos_bridge.visual_grasp_planning import Aabb  # noqa: E402


SHELF = Aabb(min_xyz=(-1.5025, 0.25, 0.0), max_xyz=(-0.6975, 2.11, 1.65))
BOUNDS = (-2.95, 2.95, 0.30, 3.95)
HALF_EXTENT = (0.48, 0.47)
KW = dict(standoff_m=0.75, lateral_step_m=0.30, horizontal_fov_rad=1.2217304764,
          clearance_m=0.05, id_prefix="shelf_view_test")


def test_bounds_shift_stand_set_inside_navigable_region():
    viewpoints = generate_shelf_viewpoints(
        [SHELF], navigable_bounds=BOUNDS, footprint_half_extent_m=HALF_EXTENT, **KW)
    assert len(viewpoints) == 6
    for viewpoint in viewpoints:
        x, y = viewpoint.position_xy
        assert BOUNDS[2] + HALF_EXTENT[1] <= y <= BOUNDS[3] - HALF_EXTENT[1]
        assert BOUNDS[0] + HALF_EXTENT[0] <= x <= BOUNDS[1] - HALF_EXTENT[0]
    # Lateral coverage of the shelf is preserved after the shift.
    assert viewpoints[0].covered_y[0] <= SHELF.min_xyz[1] + 1e-9
    assert viewpoints[-1].covered_y[1] >= SHELF.max_xyz[1] - 1e-9


def test_unbounded_call_is_unchanged():
    plain = generate_shelf_viewpoints([SHELF], **KW)
    assert len(plain) == 6
    # Lowest original stand straddles the open floor edge.
    assert plain[0].position_xy[1] < BOUNDS[2] + HALF_EXTENT[1]


def test_impossible_bounds_raise():
    with pytest.raises(ShelfViewpointError):
        generate_shelf_viewpoints(
            [SHELF], navigable_bounds=(-2.95, 2.95, 1.80, 3.95),
            footprint_half_extent_m=HALF_EXTENT, **KW)
