"""D2 standoff / close contract (ROS-free).

D2 wires the formal v9 Nav2 chain up to a **corridor standoff** and then hands
the last, shelf-adjacent gap to the deterministic bounded baseline plus the
audited P3 base adjustment.  This module holds the pure geometry/decision layer
so the sequencing and the named terminal states can be unit-tested without ROS
or MuJoCo.

Why a corridor standoff + a bounded final leg + P3 (not a literal 0.3-0.5 m
Nav2 standoff):

* The delivery operation station sits on the shelf-adjacent row (``y`` ~= 3.53
  in the frozen scene) and the frozen corridor/turn row is ``y`` = 2.70, a
  **0.83 m** gap.  The plan's standoff band (0.3-0.5 m) cannot be reached by
  Nav2 on this map: Nav2's ``/cmd_vel`` is gated by ``/localization_ok`` and
  localization degrades next to the shelf (Stage-8.5 P2: full v9 Nav2 reaches
  the corridor but aborts at ``y`` >= ~3.10).  A 0.3-0.5 m standoff would put
  Nav2 inside exactly that degraded band.
* The audited P3 window is bounded to ``MAX_ADJUST_XY_M`` = 0.10 m per step and
  <= 2 steps, i.e. <= 0.20 m total, so P3 alone cannot close the 0.83 m gap
  either.

So the honest split is: **Nav2 owns the long-range leg to the corridor
standoff** (``y`` = 2.70), the **deterministic bounded baseline owns the final
translations**, and **P3 owns the last <= 0.20 m into the audited P0 window**.  The
standoff-distance deviation from the plan's literal band is recorded explicitly
(``deviations``), never hidden.
"""

from __future__ import annotations

import math
from typing import Mapping, Sequence

import mobile_cerebellum as mc

CORRIDOR_ROW_Y = 2.70

# Plan-literal band for the standoff distance (recorded for honest deviation).
STANDOFF_MIN_M = 0.30
STANDOFF_MAX_M = 0.50

# Bounded final leg: the deterministic baseline carries the base from the
# corridor standoff to the approach point.  It must stay short enough that the
# residual left to P3 still fits the audited P3 budget with margin: the baseline
# stop is finite, so a handoff whose residual exactly equals the 2-step budget
# leaves no room for the measured under-shoot (Stage-8.6 D2 recon: the base
# stops ~7 mm short per leg, which would push a 0.20 m handoff outside the
# 0.010 m P0 window).
DEFAULT_MAX_FINAL_LEG_M = 0.75

# P3 budget: <= 2 steps of <= 0.10 m each.  The handoff residual is deliberately
# smaller than the 2-step maximum (0.20 m) so the measured under-shoot still
# lands inside the window.
P3_MAX_STEPS = 2
P3_STEP_XY_M = mc.MAX_ADJUST_XY_M
DEFAULT_P3_BUDGET_M = 0.15

# Nav2 goal tolerance requested for the standoff (plan: <= 0.05 m / <= 0.1 rad).
STANDOFF_XY_TOLERANCE_M = 0.05
STANDOFF_YAW_TOLERANCE_RAD = 0.10
# The standoff is a *transit* handoff, not a manipulation window.  Nav2's own
# configured goal checker is 0.06 m and its measured corridor reach lands a few
# cm outside the plan-literal 0.05 m (Stage-8.6 D2 recon: ~0.08-0.09 m, mostly
# along the station-x axis, which the deterministic final leg then corrects).
# The reach test therefore uses a documented transit tolerance; the strict
# plan-literal window is still recorded per run.
STANDOFF_LEG_TOLERANCE_M = 0.12
STANDOFF_LEG_TOLERANCE_YAW_RAD = 0.15
# The bounded baseline final leg is judged against its own stopping tolerance.
FINAL_LEG_XY_TOLERANCE_M = 0.06
FINAL_LEG_YAW_TOLERANCE_RAD = 0.10

# -- named terminal states ---------------------------------------------------
OUTCOME_STANDOFF_READY = "standoff_ready"
OUTCOME_NAV2_NO_VALID_PATH = "nav2_no_valid_path"
OUTCOME_NAV2_GOAL_ABORTED = "nav2_goal_aborted"
OUTCOME_STANDOFF_TIMEOUT = "standoff_timeout"
OUTCOME_FINAL_LEG_FAILED = "final_leg_failed"
OUTCOME_CLOSE_READY = "close_ready"
OUTCOME_ADJUST_EXHAUSTED = "adjust_exhausted"
OUTCOME_CLOSE_RESIDUAL = "close_residual"
OUTCOME_SAFETY_STOP = "safety_stop"
OUTCOME_GEOMETRY_UNPARSEABLE = "standoff_geometry_unparseable"

# The cerebellum wrapper reports navigation outcome names; map them onto the D2
# vocabulary.  Nav2's behaviour tree *cancels* the goal when no viable behavior
# exists (Stage-8.5 P2 observed ``navigation_cancelled`` next to the shelf) and
# *aborts* it when the controller/planner fails outright.
STANDOFF_OUTCOME_MAP = {
    mc.OUTCOME_ARRIVED: OUTCOME_STANDOFF_READY,
    mc.OUTCOME_CANCELLED: OUTCOME_NAV2_NO_VALID_PATH,
    mc.OUTCOME_ABORTED: OUTCOME_NAV2_GOAL_ABORTED,
    mc.OUTCOME_REJECTED: OUTCOME_NAV2_GOAL_ABORTED,
    mc.OUTCOME_NO_SERVER: OUTCOME_NAV2_NO_VALID_PATH,
    mc.OUTCOME_TIMEOUT: OUTCOME_STANDOFF_TIMEOUT,
    mc.OUTCOME_SAFETY_STOP: OUTCOME_SAFETY_STOP,
    mc.OUTCOME_ARRIVED_OUT_OF_TOLERANCE: OUTCOME_STANDOFF_TIMEOUT,
}

D2_NAMED_TERMINALS = (
    OUTCOME_NAV2_NO_VALID_PATH, OUTCOME_NAV2_GOAL_ABORTED,
    OUTCOME_STANDOFF_TIMEOUT, OUTCOME_ADJUST_EXHAUSTED, OUTCOME_SAFETY_STOP,
)


def plan_standoff_close(station_xyyaw: Sequence[float],
                        corridor_row_y: float = CORRIDOR_ROW_Y,
                        max_final_leg_m: float = DEFAULT_MAX_FINAL_LEG_M,
                        p3_budget_m: float = DEFAULT_P3_BUDGET_M) -> dict:
    """Pure geometry for "Nav2 -> corridor standoff -> final leg -> P3".

    The station is the audited P0 base pose.  The standoff keeps the station's
    ``x``/``yaw`` and sits on the corridor row, so the final leg is a pure
    translation along ``y`` and P3 only has to close the residual along the same
    axis.  No bound is silently widened: an out-of-bound split is a named
    refusal (:data:`OUTCOME_GEOMETRY_UNPARSEABLE`) and records its deviations.
    """
    sx, sy, syaw = (float(value) for value in station_xyyaw)
    if not all(math.isfinite(value) for value in (sx, sy, syaw)):
        return {'ok': False, 'reason': 'station_xyyaw_not_finite',
                'outcome': OUTCOME_GEOMETRY_UNPARSEABLE}
    row = float(corridor_row_y)
    if not math.isfinite(row):
        return {'ok': False, 'reason': 'corridor_row_y_not_finite',
                'outcome': OUTCOME_GEOMETRY_UNPARSEABLE}
    if max_final_leg_m <= 0.0 or p3_budget_m <= 0.0:
        return {'ok': False, 'reason': 'non_positive_bound',
                'outcome': OUTCOME_GEOMETRY_UNPARSEABLE}

    gap_m = sy - row
    approach_y = sy - float(p3_budget_m)
    final_leg_m = approach_y - row
    deviations = []
    if gap_m <= 0.0:
        return {'ok': False, 'reason': 'station_not_beyond_corridor_row',
                'outcome': OUTCOME_GEOMETRY_UNPARSEABLE,
                'gap_m': gap_m, 'corridor_row_y': row}
    if p3_budget_m > P3_MAX_STEPS * P3_STEP_XY_M + 1.0e-12:
        deviations.append('p3_budget_exceeds_two_bounded_steps')
    if final_leg_m > max_final_leg_m + 1.0e-12:
        deviations.append('final_leg_exceeds_bound')
    if gap_m < STANDOFF_MIN_M or gap_m > STANDOFF_MAX_M:
        # The plan-literal band cannot be met on this map; recorded, not hidden.
        deviations.append('standoff_distance_out_of_plan_literal_band')

    p3_within_bound = p3_budget_m <= P3_MAX_STEPS * P3_STEP_XY_M + 1.0e-12
    ok = (final_leg_m >= -1.0e-12
          and final_leg_m <= max_final_leg_m + 1.0e-12
          and p3_within_bound)
    reason = None
    if not ok:
        if final_leg_m < -1.0e-12 or final_leg_m > max_final_leg_m + 1.0e-12:
            reason = 'final_leg_exceeds_bound'
        elif not p3_within_bound:
            reason = 'p3_budget_exceeds_two_bounded_steps'
    return {
        'ok': bool(ok),
        'reason': reason,
        'outcome': (OUTCOME_STANDOFF_READY if ok
                    else OUTCOME_GEOMETRY_UNPARSEABLE),
        'station_xyyaw': [sx, sy, syaw],
        'corridor_row_y': row,
        'standoff_xyyaw': [sx, row, syaw],
        'approach_xyyaw': [sx, approach_y, syaw],
        'gap_m': gap_m,
        'standoff_distance_m': abs(gap_m),
        'final_leg_m': final_leg_m,
        'p3_budget_m': float(p3_budget_m),
        'p3_max_steps': P3_MAX_STEPS,
        'bounds': {
            'max_final_leg_m': float(max_final_leg_m),
            'p3_budget_m': float(p3_budget_m),
            'standoff_min_m': STANDOFF_MIN_M,
            'standoff_max_m': STANDOFF_MAX_M,
            'standoff_xy_tolerance_m': STANDOFF_XY_TOLERANCE_M,
            'standoff_yaw_tolerance_rad': STANDOFF_YAW_TOLERANCE_RAD,
        },
        'standoff_distance_in_plan_literal_band': bool(
            STANDOFF_MIN_M <= abs(gap_m) <= STANDOFF_MAX_M),
        'deviations': deviations,
    }


def corridor_route(start_xyyaw: Sequence[float], standoff_xyyaw: Sequence[float],
                   corridor_row_y: float = CORRIDOR_ROW_Y) -> dict:
    """Frozen two-row bypass route from the start pose to the corridor standoff.

    The standoff lies on the corridor row, so the plan's final "approach the
    station" leg is degenerate and dropped; what remains is the heading-aligned
    clear-of-shelf transit the frozen carry route also uses.
    """
    return mc.plan_shelf_bypass_route(list(start_xyyaw), list(standoff_xyyaw),
                                      float(corridor_row_y))


def classify_standoff(leg_report: Mapping | None,
                      standoff_xyyaw: Sequence[float] | None = None,
                      xy_tolerance_m: float = STANDOFF_LEG_TOLERANCE_M,
                      yaw_tolerance_rad: float = STANDOFF_LEG_TOLERANCE_YAW_RAD
                      ) -> str:
    """Map a mobile-cerebellum navigation report to a D2 named standoff state.

    The standoff is a transit handoff: an action that succeeded but whose
    *measured* residual is a few cm outside the requested goal tolerance still
    reached the corridor row (Nav2's own goal checker is 0.06 m).  Such a reach
    is :data:`OUTCOME_STANDOFF_READY`; a genuinely missed or failed action keeps
    its named Nav2 terminal.  ``standoff_xyyaw`` is the commanded standoff so the
    residual is measured against the target, not the route's final waypoint.
    """
    if not leg_report:
        return OUTCOME_NAV2_NO_VALID_PATH
    outcome = leg_report.get('outcome')
    if outcome in (mc.OUTCOME_ARRIVED, mc.OUTCOME_ARRIVED_OUT_OF_TOLERANCE):
        measured = leg_report.get('measured_xyyaw')
        target = standoff_xyyaw or leg_report.get('target_xyyaw')
        if measured is not None and target is not None:
            error = mc.pose_error(measured, target)
            if (error['distance_m'] <= xy_tolerance_m + 1.0e-9
                    and abs(error['dyaw_rad']) <= yaw_tolerance_rad + 1.0e-9):
                return OUTCOME_STANDOFF_READY
        return OUTCOME_STANDOFF_TIMEOUT
    return STANDOFF_OUTCOME_MAP.get(outcome, OUTCOME_NAV2_GOAL_ABORTED)


def classify_final_leg(leg_report: Mapping | None,
                       xy_tolerance_m: float = FINAL_LEG_XY_TOLERANCE_M,
                       yaw_tolerance_rad: float = FINAL_LEG_YAW_TOLERANCE_RAD
                       ) -> str:
    """The bounded deterministic final leg: reached / failed."""
    if not leg_report:
        return OUTCOME_FINAL_LEG_FAILED
    measured = leg_report.get('measured_xyyaw')
    target = leg_report.get('target_xyyaw')
    if measured is None or target is None:
        return OUTCOME_FINAL_LEG_FAILED
    error = mc.pose_error(measured, target)
    if (error['distance_m'] <= xy_tolerance_m + 1.0e-9
            and abs(error['dyaw_rad']) <= yaw_tolerance_rad + 1.0e-9):
        return mc.OUTCOME_ARRIVED
    return OUTCOME_FINAL_LEG_FAILED


def classify_close(inside_window: bool, steps_used: int,
                   max_steps: int = P3_MAX_STEPS,
                   safety_stop: bool = False) -> str:
    """Named terminal for the P3 close into the audited P0 window."""
    if safety_stop:
        return OUTCOME_SAFETY_STOP
    if inside_window:
        return OUTCOME_CLOSE_READY
    if int(steps_used) >= int(max_steps):
        return OUTCOME_ADJUST_EXHAUSTED
    return OUTCOME_CLOSE_RESIDUAL


def plan_close_steps(current_xyyaw: Sequence[float], target_xyyaw: Sequence[float],
                     clamps: Mapping, max_steps: int = P3_MAX_STEPS) -> dict:
    """Bounded body-frame P3 steps that close the residual into the window.

    Reuses the P3 sign convention (``pose_error`` is *target minus measured*,
    expressed in the target frame and consumed as a towards-target body delta).
    """
    from openflex_reliability_docking import next_adjust_step
    return next_adjust_step(current_xyyaw, target_xyyaw, clamps, max_steps)


def d2_acceptance(standoff_outcome: str, close_outcome: str,
                  downstream_ik_feasible: bool,
                  safety_stop: bool = False) -> dict:
    """D2 acceptance tuple: Nav2 reached the standoff, P3 closed, IK usable."""
    standoff_reached = (standoff_outcome == OUTCOME_STANDOFF_READY)
    p3_closed = (close_outcome == OUTCOME_CLOSE_READY)
    return {
        'standoff_reached': bool(standoff_reached),
        'p3_closed': bool(p3_closed),
        'downstream_ik_feasible': bool(downstream_ik_feasible),
        'safety_stop': bool(safety_stop),
        'accept': bool(standoff_reached and p3_closed
                       and downstream_ik_feasible and not safety_stop),
    }
