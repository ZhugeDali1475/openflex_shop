"""ROS-free release-geometry arithmetic for the Stage 8.6 D1-c experiment.

Stage-8 review of the delivery tail found the payload is set down with a
1.5 cm ``DELIVERY_DROP_CLEARANCE_M`` free fall: the audited ``place`` phase ends
at the *release centre* (settled height + clearance) and the bridge then opens
the gripper there, so the box drops the last 15 mm onto the table and can tip.
D1-c redefines the release so the arm instead descends with the gripper still
closed to the settled contact height plus a bounded clearance (<= 2 mm) and only
then opens the jaws -- the standard two-phase set-down ``closed descend -> open``.

D1-c also asks whether the release point can be moved *deeper* onto the table
(larger edge margin) without leaving the measured arm reach band.  The frozen
``reachable_release_center`` walks ``RELEASE_REACH_M`` from the base towards the
surface centre, which lands the release centre near the table's near edge; the
measured IK-feasible strip is a narrow band ``RELEASE_REACH_M`` in
[0.545, 0.560] m.  ``select_release_geometry`` returns the shallowest reach in
that band whose object footprint keeps a >= 2 cm margin to the table edge
(including the object half-size), and fails closed when no reach does.

Everything here is deterministic and free of ``rclpy``/MuJoCo so the selection
and the derived-reference builder can be unit-tested offline.
"""

from copy import deepcopy
import math

# D1-c target: set the payload down instead of dropping it.  The master plan
# pins the settled clearance at <= 2 mm.
DEFAULT_DROP_CLEARANCE_M = 0.002
# A release point is only accepted when the object footprint keeps this much
# margin to the table edge *including* the object half-size.
MIN_EDGE_MARGIN_M = 0.020
# Measured right-arm-with-lift reach band for the delivery release TCP
# (``release_verification``): the arm-feasible strip is 0.545-0.560 m of reach.
REACH_BAND_M = (0.545, 0.560)
# Frozen nominal reach used by ``reachable_release_center``.
DEFAULT_REACH_M = 0.5525
# Bounded deeper search step and cap for the reach scan.
REACH_SCAN_STEP_M = 0.0005
MAX_DEEP_RELEASE_M = 0.010


def settled_center_z(surface_top_z, object_half_height_m):
    """Object centre height once the box rests on the delivery surface."""
    surface_top_z = float(surface_top_z)
    object_half_height_m = float(object_half_height_m)
    if not math.isfinite(surface_top_z) or not math.isfinite(object_half_height_m) \
            or object_half_height_m < 0.0:
        raise ValueError('surface height and object half-height must be finite')
    return surface_top_z + object_half_height_m


def release_xy_from_base(base_xy, surface_center_xy, reach_m):
    """Point on the surface ``reach_m`` from the base towards the surface centre."""
    base_x, base_y = float(base_xy[0]), float(base_xy[1])
    center_x, center_y = float(surface_center_xy[0]), float(surface_center_xy[1])
    reach_m = float(reach_m)
    if not math.isfinite(reach_m) or reach_m < 0.0:
        raise ValueError('reach must be a finite non-negative length')
    delta_x, delta_y = center_x - base_x, center_y - base_y
    distance = math.hypot(delta_x, delta_y)
    if distance <= 1.0e-6:
        raise ValueError('base is coincident with the surface centre')
    step = min(reach_m, distance)
    return [base_x + delta_x / distance * step, base_y + delta_y / distance * step]


def release_edge_margin_m(release_xy, surface_center_xy, surface_half_xy,
                          object_half_xy):
    """Object footprint margin to the shrinking table edge, per axis and min.

    ``margin = half_size - (|release - centre| + object_half)``.  A non-negative
    value keeps the whole object on the surface; the D1-c acceptance is >= 2 cm.
    """
    axes = {}
    for axis, name in enumerate(('x', 'y')):
        axes[name] = float(surface_half_xy[axis]) - (
            abs(float(release_xy[axis]) - float(surface_center_xy[axis]))
            + float(object_half_xy[axis]))
    axes['min'] = min(axes['x'], axes['y'])
    return axes


def select_release_geometry(base_xyyaw, surface_center_xyz, surface_half_xy,
                            object_half_size, reach_band_m=REACH_BAND_M,
                            target_margin_m=MIN_EDGE_MARGIN_M,
                            base_reach_m=DEFAULT_REACH_M,
                            drop_m=DEFAULT_DROP_CLEARANCE_M):
    """Shallowest in-band reach whose release keeps the edge margin.

    Returns the chosen release centre (x, y) and the settled height plus the
    bounded drop, together with the margin report.  ``ok`` is false and
    ``reason`` is set when even the deepest in-band reach cannot keep the
    ``target_margin_m`` edge margin -- the caller must then fail closed.
    """
    base_xy = [float(base_xyyaw[0]), float(base_xyyaw[1])]
    center_xy = [float(surface_center_xyz[0]), float(surface_center_xyz[1])]
    settled_z = settled_center_z(surface_center_xyz[2], object_half_size[2])
    object_half_xy = [float(object_half_size[0]), float(object_half_size[1])]
    band_min, band_max = float(reach_band_m[0]), float(reach_band_m[1])
    base_reach_m = float(base_reach_m)
    target_margin_m = float(target_margin_m)
    drop_m = float(drop_m)
    if not band_min <= band_max:
        raise ValueError('reach band is not ordered')
    if not 0.0 <= drop_m <= 0.01:
        raise ValueError('drop clearance must be a small non-negative length')

    def evaluate(reach):
        point = release_xy_from_base(base_xy, center_xy, reach)
        return point, release_edge_margin_m(point, center_xy, surface_half_xy,
                                            object_half_xy)

    base_point, base_margin = evaluate(base_reach_m)
    chosen_reach, chosen_point, chosen_margin = base_reach_m, base_point, base_margin
    if base_margin['min'] < target_margin_m:
        # Walk deeper (towards the surface centre) in bounded steps up to the
        # top of the measured reach band and take the first admissible point.
        reach = base_reach_m
        while reach < band_max - 1.0e-9:
            reach = min(band_max, reach + REACH_SCAN_STEP_M)
            point, margin = evaluate(reach)
            if margin['min'] >= target_margin_m:
                chosen_reach, chosen_point, chosen_margin = reach, point, margin
                break
    result = {
        'ok': bool(chosen_margin['min'] >= target_margin_m),
        'reason': None,
        'base_xyyaw': [float(value) for value in base_xyyaw],
        'base_reach_m': base_reach_m,
        'chosen_reach_m': chosen_reach,
        'deeper_than_base_m': chosen_reach - base_reach_m,
        'release_center_xy': chosen_point,
        'release_center_z': settled_z + drop_m,
        'settled_center_z': settled_z,
        'drop_clearance_m': drop_m,
        'edge_margin_m': chosen_margin['min'],
        'edge_margin_axes': {'x': chosen_margin['x'], 'y': chosen_margin['y']},
        'target_margin_m': target_margin_m,
        'reach_band_m': [band_min, band_max],
        'deeper_search_exhausted': bool(chosen_margin['min'] < target_margin_m),
    }
    if not result['ok']:
        result['reason'] = 'no_release_point_with_edge_margin_within_reach_band'
    return result


def derived_delivery_reference(reference, depth_m, drop_m=0.0):
    """Copy a delivery reference with a deeper, lower release TCP target.

    Used by the derived P0 delivery sweep: the release hand pose is moved
    ``depth_m`` towards the surface centre (deeper onto the table) and lowered by
    ``drop_m`` (a smaller set-down clearance).  The reference's nominal base and
    recorded seeds are kept, so the sweep still answers a base-placement
    question for the *modified* task pose.
    """
    depth_m = float(depth_m)
    drop_m = float(drop_m)
    if not math.isfinite(depth_m) or not math.isfinite(drop_m):
        raise ValueError('depth and drop must be finite lengths')
    derived = deepcopy(reference)
    surface = derived.get('surface_center_xyz')
    if not surface or len(surface) < 2:
        raise ValueError('reference has no surface centre to deepen towards')
    base_xy = [float(value) for value in derived['nominal_base_xyyaw'][:2]]
    center_xy = [float(surface[0]), float(surface[1])]
    delta_x, delta_y = center_xy[0] - base_xy[0], center_xy[1] - base_xy[1]
    distance = math.hypot(delta_x, delta_y)
    if distance <= 1.0e-6:
        raise ValueError('nominal base is coincident with the surface centre')
    unit = (delta_x / distance, delta_y / distance)
    tcp = [float(value) for value in derived['tcp_position_m']]
    derived['tcp_position_m'] = [tcp[0] + unit[0] * depth_m,
                                 tcp[1] + unit[1] * depth_m,
                                 tcp[2] - drop_m]
    if derived.get('release_center_map'):
        release = [float(value) for value in derived['release_center_map']]
        derived['release_center_map'] = [release[0] + unit[0] * depth_m,
                                         release[1] + unit[1] * depth_m,
                                         release[2] - drop_m]
    derived['derived_release'] = {
        'depth_m': depth_m, 'drop_m': drop_m,
        'direction_xy': list(unit),
        'base_reference_tcp_position_m': tcp,
    }
    return derived
