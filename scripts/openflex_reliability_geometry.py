"""ROS-free planning arithmetic for the Stage 8.6 D1-a reliability retreat.

D1-a lifts the empty gripper vertically *before* retracing the audited place
plan.  The prismatic ``lift_joint`` sits in the right-arm chain, so raising it
while holding every arm joint fixed is a pure vertical TCP rise.  These helpers
are deliberately free of ``rclpy``/ROS message imports so the lift target and
trajectory reshaping can be unit-tested offline.

The probe consumes the plain dict/list structures produced here and converts
them to ``trajectory_msgs/JointTrajectory`` at the ROS boundary.
"""

import math

LIFT_JOINT = 'lift_joint'
RIGHT_ARM_JOINTS = tuple(
    f'openarmx_right_joint{index}' for index in range(1, 8))
RETREAT_JOINTS = (LIFT_JOINT, *RIGHT_ARM_JOINTS)

# Frozen MJCF scene: ``range="-0.65 0.3"`` on the lift slide joint.
LIFT_JOINT_LIMITS_M = (-0.65, 0.30)

# Delivery payload is a 0.07 x 0.06 x 0.16 m box; D1-a asks for at least the
# payload height plus 2 cm clearance, and the master plan pins the floor at
# 0.18 m for this scene.
MIN_VERTICAL_LIFT_M = 0.18
PAYLOAD_CLEARANCE_M = 0.02
DEFAULT_LIFT_DURATION_SEC = 2.0
DEFAULT_LIFT_MAX_STEP_M = 0.005


def required_lift_height(object_height_m, margin_m=PAYLOAD_CLEARANCE_M,
                         minimum_m=MIN_VERTICAL_LIFT_M):
    """Vertical extraction height for a payload of ``object_height_m``."""
    object_height_m = float(object_height_m)
    margin_m = float(margin_m)
    minimum_m = float(minimum_m)
    if not math.isfinite(object_height_m) or object_height_m < 0.0:
        raise ValueError('object height must be a finite non-negative length')
    if not math.isfinite(margin_m) or margin_m < 0.0:
        raise ValueError('clearance margin must be a finite non-negative length')
    if not math.isfinite(minimum_m) or minimum_m < 0.0:
        raise ValueError('minimum lift must be a finite non-negative length')
    return max(minimum_m, object_height_m + margin_m)


def select_joint_positions(joint_names, positions, wanted=RETREAT_JOINTS):
    """Return ``wanted`` names and their positions, rejecting missing joints.

    ``/joint_states`` carries the whole robot (including the inactive left arm
    and wheels).  Restricting the retreat trajectory to the joints this probe
    actually commands keeps the frozen executor's 0.02 m start-drift gate from
    failing on unrelated joints.
    """
    names = [str(name) for name in joint_names]
    values = [float(value) for value in positions]
    if len(names) != len(values):
        raise ValueError('joint name/position arrays differ in length')
    lookup = dict(zip(names, values))
    missing = [name for name in wanted if name not in lookup]
    if missing:
        raise ValueError(f'joint state misses {missing}')
    return list(wanted), [lookup[name] for name in wanted]


def _lift_index(joint_names):
    names = [str(name) for name in joint_names]
    try:
        return names.index(LIFT_JOINT)
    except ValueError as error:
        raise ValueError(f'plan misses {LIFT_JOINT}') from error


def vertical_lift_plan(joint_names, positions, height_m,
                       duration_sec=DEFAULT_LIFT_DURATION_SEC,
                       max_step_m=DEFAULT_LIFT_MAX_STEP_M,
                       limits=LIFT_JOINT_LIMITS_M):
    """Build a straight ``+lift_joint`` path with every other joint fixed.

    The returned ``points`` are plain ``{'positions', 'time_from_start_sec'}``
    dicts.  ``clamped`` is true when the frozen joint range prevented the full
    requested rise; the caller must fail closed rather than silently shorten
    the clearance move.
    """
    names = [str(name) for name in joint_names]
    start = [float(value) for value in positions]
    if len(names) != len(start):
        raise ValueError('plan joint name/position arrays differ in length')
    index = _lift_index(names)
    height_m = float(height_m)
    duration_sec = float(duration_sec)
    max_step_m = float(max_step_m)
    if not math.isfinite(height_m) or height_m <= 0.0:
        raise ValueError('lift height must be a finite positive length')
    if not math.isfinite(duration_sec) or duration_sec <= 0.0:
        raise ValueError('lift duration must be finite and positive')
    if not math.isfinite(max_step_m) or max_step_m <= 0.0:
        raise ValueError('lift step must be finite and positive')
    lower, upper = float(limits[0]), float(limits[1])
    if lower >= upper:
        raise ValueError('lift joint limits are not ordered')

    start_lift = start[index]
    requested_target = start_lift + height_m
    target_lift = min(max(requested_target, lower), upper)
    achieved = target_lift - start_lift
    steps = max(1, int(math.ceil(abs(achieved) / max_step_m)))
    points = []
    for step in range(steps + 1):
        fraction = step / steps
        lifted = list(start)
        lifted[index] = start_lift + achieved * fraction
        points.append({
            'positions': lifted,
            'time_from_start_sec': duration_sec * fraction,
        })
    return {
        'joint_names': names,
        'points': points,
        'start_lift_m': start_lift,
        'target_lift_m': target_lift,
        'requested_height_m': height_m,
        'achieved_height_m': achieved,
        'clamped': abs(target_lift - requested_target) > 1.0e-12,
    }


def reverse_joint_trajectory_points(points):
    """Time-reverse plain trajectory points (end pose -> start pose)."""
    if not points:
        return []
    total = float(points[-1]['time_from_start_sec'])
    reversed_points = []
    for point in reversed(points):
        elapsed = float(point['time_from_start_sec'])
        reversed_points.append({
            'positions': [float(value) for value in point['positions']],
            'time_from_start_sec': max(0.0, total - elapsed),
        })
    return reversed_points


def offset_lift_joint(joint_names, points, offset_m):
    """Add a uniform ``lift_joint`` offset to every point of a path."""
    names = [str(name) for name in joint_names]
    index = _lift_index(names)
    offset_m = float(offset_m)
    if not math.isfinite(offset_m):
        raise ValueError('lift offset must be finite')
    shifted = []
    for point in points:
        positions = [float(value) for value in point['positions']]
        if len(positions) != len(names):
            raise ValueError('point width does not match joint names')
        positions[index] += offset_m
        shifted.append({
            'positions': positions,
            'time_from_start_sec': float(point['time_from_start_sec']),
        })
    return shifted


def retreat_lift_offset(joint_names, reversed_first_positions,
                        measured_positions):
    """Offset that makes a reversed plan start at the measured lifted pose.

    The frozen executor refuses a trajectory whose first point is more than
    0.02 m from the measured joint state.  After the vertical lift the measured
    ``lift_joint`` is higher than the audited plan's start, so the whole
    reversed path is shifted by exactly this difference.
    """
    names = [str(name) for name in joint_names]
    index = _lift_index(names)
    reversed_positions = [float(value) for value in reversed_first_positions]
    measured = [float(value) for value in measured_positions]
    if len(reversed_positions) != len(names) or len(measured) != len(names):
        raise ValueError('joint arrays do not match joint names')
    offset = measured[index] - reversed_positions[index]
    if not math.isfinite(offset):
        raise ValueError('computed lift offset is not finite')
    return offset


def object_displacement_m(before_xyz, after_xyz):
    """Euclidean displacement between two object centre positions."""
    before = [float(value) for value in before_xyz]
    after = [float(value) for value in after_xyz]
    if len(before) != 3 or len(after) != 3:
        raise ValueError('object positions must be 3-vectors')
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(after, before)))


def tilt_deg_from_quaternion(quaternion_xyzw):
    """Angle between the object's local +z axis and world +z, in degrees."""
    quaternion = [float(value) for value in quaternion_xyzw]
    if len(quaternion) != 4:
        raise ValueError('quaternion must be [x, y, z, w]')
    x, y, _z, _w = quaternion
    norm = math.sqrt(sum(value * value for value in quaternion))
    if not math.isfinite(norm) or norm <= 0.0:
        raise ValueError('quaternion must be finite and non-zero')
    x, y = x / norm, y / norm
    # R[2, 2] = 1 - 2 (x^2 + y^2) for a unit quaternion.
    cosine = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
    return math.degrees(math.acos(cosine))