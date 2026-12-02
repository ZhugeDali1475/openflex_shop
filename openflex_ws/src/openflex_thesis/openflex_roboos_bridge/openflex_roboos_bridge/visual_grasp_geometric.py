"""Explicit geometric grasp-candidate backend (ROS-free).

The Stage-5 contract allows either a licensed learned grasp detector (GraspNet /
AnyGrasp) or an *explicit geometric* backend when no licensed model is available
in the environment.  This module implements the latter so the pure-vision chain
has a real, documented candidate source instead of a hard-coded identity pose.

It is deliberately simple and honest about what it is:

* candidates are antipodal-style grasps fitted from the segmented *product*
  point cloud only; no scene identity and no simulator ``object_id`` is read;
* the approach axis is the camera viewing ray to the product centroid, and the
  closing axis is the minimum-extent direction in the plane perpendicular to it
  (fit by a 2D PCA of the projected product cloud);
* up to ``max_candidates`` wrist rotations around the approach axis are emitted
  so a downstream IK/planning stage can choose one.

It never executes motion and never reads ``ObjectMemory``.  It is not a learned
grasp model; callers must not present it as one.
"""

from __future__ import annotations

import math
from typing import Tuple

import numpy as np

from .visual_grasp_input import VisualGraspPointCloudInput
from .visual_grasp_planning import GraspCandidatePose, VisualGraspPlanningError


class VisualGraspGeometricError(VisualGraspPlanningError):
    """Raised when a geometric candidate cannot be fitted from the cloud."""


def _unit(vector) -> np.ndarray:
    values = np.asarray(vector, dtype=np.float64)
    norm = float(np.linalg.norm(values))
    if norm < 1e-9:
        raise VisualGraspGeometricError("cannot normalise a near-zero direction")
    return values / norm


def _quaternion_from_matrix(rotation) -> Tuple[float, float, float, float]:
    """Return the ``(x, y, z, w)`` quaternion of a 3x3 rotation matrix."""

    matrix = np.asarray(rotation, dtype=np.float64)
    trace = float(matrix[0, 0] + matrix[1, 1] + matrix[2, 2])
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2, 1] - matrix[1, 2]) / scale
        y = (matrix[0, 2] - matrix[2, 0]) / scale
        z = (matrix[1, 0] - matrix[0, 1]) / scale
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        w = (matrix[2, 1] - matrix[1, 2]) / scale
        x = 0.25 * scale
        y = (matrix[0, 1] + matrix[1, 0]) / scale
        z = (matrix[0, 2] + matrix[2, 0]) / scale
    elif matrix[1, 1] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        w = (matrix[0, 2] - matrix[2, 0]) / scale
        x = (matrix[0, 1] + matrix[1, 0]) / scale
        y = 0.25 * scale
        z = (matrix[1, 2] + matrix[2, 1]) / scale
    else:
        scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        w = (matrix[1, 0] - matrix[0, 1]) / scale
        x = (matrix[0, 2] + matrix[2, 0]) / scale
        y = (matrix[1, 2] + matrix[2, 1]) / scale
        z = 0.25 * scale
    quaternion = np.array([x, y, z, w], dtype=np.float64)
    return tuple(float(value) for value in quaternion / np.linalg.norm(quaternion))


def _rotation_matrix(quaternion) -> np.ndarray:
    x, y, z, w = (float(value) for value in quaternion)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def geometric_grasp_candidates(visual_input: VisualGraspPointCloudInput, *,
                               standoff_m: float = 0.0,
                               max_candidates: int = 3
                               ) -> Tuple[GraspCandidatePose, ...]:
    """Fit antipodal-style grasp candidates from the product point cloud.

    ``standoff_m`` moves the candidate back along the approach axis (towards the
    camera) by that distance, e.g. to express a pre-grasp.  All returned poses
    are in the camera optical frame and carry the ``geometric_grasp_*`` identity.
    """

    if not isinstance(visual_input, VisualGraspPointCloudInput):
        raise VisualGraspGeometricError(
            "geometric fitting requires a VisualGraspPointCloudInput")
    count = int(max_candidates)
    if count < 1:
        raise VisualGraspGeometricError("max_candidates must be positive")
    offset = float(standoff_m)
    if not math.isfinite(offset) or offset < 0.0:
        raise VisualGraspGeometricError("standoff_m must be finite and non-negative")

    points = np.asarray(visual_input.product_xyz, dtype=np.float64)[:, :3]
    if points.shape[0] < 3:
        raise VisualGraspGeometricError("product cloud needs at least three points")
    centroid = points.mean(axis=0)
    centered = points - centroid

    # Approach axis: the camera viewing ray to the product (fallback +z).
    if float(np.linalg.norm(centroid)) < 1e-6:
        approach = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    else:
        approach = _unit(centroid)

    # Minimum-extent closing direction in the plane perpendicular to approach.
    reference = np.array([1.0, 0.0, 0.0]) if abs(approach[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    basis_1 = _unit(np.cross(approach, reference))
    basis_2 = _unit(np.cross(approach, basis_1))
    projected = np.stack([centered @ basis_1, centered @ basis_2], axis=1)
    covariance = projected.T @ projected / max(1, projected.shape[0] - 1)
    _, minor_axis = np.linalg.eigh(covariance)  # ascending eigenvalues
    closing = _unit(minor_axis[0, 0] * basis_1 + minor_axis[1, 0] * basis_2)

    closing_projection = points @ closing
    required_width = float(closing_projection.max() - closing_projection.min())
    grasp_position = centroid - offset * approach

    candidates = []
    for index in range(count):
        angle = math.pi * index / count
        rotated_closing = _unit(math.cos(angle) * closing
                                + math.sin(angle) * np.cross(approach, closing))
        third = _unit(np.cross(approach, rotated_closing))
        rotation = np.column_stack([rotated_closing, third, approach])
        candidates.append(GraspCandidatePose(
            candidate_id=f"geometric_grasp_{index}",
            position_camera_xyz=tuple(float(value) for value in grasp_position),
            quaternion_xyzw=_quaternion_from_matrix(rotation),
            score=round(1.0 - 0.1 * index, 4),
            required_width_m=required_width,
        ))
    return tuple(candidates)
