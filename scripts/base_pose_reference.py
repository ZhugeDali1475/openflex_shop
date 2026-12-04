"""Frozen reference poses and seeds for the P0 base-pose feasibility map.

The P0 question is only meaningful for the *exact* task poses that the current
end-to-end system actually performs.  These constants are the measured TCP
poses and joint seeds of the last successful grasp (Stage 6 / Stage 8 happy
path) and place (Stage 7 / Stage 8 happy path) runs.  They are copied from the
recorded evidence rather than re-derived at run time, so the feasibility map
cannot silently drift with the live stack.

Provenance (all ``physical_verification=false`` simulator artefacts):

* pickup TCP + grasp/pregrasp seeds:
  ``artifacts/stage6_visual_grasp_execute/20261202_215218_exec/result.json``
* delivery TCP + preplace/place seeds:
  ``local_dependencies/openflex_roboos/runs/place_trajectory_20261203_122242_078266/result.json``
  (linked from ``artifacts/stage8_end_to_end/20261203_exec_run11/result.json``)

The TCP pose was recovered by forward kinematics in the frozen v9 MuJoCo scene
at the recorded joint state and base pose; the quaternion is identical to the
recorded grasp orientation (``side_closing_vertical``).  ``place``'s recorded
``probe_source_sha256`` pins the probe that produced the trajectory.
"""

from __future__ import annotations

import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

PICKUP = {
    "task": "pickup",
    "nominal_base_xyyaw": [0.25, 0.60, 0.0],
    "tcp_position_m": [0.9495241667880826, 0.5312019272025225, 0.9417488855361157],
    "tcp_quaternion_xyzw": [0.7050470428394517, -0.05393763923391137,
                            0.705046257078197, 0.05393675775611245],
    "orientation_label": "side_closing_vertical (recorded)",
    "seeds": {
        "pregrasp": {
            "lift_joint": -0.5143013807547338,
            "openarmx_right_joint1": -0.576910533893815,
            "openarmx_right_joint2": 3.2,
            "openarmx_right_joint3": 1.558819345308702,
            "openarmx_right_joint4": 0.659551659579629,
            "openarmx_right_joint5": 1.2804107506819324,
            "openarmx_right_joint6": -0.75,
            "openarmx_right_joint7": -1.178361105903831,
        },
        "grasp": {
            "lift_joint": -0.4194505438672631,
            "openarmx_right_joint1": -0.929477324167484,
            "openarmx_right_joint2": 3.166883737770364,
            "openarmx_right_joint3": 1.57,
            "openarmx_right_joint4": 0.6225664354086509,
            "openarmx_right_joint5": 1.3405133089846046,
            "openarmx_right_joint6": -0.7439199203534796,
            "openarmx_right_joint7": -0.7784360424461096,
        },
    },
    "provenance": {
        "stage6_result": str(ROOT / "artifacts/stage6_visual_grasp_execute/20261202_215218_exec/result.json"),
        "stage8_success": str(ROOT / "artifacts/stage8_end_to_end/20261203_exec_run11/result.json"),
    },
}

DELIVERY = {
    "task": "delivery",
    "nominal_base_xyyaw": [-1.30, 3.60, math.pi],
    "tcp_position_m": [-1.856801882789809, 3.5955263416940704, 0.858042209969702],
    "tcp_quaternion_xyzw": [-0.4601476124893865, 0.536072239417883,
                            -0.45459345919623234, -0.5424348031808202],
    "orientation_label": "recorded place release (upright object)",
    "release_center_map": [-1.8525023258140598, 3.599109779817097, 0.86],
    "surface_center_xyz": [-2.4, 3.6, 0.765],
    "surface_dimensions_xy": [1.2, 0.8],
    "seeds": {
        "preplace": {
            "lift_joint": -0.46477014605899797,
            "openarmx_right_joint1": -0.5899580620613089,
            "openarmx_right_joint2": 3.1997002494818583,
            "openarmx_right_joint3": 1.5513880799354598,
            "openarmx_right_joint4": 0.6671414677368676,
            "openarmx_right_joint5": 1.2713382324064755,
            "openarmx_right_joint6": -0.7437133390165888,
            "openarmx_right_joint7": -1.180512361333245,
        },
        "place": {
            "lift_joint": -0.25059502736665307,
            "openarmx_right_joint1": 1.3932087807007327,
            "openarmx_right_joint2": 0.7458173430768068,
            "openarmx_right_joint3": -1.3211575912993974,
            "openarmx_right_joint4": 1.6381170510932035,
            "openarmx_right_joint5": 1.499549520565225,
            "openarmx_right_joint6": 0.5571481095136342,
            "openarmx_right_joint7": -0.17766916824974596,
        },
    },
    "provenance": {
        "place_trajectory": str(
            ROOT / "local_dependencies/openflex_roboos/runs/"
            "place_trajectory_20261203_122242_078266/result.json"),
        "stage8_success": str(ROOT / "artifacts/stage8_end_to_end/20261203_exec_run11/result.json"),
    },
}

REFERENCES = {"pickup": PICKUP, "delivery": DELIVERY}

# Joint names the right-arm-with-lift group owns, in the order used by MoveIt.
ARM_GROUP_JOINTS = ("lift_joint", "openarmx_right_joint1", "openarmx_right_joint2",
                    "openarmx_right_joint3", "openarmx_right_joint4",
                    "openarmx_right_joint5", "openarmx_right_joint6",
                    "openarmx_right_joint7")


def reference_for(task: str) -> dict:
    if task not in REFERENCES:
        raise ValueError(f"unknown task: {task}")
    return REFERENCES[task]