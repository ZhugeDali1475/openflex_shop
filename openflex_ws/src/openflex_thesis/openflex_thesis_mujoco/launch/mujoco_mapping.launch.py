"""MuJoCo mapping stack: simulated MID-360 + FAST-LIO2 + PGO.

This launch owns the simulation sensor bridge, the estimator mapping profile,
PGO and the velocity arbiter.  It deliberately disables MuJoCo map truth while
retaining only the simulated wheel-odometry edge needed by mapping-mode LIO.
"""

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_scene_model() -> str:
    """Use the audited two-shelf runtime fixture when it is available."""

    configured = os.environ.get("OPENFLEX_SIM_SCENE_MODEL", "").strip()
    if configured:
        return configured
    relative = Path("local_dependencies/openflex_thesis/") / (
        "retail_fixture_single_red_runtime_20261116_left_v9/scene.xml"
    )
    candidates = [Path.cwd() / relative]
    source_root = Path(__file__).resolve()
    if len(source_root.parents) > 5:
        candidates.append(source_root.parents[5] / relative)
    for candidate in candidates:
        if candidate.is_file():
            return str(candidate.resolve())
    return ""


def generate_launch_description():
    sim_share = get_package_share_directory("openflex_thesis_mujoco")
    control_share = get_package_share_directory("openflex_thesis_control")
    core_launch = os.path.join(sim_share, "launch", "mujoco_core.launch.py")
    sim_config = os.path.join(sim_share, "config", "mujoco_mapping.yaml")
    mapping_config = os.path.join(sim_share, "config", "lio_sim_mujoco_mapping.yaml")
    control_config = os.path.join(control_share, "config", "control.yaml")
    pgo_share = get_package_share_directory("pgo")
    pgo_config = os.path.join(sim_share, "config", "pgo_sim_mujoco_mapping.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("upstream_model_path", default_value=""),
        DeclareLaunchArgument("scene_model_path", default_value=_default_scene_model()),
        DeclareLaunchArgument("experiment_config", default_value=sim_config),
        DeclareLaunchArgument("enable_viewer", default_value="false"),
        DeclareLaunchArgument("initial_base_x", default_value="0.0"),
        DeclareLaunchArgument("initial_base_y", default_value="3.6"),
        DeclareLaunchArgument("initial_base_yaw", default_value="4.71238898038469"),
        DeclareLaunchArgument("lidar_rate_hz", default_value="10.0"),
        DeclareLaunchArgument("lidar_azimuth_bins", default_value="240"),
        DeclareLaunchArgument("lidar_channels", default_value="8"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(core_launch),
            launch_arguments={
                "upstream_model_path": LaunchConfiguration("upstream_model_path"),
                "scene_model_path": LaunchConfiguration("scene_model_path"),
                "experiment_config": LaunchConfiguration("experiment_config"),
                "initial_base_x": LaunchConfiguration("initial_base_x"),
                "initial_base_y": LaunchConfiguration("initial_base_y"),
                "initial_base_yaw": LaunchConfiguration("initial_base_yaw"),
                "enable_viewer": LaunchConfiguration("enable_viewer"),
                "publish_rgbd": "false",
                "publish_lidar": "true",
                "lidar_rate_hz": LaunchConfiguration("lidar_rate_hz"),
                "lidar_azimuth_bins": LaunchConfiguration("lidar_azimuth_bins"),
                "lidar_channels": LaunchConfiguration("lidar_channels"),
                "publish_ground_truth_tf": "false",
                "publish_ground_truth_odom_tf": "true",
                "start_lio_odom_tf_bridge": "false",
            }.items(),
        ),
        Node(
            package="fastlio2",
            executable="lio_node",
            name="lio_node",
            namespace="fastlio2",
            output="screen",
            parameters=[{"config_path": mapping_config, "use_sim_time": True}],
        ),
        Node(
            package="pgo",
            executable="pgo_node",
            name="pgo_node",
            namespace="pgo",
            output="screen",
            parameters=[{"config_path": pgo_config, "use_sim_time": True}],
        ),
        Node(
            package="openflex_thesis_control",
            executable="velocity_arbiter",
            name="velocity_arbiter",
            output="screen",
            parameters=[control_config, {
                "require_physical_affordance": False,
                "use_sim_time": True,
            }],
        ),
        Node(
            package="openflex_thesis_mujoco",
            executable="sim_navigation",
            name="sim_navigation_mapping_driver",
            output="screen",
            parameters=[sim_config, {
                "use_sim_time": True,
                "max_linear_mps": 0.10,
                "max_angular_rps": 0.25,
                "position_tolerance_m": 0.03,
                "yaw_tolerance_rad": 0.05,
                "timeout_sec": 90.0,
            }],
        ),
    ])

