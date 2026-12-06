"""Formal v9 known-map Nav2 launch.

This launch starts the MuJoCo sensor source, FAST-LIO2, ICP, frozen-map
server, Nav2 and the thesis velocity ownership chain. It does not start the
proportional ``sim_navigation`` baseline, AMCL, mission orchestration or any
grasping node. The velocity arbiter intentionally starts in HOLD; a separate
explicit control-mode request is required before a goal may move the base.
"""

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _project_root() -> Path:
    configured = os.environ.get("OPENFLEX_ROOT", "").strip()
    candidates = [Path(configured).expanduser()] if configured else []
    candidates.extend([Path.cwd(), Path("/home/wgb/openflex_shop")])
    for candidate in candidates:
        if (candidate / "local_dependencies/openflex_thesis").is_dir():
            return candidate.resolve()
    return Path("/home/wgb/openflex_shop")


def _validate_assets(context, *_args, **_kwargs):
    actions = []
    for argument, label in (("scene_model_path", "v9 scene"),
                            ("map_yaml", "frozen 2D map"),
                            ("pcd_path", "frozen 3D map")):
        path = Path(LaunchConfiguration(argument).perform(context)).expanduser()
        if not path.is_file():
            raise RuntimeError(f"{label} does not exist: {path}")
        actions.append(SetLaunchConfiguration(argument, str(path.resolve())))
    return actions


def generate_launch_description():
    root = _project_root()
    sim_share = Path(get_package_share_directory("openflex_thesis_mujoco"))
    control_share = Path(get_package_share_directory("openflex_thesis_control"))
    nav_share = Path(get_package_share_directory("swerve_navigation"))
    fastlio_share = Path(get_package_share_directory("fastlio2"))
    icp_share = Path(get_package_share_directory("icp_registration"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))

    scene_default = root / "local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml"
    map_default = root / "local_dependencies/openflex_thesis/mujoco_maps/map_20261130_195114/2d/map.yaml"
    pcd_default = root / "local_dependencies/openflex_thesis/mujoco_maps/map_20261130_195114/3d/map.pcd"
    nav2_params = sim_share / "config/nav2_v9.yaml"
    icp_params = icp_share / "config/icp.yaml"
    icp_v9_params = sim_share / "config/icp_v9_nav2.yaml"
    control_params = control_share / "config/control.yaml"

    scene_model = LaunchConfiguration("scene_model_path")
    map_yaml = LaunchConfiguration("map_yaml")
    pcd_path = LaunchConfiguration("pcd_path")

    core_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(sim_share / "launch/mujoco_core.launch.py")),
        launch_arguments={
            "scene_model_path": scene_model,
            "experiment_config": LaunchConfiguration("experiment_config"),
            "initial_base_x": LaunchConfiguration("sim_initial_base_x"),
            "initial_base_y": LaunchConfiguration("sim_initial_base_y"),
            "initial_base_yaw": LaunchConfiguration("sim_initial_base_yaw"),
            "enable_viewer": LaunchConfiguration("enable_viewer"),
            "publish_rgbd": "true",
            "publish_lidar": "true",
            "lidar_rate_hz": "10.0",
            "lidar_azimuth_bins": "240",
            "lidar_channels": "8",
            # Condition C (default): truth TF is off, FAST-LIO + ICP own the
            # map frame and the lio_odom_tf_bridge publishes odom->base_link.
            # Condition B (isolated, separately reported): the simulator
            # publishes ground-truth map->odom + odom->base_link and ICP is not
            # started, so the frozen Stage-6 grasp - which plans in the
            # ground-truth ``map`` frame - can co-host.  Defaults preserve the
            # condition-C behaviour exactly.
            "publish_ground_truth_tf": LaunchConfiguration("publish_ground_truth_tf"),
            "publish_ground_truth_odom_tf": LaunchConfiguration("publish_ground_truth_odom_tf"),
            "start_lio_odom_tf_bridge": LaunchConfiguration("start_lio_odom_tf_bridge"),
            "align_lio_odom_to_wheel": "true",
            # Wheel odometry owns the continuous odom->base_link frame; ICP
            # owns map->odom.  FAST-LIO's world odometry is kept only as the
            # robot-relative body cloud source and the yaw-jump diagnostic.
            "lio_odom_source": "wheel",
        }.items(),
    )

    lio_node = Node(
        package="fastlio2",
        executable="lio_node",
        name="lio_node",
        namespace="fastlio2",
        output="screen",
        parameters=[{
            "config_path": str(sim_share / "config/lio_sim_mujoco_localization.yaml"),
            "use_sim_time": True,
        }],
    )

    icp_node = Node(
        package="icp_registration",
        executable="icp_registration_node",
        # icp.yaml is scoped to /icp_registration; keep the ROS node name
        # aligned so the complete localization profile is actually applied.
        name="icp_registration",
        output="screen",
        # Condition B skips ICP entirely: its map->odom offset is exactly what
        # makes the ground-truth ``map``-frame grasp diverge.
        condition=IfCondition(LaunchConfiguration("start_icp_localization")),
        parameters=[
            str(icp_params),
            str(icp_v9_params),
            {
                "use_sim_time": True,
                "pcd_path": pcd_path,
                "laser_frame_id": "base_link",
                "pointcloud_topic": "/fastlio2/body_cloud",
                "initial_pose": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                "localization_state_topic": "/localization_ok",
                "lio_odom_topic": "/fastlio2/lio_odom",
                "wheel_odom_topic": "/swerve_drive_controller/odom",
            },
        ],
    )

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            str(nav2_params),
            {"use_sim_time": True, "yaml_filename": map_yaml},
        ],
    )
    map_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[
            {"use_sim_time": True, "autostart": True,
             "node_names": ["map_server"]},
        ],
    )

    pointcloud_relay = Node(
        package="swerve_navigation",
        executable="pointcloud_qos_relay.py",
        name="v9_nav2_pointcloud_relay",
        output="screen",
        parameters=[{
            "input_topic": "/fastlio2/body_cloud",
            "output_topic": "/livox/body_cloud_nav2",
            "restamp_on_receive": False,
            # FAST-LIO's base_link cloud contains floor returns down to about
            # -0.15 m. They are useful to localization but must not be marked
            # as 2-D Nav2 obstacles inside the footprint.
            "filter_min_z": 0.05,
            "filter_max_z": 1.80,
            "self_filter_enabled": True,
            "self_filter_min_x": -0.45,
            "self_filter_max_x": 0.45,
            "self_filter_min_y": -0.44,
            "self_filter_max_y": 0.44,
            "self_filter_min_z": -0.30,
            "self_filter_max_z": 1.80,
        }],
    )

    nav_cmd_gate = Node(
        package="swerve_navigation",
        executable="cmd_vel_safety_gate.py",
        name="v9_nav_cmd_vel_gate",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "input_cmd_topic": "/cmd_vel",
            "output_cmd_topic": "/thesis/nav_cmd_vel",
            "hold_topic": "/localization_hold",
            "localization_state_topic": "/localization_ok",
            "require_localization_state": True,
            "allow_reverse": False,
            "cmd_timeout": 0.5,
            "publish_rate": 30.0,
        }],
    )

    velocity_arbiter = Node(
        package="openflex_thesis_control",
        executable="velocity_arbiter",
        name="velocity_arbiter",
        output="screen",
        parameters=[
            str(control_params),
            {
                "use_sim_time": True,
                "require_physical_affordance": False,
                "max_linear_mps": 0.25,
                "max_angular_rps": 0.40,
            },
        ],
    )

    localization_ready = Node(
        package="swerve_navigation",
        executable="wait_for_localization_ready.py",
        name="v9_wait_for_localization_ready",
        output="screen",
        parameters=[{
            "body_cloud_topic": "/fastlio2/body_cloud",
            "lio_odom_topic": "/fastlio2/lio_odom",
            "localization_topic": "/localization_ok",
            "freshness_sec": 1.0,
            "stable_duration_sec": 1.5,
            "diagnostic_period_sec": 2.0,
        }],
    )

    initial_pose_publisher = TimerAction(
        # MuJoCo's RGB-D/LiDAR renderers need several seconds to initialize;
        # publish only after FAST-LIO can consume the same explicit prior.
        period=12.0,
        actions=[ExecuteProcess(
            cmd=[
                sys.executable,
                str(root / "scripts/publish_openflex_initial_pose.py"),
                "--x", LaunchConfiguration("initial_pose_x"),
                "--y", LaunchConfiguration("initial_pose_y"),
                "--yaw", LaunchConfiguration("initial_pose_yaw"),
            ],
            output="screen",
        )],
    )

    # Condition-B substitute for ICP's latched ``/localization_ok``: enable it
    # only when the simulator owns the map frame (start_icp_localization=false
    # and publish_ground_truth_tf=true).  It is fail-closed on the truth TF
    # stream itself, so a dead bridge still latches the gate shut.
    truth_localization_ok = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration("publish_truth_localization_ok")),
        cmd=[
            sys.executable,
            str(root / "scripts/publish_truth_localization_ok.py"),
            "--freshness-sec", LaunchConfiguration("truth_localization_freshness_sec"),
        ],
        output="screen",
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2_share / "launch/navigation_launch.py")),
        launch_arguments={
            "use_sim_time": "true",
            "autostart": "true",
            "use_composition": "False",
            "params_file": str(nav2_params),
        }.items(),
    )

    def start_nav2_after_localization(event, _context):
        return [nav2_launch] if event.returncode == 0 else []

    nav2_after_localization = RegisterEventHandler(
        OnProcessExit(target_action=localization_ready,
                      on_exit=start_nav2_after_localization)
    )

    return LaunchDescription([
        DeclareLaunchArgument("experiment_config",
                              default_value=str(sim_share / "config/mujoco_v9_nav2.yaml"),
                              description="MuJoCo bridge runtime profile; the nav-only "
                                          "default keeps the red test item out of the "
                                          "localization path, while a known-map search "
                                          "run points this at the scene's runtime.yaml so "
                                          "the item sits at its shelf nominal."),
        DeclareLaunchArgument("scene_model_path", default_value=str(scene_default)),
        DeclareLaunchArgument("map_yaml", default_value=str(map_default)),
        DeclareLaunchArgument("pcd_path", default_value=str(pcd_default)),
        DeclareLaunchArgument("enable_viewer", default_value="false"),
        DeclareLaunchArgument("sim_initial_base_x", default_value="0.0"),
        DeclareLaunchArgument("sim_initial_base_y", default_value="0.0"),
        DeclareLaunchArgument("sim_initial_base_yaw", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_x", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_y", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_yaw", default_value="0.0"),
        # --- localization ownership toggles -----------------------------------
        # Defaults reproduce condition C exactly (FAST-LIO + ICP own the map
        # frame, bridge publishes no truth TF).  Condition B flips all three and
        # starts the truth-driven /localization_ok substitute instead of ICP.
        DeclareLaunchArgument(
            "publish_ground_truth_tf", default_value="false",
            description="Condition B: simulator publishes ground-truth map->odom "
                        "and odom->base_link (leaks simulator pose into navigation; "
                        "isolated, never merged with condition C)."),
        DeclareLaunchArgument(
            "publish_ground_truth_odom_tf", default_value="false",
            description="Condition B: simulator publishes the ground-truth "
                        "odom->base_link edge as well."),
        DeclareLaunchArgument(
            "start_lio_odom_tf_bridge", default_value="true",
            description="Condition C: the LIO/wheel odom->base_link broadcaster. "
                        "Condition B disables it because the bridge publishes the "
                        "truth odom->base_link edge directly."),
        DeclareLaunchArgument(
            "start_icp_localization", default_value="true",
            description="Condition C: ICP owns map->odom and /localization_ok. "
                        "Condition B skips ICP entirely."),
        DeclareLaunchArgument(
            "publish_truth_localization_ok", default_value="false",
            description="Condition B: start the fail-closed /localization_ok "
                        "substitute driven by fresh ground-truth truth TF."),
        DeclareLaunchArgument(
            "truth_localization_freshness_sec", default_value="2.0",
            description="Condition B truth-TF freshness window for the "
                        "/localization_ok substitute (wall clock)."),
        OpaqueFunction(function=_validate_assets),
        core_launch,
        lio_node,
        icp_node,
        map_server,
        map_lifecycle,
        pointcloud_relay,
        nav_cmd_gate,
        velocity_arbiter,
        initial_pose_publisher,
        truth_localization_ok,
        localization_ready,
        nav2_after_localization,
    ])
