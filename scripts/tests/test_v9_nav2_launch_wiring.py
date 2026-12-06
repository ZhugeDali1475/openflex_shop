import ast
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[2]
LAUNCH = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/launch/v9_nav2.launch.py"
PARAMS = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/nav2_v9.yaml"
ICP_PARAMS = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/icp_v9_nav2.yaml"


def _node_calls(tree):
    result = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "Node":
            result.append({keyword.arg: keyword.value for keyword in node.keywords})
    return result


def _literal_string(value):
    return value.value if isinstance(value, ast.Constant) and isinstance(value.value, str) else None


def test_v9_launch_has_localization_gate_and_no_proportional_baseline():
    source = LAUNCH.read_text(encoding="utf-8")
    tree = ast.parse(source)
    executables = {_literal_string(node.get("executable")) for node in _node_calls(tree)}

    assert "lio_node" in executables
    assert "icp_registration_node" in executables
    assert "map_server" in executables
    assert "wait_for_localization_ready.py" in executables
    assert "cmd_vel_safety_gate.py" in executables
    assert "velocity_arbiter" in executables
    assert "sim_navigation" not in executables
    assert "amcl" not in executables
    assert "navigation_launch.py" in source
    assert "on_exit=start_nav2_after_localization" in source
    assert "publish_openflex_initial_pose.py" in source
    assert "nav2_drive_on_heading_bt_node" in PARAMS.read_text(encoding="utf-8")
    assert "nav2_drive_on_heading_action_bt_node" not in PARAMS.read_text(encoding="utf-8")
    assert "navigate_to_pose_w_replanning_and_recovery.xml" in PARAMS.read_text(encoding="utf-8")


def test_v9_nav2_params_use_frozen_pointcloud_obstacles_and_no_amcl():
    params = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    obstacle = local["obstacle_layer"]["pointcloud_lidar"]

    assert "pointcloud_lidar" in local["obstacle_layer"]["observation_sources"]
    assert obstacle["data_type"] == "PointCloud2"
    assert obstacle["topic"] == "/livox/body_cloud_nav2"
    assert obstacle["marking"] is True
    assert obstacle["clearing"] is True
    assert "amcl" not in params
    assert params["global_costmap"]["global_costmap"]["ros__parameters"]["global_frame"] == "map"


def test_v9_nav2_relay_removes_floor_returns_from_obstacle_cloud():
    source = LAUNCH.read_text(encoding="utf-8")
    assert '"filter_min_z": 0.05' in source


def test_v9_launch_keeps_control_in_hold_until_explicit_mode_request():
    source = LAUNCH.read_text(encoding="utf-8")
    assert "require_physical_affordance" in source
    assert "set_control_mode" not in source
    assert '"output_cmd_topic": "/thesis/nav_cmd_vel"' in source
    assert "TimerAction" in source


def test_v9_profile_overlays_icp_quality_and_uses_nav2_integer_costmap_size():
    source = LAUNCH.read_text(encoding="utf-8")
    assert 'name="icp_registration"' in source
    assert "icp_v9_nav2.yaml" in source

    icp = yaml.safe_load(ICP_PARAMS.read_text(encoding="utf-8"))
    icp_values = icp["/icp_registration"]["ros__parameters"]
    assert icp_values["continuous_max_inlier_rmse"] == 0.24
    assert icp_values["continuous_max_median_distance"] == 0.20
    assert icp_values["continuous_realign_interval_sec"] == 1.0
    assert icp_values["manual_pose_xy_search_radius"] == 0.10
    assert icp_values["manual_pose_yaw_search_range"] == 0.10
    assert icp_values["preserve_3d_structure_for_planar_icp"] is False

    local = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))["local_costmap"]["local_costmap"]["ros__parameters"]
    assert type(local["width"]) is int
    assert type(local["height"]) is int
    assert local["inflation_layer"]["inflation_radius"] >= 0.47
    behavior = yaml.safe_load(PARAMS.read_text(encoding="utf-8"))["behavior_server"]["ros__parameters"]
    assert behavior["behavior_plugins"] == ["spin", "backup", "wait"]


def test_v9_launch_separates_sim_spawn_pose_from_map_initial_pose():
    source = LAUNCH.read_text(encoding="utf-8")
    assert '"initial_base_x": LaunchConfiguration("sim_initial_base_x")' in source
    assert '"initial_base_y": LaunchConfiguration("sim_initial_base_y")' in source
    assert '"initial_base_yaw": LaunchConfiguration("sim_initial_base_yaw")' in source


def _declared_launch_arguments(tree):
    result = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id == "DeclareLaunchArgument"):
            name = node.args[0].value if node.args else None
            default = None
            for keyword in node.keywords:
                if keyword.arg == "default_value":
                    default = _literal_string(keyword.value)
            result[name] = default
    return result


def test_v9_launch_exposes_condition_b_truth_tf_toggles_over_condition_c_defaults():
    """Condition B (isolated truth TF) is a launch-arg variant of the same file.

    The defaults must reproduce condition C exactly (FAST-LIO + ICP own the map
    frame, the bridge publishes no simulator TF), so nothing changes for the
    existing nav runs; condition B flips the toggles explicitly.
    """
    source = LAUNCH.read_text(encoding="utf-8")
    tree = ast.parse(source)
    arguments = _declared_launch_arguments(tree)
    assert arguments["publish_ground_truth_tf"] == "false"
    assert arguments["publish_ground_truth_odom_tf"] == "false"
    assert arguments["start_lio_odom_tf_bridge"] == "true"
    assert arguments["start_icp_localization"] == "true"
    assert arguments["publish_truth_localization_ok"] == "false"
    assert arguments["truth_localization_freshness_sec"] == "2.0"

    # The bridge launch now forwards the truth-TF edges from launch config.
    for toggle in ("publish_ground_truth_tf", "publish_ground_truth_odom_tf",
                   "start_lio_odom_tf_bridge"):
        assert f'LaunchConfiguration("{toggle}")' in source

    # ICP (and therefore its map->odom / /localization_ok ownership) is gated.
    icp = next(node for node in _node_calls(tree)
               if _literal_string(node.get("name")) == "icp_registration")
    assert icp.get("condition") is not None

    # Condition B's fail-closed /localization_ok substitute is wired by name.
    assert "publish_truth_localization_ok.py" in source
    assert ('condition=IfCondition(LaunchConfiguration('
            '"publish_truth_localization_ok"))') in source
