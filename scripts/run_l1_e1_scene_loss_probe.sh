#!/usr/bin/env bash
# G1 mechanism probe: reproduce the "collision scene silently dropped" mode.
#
# Launches the isolated v9 MuJoCo state source with the map->odom ground-truth
# TF DISABLED (so the `map` frame is absent) while keeping odom->base_link, then
# runs the scene-effect diagnostic.  The runner declares its shelf/local-obstacle
# boxes in the `map` frame; with no `map` frame MoveIt cannot transform them into
# the planning frame and drops them, so IK should see no world obstacles.
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/l1_e1_stage4_diagnosis}"
mkdir -p "${outdir}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export OPENFLEX_ROOT="${root}"
export OPENFLEX_WORKSPACE="${ws}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export PYTHONUNBUFFERED=1

set +u
source /opt/ros/humble/setup.bash
source "${ws}/install_v2/local_setup.bash"
set -u

scene="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml"
v9cfg="${ws}/install_v2/openflex_thesis_mujoco/share/openflex_thesis_mujoco/config/mujoco_v9_nav2.yaml"
frozen="${ws}/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_frozen.yaml"

cleanup_stack() {
  pkill -INT -f "sim_moveit.launch.py" 2>/dev/null || true
  pkill -INT -f "mujoco_core.launch.py" 2>/dev/null || true
  sleep 3
  pkill -f "moveit_ros_move_group/move_group" 2>/dev/null || true
  pkill -f "openflex_thesis_mujoco/mujoco_bridge" 2>/dev/null || true
  pkill -f "wait_for_robot_state" 2>/dev/null || true
  pkill -f "thesis_mujoco_robot_state_publisher" 2>/dev/null || true
  sleep 3
}

cleanup_stack
ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
  scene_model_path:="${scene}" \
  experiment_config:="${v9cfg}" \
  enable_viewer:=false publish_rgbd:=false publish_lidar:=false \
  publish_ground_truth_tf:=false publish_ground_truth_odom_tf:=true \
  start_lio_odom_tf_bridge:=false > "${outdir}/routed_nomap_sim.log" 2>&1 &
sleep 12
ros2 launch openarmx_integrated_moveit_config sim_moveit.launch.py \
  use_rviz:=false require_controllers:=false \
  start_command_bridge:=false start_base_navigation_bridge:=false \
  start_pick_task_executor:=false start_joint_posture_executor:=false \
  whole_body_solver_strategy:=hierarchical \
  stage_zero_routing_enabled:=true \
  stage_c_analytic_correction_enabled:=true \
  > "${outdir}/routed_nomap_moveit.log" 2>&1 &
for _ in $(seq 1 90); do
  if ros2 service list 2>/dev/null | grep -q "^/compute_ik$"; then break; fi
  sleep 2
done
sleep 5
python3 "${root}/scripts/diagnose_l1_e1_scene_effect.py" \
  --manifest "${frozen}" --label "routed_nomap_tf" \
  --output "${outdir}/scene_effect_routed_nomap_tf.json"
cleanup_stack
echo "=== [G1b] done ==="
