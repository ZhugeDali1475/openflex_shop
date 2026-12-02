#!/usr/bin/env bash
# Stage 5: plan-only ONLINE visual grasp probe on the frozen v9 single-red scene.
#
# Brings up only what the plan-only visual grasp chain needs:
#   * the v9 MuJoCo bridge with RGB-D on and ground-truth ``map`` TF (no Nav2,
#     no FAST-LIO/ICP), spawned at the known red-visible viewpoint so the frozen
#     item is in view;
#   * one plan-only ``move_group`` (no controllers, no executors).
# Then it runs scripts/probe_openflex_visual_grasp_online.py, which detects the
# red target online, builds the truth-free visual grasp request and applies the
# target volume + static shelf obstacles to the real MoveIt planning scene.
#
# It never executes motion and never authorizes grasping.
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/stage5_visual_grasp_online/$(date +%Y%m%d_%H%M%S)}"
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

scene_dir="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9"
scene="${scene_dir}/scene.xml"
runtime="${scene_dir}/runtime.yaml"
shelf="${scene_dir}/shelf_scene.yaml"

# Known-map red-visible viewpoint shelf_view_thesis_shelf_00 ("vp00"). The probe
# is spawned here instead of driving Nav2, so the chain only needs the
# ground-truth map TF and MoveIt.
base_x="${OPENFLEX_PROBE_BASE_X:--0.0525}"
base_y="${OPENFLEX_PROBE_BASE_Y:-0.77}"
base_yaw="${OPENFLEX_PROBE_BASE_YAW:-0.0}"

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
trap cleanup_stack EXIT INT TERM

echo "=== pre-flight cleanup ==="
cleanup_stack

echo "=== launching v9 MuJoCo bridge (RGB-D + ground-truth TF) at (${base_x}, ${base_y}, ${base_yaw}) ==="
ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
  scene_model_path:="${scene}" \
  experiment_config:="${runtime}" \
  initial_base_x:="${base_x}" \
  initial_base_y:="${base_y}" \
  initial_base_yaw:="${base_yaw}" \
  enable_viewer:=false publish_rgbd:=true publish_lidar:=false \
  publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
  start_lio_odom_tf_bridge:=false > "${outdir}/mujoco.log" 2>&1 &
sleep 12

echo "=== launching plan-only move_group ==="
ros2 launch openarmx_integrated_moveit_config sim_moveit.launch.py \
  use_rviz:=false require_controllers:=false \
  start_command_bridge:=false start_base_navigation_bridge:=false \
  start_pick_task_executor:=false start_joint_posture_executor:=false \
  whole_body_solver_strategy:=hierarchical \
  stage_zero_routing_enabled:=true stage_c_analytic_correction_enabled:=true \
  > "${outdir}/moveit.log" 2>&1 &

ready=0
for _ in $(seq 1 90); do
  if ros2 service list 2>/dev/null | grep -q "^/apply_planning_scene$" \
     && ros2 service list 2>/dev/null | grep -q "^/check_state_validity$"; then
    ready=1; break
  fi
  sleep 2
done
if [ "${ready}" != "1" ]; then
  echo "MoveIt planning services did not become ready" >&2
  exit 1
fi
sleep 5

echo "=== running online visual grasp probe ==="
python3 "${root}/scripts/probe_openflex_visual_grasp_online.py" \
  --shelf-scene "${shelf}" \
  --query "红色的快递盒" --color red \
  --output "${outdir}" || echo "probe exit $?"

echo "=== result ==="
cat "${outdir}/result.json" 2>/dev/null | head -c 400 || true
echo
echo "=== done: ${outdir} ==="
