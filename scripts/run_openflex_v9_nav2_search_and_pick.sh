#!/usr/bin/env bash
# Stage8.6 CONDITION B bring-up: real Nav2 (v9_nav2.launch.py) with the
# simulation-only ground-truth TF / truth-localization-OK condition co-hosted
# with MoveIt, a deterministic fine-leg navigation baseline and the formal
# skill-layer navigation_node (18553), so the MCP search_and_pick composite can
# drive the whole instruction.
#
# Layout of the chain (coarse/fine split, exactly the reviewed D2 pattern):
#   * long transits (shelf viewpoints)  -> real Nav2 on /navigate_to_pose;
#   * precision terminal stands (the Stage-6 grasp stand and the placement
#     approach) -> the deterministic baseline on /navigate_to_pose_baseline,
#     selected by the skill layer via OPENFLEX_FINE_NAV_ACTION.
#
# This script only brings the world up and holds; the MCP gateway (:18556) is
# independent of the world and stays up across restarts, so the operator drives
# scripts/run_openflex_search_and_pick.py separately against port 18556.
#
# Condition B is reported SEPARATELY and is never merged with condition C; every
# result remains physical_verification=false / simulation only.
#
# Usage: run_openflex_v9_nav2_search_and_pick.sh [outdir]
set -uo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export OPENFLEX_ROOT="${OPENFLEX_ROOT:-${root}}"

scene_dir="${OPENFLEX_V9_SCENE_DIR:-${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9}"
scene="${OPENFLEX_V9_SCENE_MODEL:-${scene_dir}/scene.xml}"
runtime="${OPENFLEX_V9_RUNTIME_CONFIG:-${scene_dir}/runtime.yaml}"
shelf="${OPENFLEX_SIM_SHELF_SCENE_CONFIG:-${scene_dir}/shelf_scene.yaml}"
map_yaml="${OPENFLEX_V9_MAP_YAML:-${root}/local_dependencies/openflex_thesis/mujoco_maps/map_20261130_195114/2d/map.yaml}"
pcd="${OPENFLEX_V9_MAP_PCD:-${root}/local_dependencies/openflex_thesis/mujoco_maps/map_20261130_195114/3d/map.pcd}"
outdir="${1:-${OPENFLEX_V9_OUTDIR:-/tmp/opencode/v9nav2_condb}}"
mkdir -p "${outdir}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
[[ "${ROS_DOMAIN_ID}" == "83" ]] || { echo "condition B requires ROS_DOMAIN_ID=83" >&2; exit 1; }
export MUJOCO_GL="${MUJOCO_GL:-egl}"

# Reference scene start: the audited v9 initial pose (x 0, y 3.6, yaw -pi/2).
base_x="${OPENFLEX_V9_SIM_INITIAL_BASE_X:-0.0}"
base_y="${OPENFLEX_V9_SIM_INITIAL_BASE_Y:-3.6}"
base_yaw="${OPENFLEX_V9_SIM_INITIAL_BASE_YAW:--1.5707963267948966}"

python3 "${root}/scripts/stage7_bridge_params.py" --frozen-config "${runtime}" \
  --output "${outdir}/bridge_params.yaml" > "${outdir}/bridge_params.log" 2>&1

cleanup() {
  trap - EXIT INT TERM
  pkill -INT -f "v9_nav2.launch.py" 2>/dev/null || true
  pkill -INT -f "mujoco_moveit.launch.py" 2>/dev/null || true
  sleep 2
  for p in 'openflex_roboos_bridge[.]navigation_node' controller_server planner_server \
           bt_navigator behavior_server velocity_smoother 'mujoco_[b]ridge' icp_registration \
           lio_node velocity_arbiter cmd_vel_safety_gate pointcloud_qos_relay \
           wait_for_localization_ready 'moveit_ros_move_group/move[_]group' \
           'thesis_mujoco_robot_state[_]publisher' nav2_map_server lifecycle_manager \
           sim_navigation_node; do
    pkill -f "$p" 2>/dev/null || true
  done
  sleep 2
}
trap cleanup EXIT INT TERM

echo "=== [condB] pre-flight cleanup ==="
cleanup

set +u
source /opt/ros/humble/setup.bash
[[ -f "${root}/openflex_ws/install_lio/local_setup.bash" ]] && source "${root}/openflex_ws/install_lio/local_setup.bash"
[[ -f "${root}/install_icp_v9/local_setup.bash" ]] && source "${root}/install_icp_v9/local_setup.bash"
[[ -f "${root}/install_mapping/local_setup.bash" ]] && source "${root}/install_mapping/local_setup.bash"
source "${root}/openflex_ws/install_v2/local_setup.bash"
[[ -f "${root}/openflex_ws/install_v9_nav2/setup.bash" ]] && source "${root}/openflex_ws/install_v9_nav2/setup.bash"
if ! ros2 pkg prefix swerve_navigation >/dev/null 2>&1; then
  source "${root}/openflex_ws/install_v9_nav2/share/swerve_navigation/local_setup.bash"
fi
# Last: the source overlay shadows stale install_v2 copies of the bridge/skill
# layer with the current source (editable egg-link installs).
source "${root}/local_dependencies/overlay_ws/install/local_setup.bash"
set -u

export OPENFLEX_ENABLE_SIM_NAV=1
export OPENFLEX_ENABLE_SIM_MANIPULATION=1
export OPENFLEX_ENABLE_SIM_PLACE=1
export OPENFLEX_SIM_SHELF_SCENE_CONFIG="${shelf}"
export OPENFLEX_KNOWN_MAP_PROFILE="${root}/openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_profile.yaml"
export OPENFLEX_KNOWN_MAP_ROOT="${root}"
export OPENFLEX_V9_EXPERIMENT_CONFIG="${outdir}/bridge_params.yaml"
export OPENFLEX_FINE_NAV_ACTION="${OPENFLEX_FINE_NAV_ACTION:-/navigate_to_pose_baseline}"
export OPENFLEX_NAV_POSE_BACKEND="v9_nav2_condition_B_coarse_plus_deterministic_baseline_fine_NOT_PHYSICAL"

echo "=== [condB] launching real Nav2 v9 stack (ground-truth TF, ICP off) ==="
ros2 launch openflex_thesis_mujoco v9_nav2.launch.py \
  scene_model_path:="${scene}" experiment_config:="${outdir}/bridge_params.yaml" \
  map_yaml:="${map_yaml}" pcd_path:="${pcd}" \
  publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
  start_lio_odom_tf_bridge:=false start_icp_localization:=false \
  publish_truth_localization_ok:=true \
  sim_initial_base_x:="${base_x}" sim_initial_base_y:="${base_y}" sim_initial_base_yaw:="${base_yaw}" \
  initial_pose_x:="${base_x}" initial_pose_y:="${base_y}" initial_pose_yaw:="${base_yaw}" \
  enable_viewer:=false > "${outdir}/nav2.log" 2>&1 &
nav2_launcher=$!

echo "=== [condB] launching move_group ==="
ros2 launch openflex_thesis_mujoco mujoco_moveit.launch.py > "${outdir}/moveit.log" 2>&1 &
moveit_launcher=$!

echo "=== [condB] launching deterministic fine baseline on ${OPENFLEX_FINE_NAV_ACTION} ==="
python3 -c 'from openflex_thesis_mujoco.sim_navigation_node import main; main()' \
  --ros-args -p use_sim_time:=true -p action_name:="${OPENFLEX_FINE_NAV_ACTION}" \
  -p max_linear_mps:=0.20 -p max_angular_rps:=0.35 \
  -p position_tolerance_m:=0.002 -p yaw_tolerance_rad:=0.003 \
  > "${outdir}/baseline_nav.log" 2>&1 &
baseline_pid=$!

echo "=== [condB] waiting for Nav2 navigate_to_pose + fine baseline + MoveIt + control ==="
ready=0
for i in $(seq 1 120); do
  if ros2 action list 2>/dev/null | grep -q "^/navigate_to_pose$" \
     && ros2 action list 2>/dev/null | grep -q "^${OPENFLEX_FINE_NAV_ACTION}$" \
     && ros2 service list 2>/dev/null | grep -q "^/compute_ik$" \
     && ros2 service list 2>/dev/null | grep -q "^/thesis/set_control_mode$"; then
    ready=1; break
  fi
  sleep 3
done
if [ "${ready}" != "1" ]; then
  echo "[condB] stack did not become ready" >&2
  echo "--- nav2.log tail ---" >&2; tail -30 "${outdir}/nav2.log" >&2 || true
  exit 1
fi
echo "[condB] stack ready after ~$((i*3))s"

echo "=== [condB] skill navigation_node (18553) ==="
python3 -m openflex_roboos_bridge.navigation_node --ros-args -p use_sim_time:=true \
  -p scene_config:="${runtime}" -p scene_model:="${scene}" \
  -p journal:="${root}/local_dependencies/openflex_roboos/navigation_operations.jsonl" \
  > "${outdir}/navnode.log" 2>&1 &
navnode_pid=$!

nav_ready=0
for _ in $(seq 1 60); do
  if ss -ltn 2>/dev/null | grep -q ':18553'; then nav_ready=1; break; fi
  sleep 2
done
if [ "${nav_ready}" != "1" ]; then
  echo "[condB] skill navigation_node not up" >&2
  tail -20 "${outdir}/navnode.log" >&2 || true
  exit 1
fi
echo "[condB] skill node up (18553)."

echo "=== [condB] readiness snapshot ==="
ros2 node list 2>/dev/null | grep -iE "bridge|arbiter|bt_navigator|controller_server|move_group" | sort
ros2 action list 2>/dev/null | grep -E "navigate_to_pose" || true

echo "=== [condB] world up. PIDs: nav2=${nav2_launcher} moveit=${moveit_launcher} navnode=${navnode_pid} baseline=${baseline_pid} ==="
echo "=== [condB] hold; run the MCP driver separately against :18556 ==="
wait
