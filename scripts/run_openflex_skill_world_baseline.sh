#!/usr/bin/env bash
# Stage8.6 baseline-carrier skill world: the formal skill layer co-hosted with
# the deterministic sim_navigation baseline (NOT Nav2), exactly the stack the
# archived skill-layer full-chain batch (4/5) ran on.
#
# Ground-truth ``map`` TF (``publish_ground_truth_tf``), LIO odom bridge off, the
# v9 MuJoCo bridge (RGB-D), one MoveIt ``move_group``, the ``velocity_arbiter``,
# the deterministic ``sim_navigation`` baseline on ``/navigate_to_pose`` and the
# formal skill-layer ``navigation_node`` (18553).  The MCP gateway (:18556) is
# independent of the world and stays up across restarts, so the operator drives
# ``scripts/run_openflex_search_and_pick.py`` separately.
#
# Simulation only; every result remains ``physical_verification=false``.  Frozen
# scene/config/probes are never edited.
#
# Usage: run_openflex_skill_world_baseline.sh [outdir]
#        OPENFLEX_BRAIN_FORCE_CHAIN=... (unused here; driver-side)
set -uo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ws="${root}/openflex_ws"
thesis="${ws}/src/openflex_thesis"
scene_dir="${OPENFLEX_V9_SCENE_DIR:-${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9}"
scene="${OPENFLEX_V9_SCENE_MODEL:-${scene_dir}/scene.xml}"
runtime="${OPENFLEX_V9_RUNTIME_CONFIG:-${scene_dir}/runtime.yaml}"
shelf="${OPENFLEX_SIM_SHELF_SCENE_CONFIG:-${scene_dir}/shelf_scene.yaml}"
control="${thesis}/openflex_thesis_control/config/control.yaml"
outdir="${1:-${OPENFLEX_SKILL_WORLD_OUTDIR:-/tmp/opencode/skill_world_baseline}}"
mkdir -p "${outdir}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"

base_x="${OPENFLEX_V9_SIM_INITIAL_BASE_X:-0.0}"
base_y="${OPENFLEX_V9_SIM_INITIAL_BASE_Y:-3.6}"
base_yaw="${OPENFLEX_V9_SIM_INITIAL_BASE_YAW:--1.5707963267948966}"

python3 "${root}/scripts/stage7_bridge_params.py" --frozen-config "${runtime}" \
  --output "${outdir}/bridge_params.yaml" > "${outdir}/bridge_params.log" 2>&1

cleanup() {
  trap - EXIT INT TERM
  pkill -INT -f "mujoco_moveit.launch.py" 2>/dev/null || true
  pkill -INT -f "mujoco_core.launch.py" 2>/dev/null || true
  sleep 2
  for p in 'openflex_roboos_bridge[.]navigation_node' sim_navigation_node \
           velocity_arbiter 'mujoco_[b]ridge' 'moveit_ros_move_group/move[_]group' \
           'thesis_mujoco_robot_state[_]publisher' wait_for_robot_state; do
    pkill -f "$p" 2>/dev/null || true
  done
  sleep 2
}
trap cleanup EXIT INT TERM

echo "=== [baseline] pre-flight cleanup ==="
cleanup

set +u
source /opt/ros/humble/setup.bash
source "${ws}/install_v2/local_setup.bash"
# Last: the source overlay shadows stale install_v2 copies of the bridge / skill
# layer with the current source (editable egg-link installs).
source "${root}/local_dependencies/overlay_ws/install/local_setup.bash"
set -u

export OPENFLEX_ENABLE_SIM_NAV=1
export OPENFLEX_ENABLE_SIM_MANIPULATION=1
export OPENFLEX_ENABLE_SIM_PLACE=1
export OPENFLEX_SIM_SHELF_SCENE_CONFIG="${shelf}"
export OPENFLEX_KNOWN_MAP_PROFILE="${thesis}/openflex_thesis_experiments/config/known_map_profile.yaml"
export OPENFLEX_KNOWN_MAP_ROOT="${root}"
export OPENFLEX_V9_EXPERIMENT_CONFIG="${outdir}/bridge_params.yaml"
export OPENFLEX_NAV_POSE_BACKEND="v9_sim_navigation_baseline_NOT_PHYSICAL"

echo "=== [baseline] launching v9 MuJoCo bridge (RGB-D + ground-truth TF) at (${base_x}, ${base_y}, ${base_yaw}) ==="
ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
  scene_model_path:="${scene}" experiment_config:="${outdir}/bridge_params.yaml" \
  initial_base_x:="${base_x}" initial_base_y:="${base_y}" initial_base_yaw:="${base_yaw}" \
  enable_viewer:=false publish_rgbd:=true publish_lidar:=false \
  publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
  start_lio_odom_tf_bridge:=false > "${outdir}/mujoco.log" 2>&1 &
sleep 12

echo "=== [baseline] launching move_group (bridge owns the trajectory controllers) ==="
ros2 launch openflex_thesis_mujoco mujoco_moveit.launch.py > "${outdir}/moveit.log" 2>&1 &

echo "=== [baseline] launching velocity_arbiter + sim_navigation baseline ==="
python3 -c 'from openflex_thesis_control.velocity_arbiter_node import main; main()' \
  --ros-args --params-file "${control}" \
  -p require_physical_affordance:=false -p use_sim_time:=true \
  > "${outdir}/arbiter.log" 2>&1 &
python3 -c 'from openflex_thesis_mujoco.sim_navigation_node import main; main()' \
  --ros-args -p use_sim_time:=true -p max_linear_mps:=0.20 -p max_angular_rps:=0.35 \
  -p position_tolerance_m:=0.002 -p yaw_tolerance_rad:=0.003 \
  > "${outdir}/baseline_nav.log" 2>&1 &

echo "=== [baseline] waiting for MoveIt + arbiter + navigate_to_pose ==="
ready=0
for i in $(seq 1 120); do
  if ros2 service list 2>/dev/null | grep -q "^/apply_planning_scene$" \
     && ros2 service list 2>/dev/null | grep -q "^/compute_ik$" \
     && ros2 service list 2>/dev/null | grep -q "^/thesis/set_control_mode$" \
     && ros2 action list 2>/dev/null | grep -q "^/navigate_to_pose$"; then
    ready=1; break
  fi
  sleep 3
done
if [ "${ready}" != "1" ]; then
  echo "[baseline] stack did not become ready" >&2
  echo "--- mujoco.log tail ---" >&2; tail -30 "${outdir}/mujoco.log" >&2 || true
  exit 1
fi
echo "[baseline] stack ready after ~$((i*3))s"

echo "=== [baseline] skill navigation_node (18553) ==="
python3 -m openflex_roboos_bridge.navigation_node --ros-args -p use_sim_time:=true \
  -p scene_config:="${runtime}" -p scene_model:="${scene}" \
  -p journal:="${root}/local_dependencies/openflex_roboos/navigation_operations.jsonl" \
  > "${outdir}/navnode.log" 2>&1 &

nav_ready=0
for _ in $(seq 1 60); do
  if ss -ltn 2>/dev/null | grep -q ':18553'; then nav_ready=1; break; fi
  sleep 2
done
if [ "${nav_ready}" != "1" ]; then
  echo "[baseline] skill navigation_node not up" >&2
  tail -20 "${outdir}/navnode.log" >&2 || true
  exit 1
fi
echo "[baseline] skill node up (18553)."

echo "=== [baseline] readiness snapshot ==="
ros2 node list 2>/dev/null | grep -iE "bridge|arbiter|move_group|robot_state" | sort
ros2 action list 2>/dev/null | grep -E "navigate_to_pose" || true

echo "=== [baseline] world up; hold. MCP gateway :18556 is independent. ==="
wait
