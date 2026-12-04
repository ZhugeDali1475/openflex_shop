#!/usr/bin/env bash
# P1: exercise the mobile-cerebellum skill on the deterministic nav baseline.
#
# Stack (base only, no MoveIt, no manipulation):
#   MuJoCo bridge (frozen v9 scene, ground-truth odom/TF)
#   velocity_arbiter      (exclusive /thesis/cmd_vel_selected, mode handshake)
#   sim_navigation_node   (deterministic /navigate_to_pose baseline, NOT Nav2)
#
# usage:
#   run_mobile_cerebellum_p1.sh <p0-feasibility-dir> [pickup|delivery] [outdir] [probe args...]
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
feasibility="${1:?P0 feasibility run directory required}"
task="${2:-pickup}"
outdir="${3:-${root}/artifacts/stage8_5_success_rate/p1_mobile_cerebellum/$(date +%Y%m%d_%H%M%S)_${task}}"
shift $(( $# >= 3 ? 3 : $# )) || true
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
export PYTHONPATH="${ws}/src/openflex_thesis/openflex_thesis_mujoco:${ws}/src/openflex_thesis/openflex_thesis_control:${ws}/src/openflex_thesis/openflex_roboos_bridge:${root}/scripts:${PYTHONPATH:-}"

scene_dir="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9"
scene="${scene_dir}/scene.xml"
runtime="${scene_dir}/runtime.yaml"

bridge_params="${outdir}/bridge_params.yaml"
python3 "${root}/scripts/stage7_bridge_params.py" \
  --frozen-config "${runtime}" --output "${bridge_params}" \
  > "${outdir}/bridge_params.log" 2>&1

base_x="${OPENFLEX_P1_BASE_X:-0.0}"
base_y="${OPENFLEX_P1_BASE_Y:-3.6}"
base_yaw="${OPENFLEX_P1_BASE_YAW:--1.5707963267948966}"

children=()
cleanup_stack() {
  trap - EXIT INT TERM
  for child in "${children[@]}"; do kill -INT "${child}" 2>/dev/null || true; done
  sleep 2
  for child in "${children[@]}"; do kill -TERM "${child}" 2>/dev/null || true; done
  for child in "${children[@]}"; do wait "${child}" 2>/dev/null || true; done
  pkill -f "openflex_thesis_mujoco/mujoco_bridge" 2>/dev/null || true
  pkill -f "sim_navigation_node" 2>/dev/null || true
  pkill -f "velocity_arbiter_node" 2>/dev/null || true
}
trap cleanup_stack EXIT INT TERM

echo "=== pre-flight cleanup ==="
pkill -INT -f "mujoco_moveit.launch.py" 2>/dev/null || true
pkill -INT -f "mujoco_core.launch.py" 2>/dev/null || true
sleep 2
pkill -f "sim_navigation_node" 2>/dev/null || true
pkill -f "velocity_arbiter_node" 2>/dev/null || true
pkill -f "openflex_thesis_mujoco/mujoco_bridge" 2>/dev/null || true
sleep 2

echo "=== launching v9 MuJoCo bridge at home (${base_x}, ${base_y}, ${base_yaw}) ==="
ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
  scene_model_path:="${scene}" \
  experiment_config:="${bridge_params}" \
  initial_base_x:="${base_x}" \
  initial_base_y:="${base_y}" \
  initial_base_yaw:="${base_yaw}" \
  enable_viewer:=false publish_rgbd:=false publish_lidar:=false \
  publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
  start_lio_odom_tf_bridge:=false > "${outdir}/mujoco.log" 2>&1 &
children+=("$!")
sleep 12

echo "=== launching velocity arbiter ==="
/usr/bin/python3 -c 'from openflex_thesis_control.velocity_arbiter_node import main; main()' \
  --ros-args --params-file "${ws}/src/openflex_thesis/openflex_thesis_control/config/control.yaml" \
  -p use_sim_time:=true > "${outdir}/arbiter.log" 2>&1 &
children+=("$!")

echo "=== launching deterministic nav baseline (NOT Nav2) ==="
/usr/bin/python3 -c 'from openflex_thesis_mujoco.sim_navigation_node import main; main()' \
  --ros-args -p use_sim_time:=true -p max_linear_mps:=0.15 -p max_angular_rps:=0.25 \
  -p position_tolerance_m:=0.008 -p yaw_tolerance_rad:=0.01 \
  > "${outdir}/baseline_nav.log" 2>&1 &
children+=("$!")

echo "=== waiting for baseline action + odometry ==="
ready=0
for _ in $(seq 1 60); do
  if ros2 topic list 2>/dev/null | grep -q "^/swerve_drive_controller/odom$" \
     && ros2 action list 2>/dev/null | grep -q "^/navigate_to_pose$"; then
    ready=1; break
  fi
  sleep 2
done
if [ "${ready}" != "1" ]; then
  echo "navigation stack did not become ready" >&2
  exit 1
fi
sleep 3

echo "=== running P1 mobile-cerebellum probe (task=${task}) ==="
python3 "${root}/scripts/probe_mobile_cerebellum_p1.py" \
  --task "${task}" \
  --feasibility-dir "${feasibility}" \
  --output "${outdir}" \
  --execute "$@" || echo "probe exit $?"

echo "=== evidence ==="
echo "outdir: ${outdir}"
ls -1 "${outdir}"