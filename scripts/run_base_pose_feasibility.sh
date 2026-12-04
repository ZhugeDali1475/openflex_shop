#!/usr/bin/env bash
# P0: task-conditioned base-pose feasibility map (plan only, frozen v9 scene).
#
# Launches the MuJoCo bridge (RGB-D + ground-truth TF) and a single MoveIt
# move_group, then runs probe_base_pose_feasibility.py.  No navigation, no
# controller, no motion: the probe only calls /compute_ik, /check_state_validity
# and the planning-scene services, and audits each solution in MuJoCo.
#
# usage:
#   run_base_pose_feasibility.sh [outdir] [both|pickup|delivery] [extra probe args...]
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/stage8_5_success_rate/base_pose_feasibility/$(date +%Y%m%d_%H%M%S)}"
task="${2:-both}"
shift $(( $# >= 2 ? 2 : $# )) || true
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

# Reuse the Stage-7 left-arm tuck overlay so the inactive arm clears the
# delivery table in the frozen scene; the frozen asset itself is untouched.
bridge_params="${outdir}/bridge_params.yaml"
python3 "${root}/scripts/stage7_bridge_params.py" \
  --frozen-config "${runtime}" --output "${bridge_params}" \
  > "${outdir}/bridge_params.log" 2>&1
cat "${outdir}/bridge_params.log"

base_x="${OPENFLEX_P0_BASE_X:-0.0}"
base_y="${OPENFLEX_P0_BASE_Y:-3.6}"
base_yaw="${OPENFLEX_P0_BASE_YAW:--1.5707963267948966}"

cleanup_stack() {
  pkill -INT -f "mujoco_moveit.launch.py" 2>/dev/null || true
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

echo "=== launching v9 MuJoCo bridge at home (${base_x}, ${base_y}, ${base_yaw}) ==="
ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
  scene_model_path:="${scene}" \
  experiment_config:="${bridge_params}" \
  initial_base_x:="${base_x}" \
  initial_base_y:="${base_y}" \
  initial_base_yaw:="${base_yaw}" \
  enable_viewer:=false publish_rgbd:=true publish_lidar:=false \
  publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
  start_lio_odom_tf_bridge:=false > "${outdir}/mujoco.log" 2>&1 &
sleep 12

echo "=== launching move_group (bridge owns the trajectory controllers) ==="
ros2 launch openflex_thesis_mujoco mujoco_moveit.launch.py \
  > "${outdir}/moveit.log" 2>&1 &

ready=0
for _ in $(seq 1 90); do
  services="$(ros2 service list 2>/dev/null || true)"
  if grep -q "^/apply_planning_scene$" <<<"${services}" \
     && grep -q "^/get_planning_scene$" <<<"${services}" \
     && grep -q "^/compute_ik$" <<<"${services}" \
     && grep -q "^/check_state_validity$" <<<"${services}"; then
    ready=1; break
  fi
  sleep 2
done
if [ "${ready}" != "1" ]; then
  echo "MoveIt planning services did not become ready" >&2
  exit 1
fi
sleep 5

echo "=== running P0 feasibility probe (task=${task}) ==="
python3 "${root}/scripts/probe_base_pose_feasibility.py" \
  --output "${outdir}" \
  --scene-model "${scene}" \
  --shelf-scene "${shelf}" \
  --scene-config "${bridge_params}" \
  --task "${task}" "$@" || echo "probe exit $?"

echo "=== rendering result ==="
python3 "${root}/scripts/render_base_pose_feasibility.py" \
  --result "${outdir}/result.json" --output "${outdir}" \
  || echo "render exit $?"

echo "=== evidence ==="
echo "outdir: ${outdir}"
ls -1 "${outdir}"