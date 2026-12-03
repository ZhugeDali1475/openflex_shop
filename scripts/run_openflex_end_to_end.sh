#!/usr/bin/env bash
# Stage 8: end-to-end known-map closed loop (happy path).
#
# Launches the frozen v9 MuJoCo truth-map stack (RGB-D on, ground-truth ``map``
# TF) with the base at the frozen home pose ``initial_base_pose`` (0, 3.6, -pi/2),
# a single MoveIt ``move_group``, the ``velocity_arbiter`` (sole owner of
# /thesis/control_mode) and the deterministic ``sim_navigation`` baseline (a
# /navigate_to_pose server, explicitly NOT Nav2).  The probe then runs the whole
# loop in one process: baseline navigate to the red-visible pickup viewpoint ->
# online unique red candidate + Stage-6 grasp + independent attachment verify ->
# Stage-7 carry + audited place + actual-pose release + reverse-retrace retreat
# + independent release verify.
#
# usage: run_openflex_end_to_end.sh [outdir] [plan|execute]
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/stage8_end_to_end/$(date +%Y%m%d_%H%M%S)}"
mode="${2:-plan}"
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
control="${ws}/src/openflex_thesis/openflex_thesis_control/config/control.yaml"

# Reuse the Stage-7 left-arm tuck overlay (frozen runtime copy + one override)
# so the inactive left arm clears the delivery table on the final approach; the
# frozen assets are never edited.
bridge_params="${outdir}/bridge_params.yaml"
python3 "${root}/scripts/stage7_bridge_params.py" \
  --frozen-config "${runtime}" --output "${bridge_params}" \
  > "${outdir}/bridge_params.log" 2>&1
cat "${outdir}/bridge_params.log"

# Frozen home / start pose (initial_base_pose); overridable for debugging.
base_x="${OPENFLEX_PROBE_BASE_X:-0.0}"
base_y="${OPENFLEX_PROBE_BASE_Y:-3.6}"
base_yaw="${OPENFLEX_PROBE_BASE_YAW:--1.5707963267948966}"

extra=()
if [ "${mode}" = "execute" ]; then extra+=(--execute); fi
obstacle_margin="${OPENFLEX_PROBE_OBSTACLE_MARGIN:-0.006}"
grasp_point="${OPENFLEX_PROBE_GRASP_POINT:-support_top_mid}"

cleanup_stack() {
  pkill -INT -f "mujoco_moveit.launch.py" 2>/dev/null || true
  pkill -INT -f "mujoco_core.launch.py" 2>/dev/null || true
  pkill -f "velocity_arbiter_node" 2>/dev/null || true
  pkill -f "sim_navigation_node" 2>/dev/null || true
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

echo "=== launching v9 MuJoCo bridge (RGB-D + ground-truth TF) at home (${base_x}, ${base_y}, ${base_yaw}) ==="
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

echo "=== launching velocity_arbiter (owns control mode) + sim_navigation baseline ==="
python3 -c 'from openflex_thesis_control.velocity_arbiter_node import main; main()' \
  --ros-args --params-file "${control}" \
  -p require_physical_affordance:=false -p use_sim_time:=true \
  > "${outdir}/arbiter.log" 2>&1 &
python3 -c 'from openflex_thesis_mujoco.sim_navigation_node import main; main()' \
  --ros-args -p use_sim_time:=true -p max_linear_mps:=0.20 -p max_angular_rps:=0.35 \
  -p position_tolerance_m:=0.002 -p yaw_tolerance_rad:=0.003 \
  > "${outdir}/nav.log" 2>&1 &

ready=0
for _ in $(seq 1 90); do
  if ros2 service list 2>/dev/null | grep -q "^/apply_planning_scene$" \
     && ros2 service list 2>/dev/null | grep -q "^/compute_ik$" \
     && ros2 service list 2>/dev/null | grep -q "^/thesis/set_control_mode$"; then
    ready=1; break
  fi
  sleep 2
done
if [ "${ready}" != "1" ]; then
  echo "MoveIt/arbiter services did not become ready" >&2
  exit 1
fi
nav_ready=0
for _ in $(seq 1 30); do
  if ros2 action list 2>/dev/null | grep -q "^/navigate_to_pose$"; then nav_ready=1; break; fi
  sleep 1
done
if [ "${nav_ready}" != "1" ]; then
  echo "sim_navigation /navigate_to_pose action did not become ready" >&2
  exit 1
fi
sleep 5

echo "=== running end-to-end probe (mode=${mode}) ==="
python3 "${root}/scripts/probe_openflex_end_to_end.py" \
  --shelf-scene "${shelf}" \
  --scene-model "${scene}" \
  --scene-config "${bridge_params}" \
  --color red \
  --obstacle-margin "${obstacle_margin}" \
  --grasp-point "${grasp_point}" \
  --output "${outdir}" "${extra[@]}" || echo "probe exit $?"

echo "=== result ==="
python3 - "$outdir/result.json" <<'PY' 2>/dev/null || head -c 800 "${outdir}/result.json" 2>/dev/null || true
import json, sys
d = json.load(open(sys.argv[1]))
search = d.get('search_leg') or {}
detection = search.get('detection') or {}
approach = d.get('approach') or {}
closed = d.get('closed_loop') or {}
print({'end_to_end_success': d.get('end_to_end_success'),
       'fail_closed': d.get('fail_closed'),
       'failure_reasons': d.get('failure_reasons'),
       'approach_ok': approach.get('approach_ok'),
       'approach_xy': approach.get('arrival_xy_yaw'),
       'detection_outcome': detection.get('outcome'),
       'unique_authorized': search.get('unique_candidate_authorized'),
       'independent_grasp_verified': search.get('independent_grasp_verified'),
       'deliver_success': closed.get('deliver_success'),
       'release_status': closed.get('release_status'),
       'independent_release_verified': closed.get('independent_release_verified'),
       'safety_stop': (d.get('approach') or {}).get('safety_stop') or closed.get('safety_stop')})
PY
echo
echo "=== done: ${outdir} ==="
