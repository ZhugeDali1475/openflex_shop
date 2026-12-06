#!/usr/bin/env bash
# Stage 8.6 D2 end-to-end integration runner.
#
# Stack = the formal v9 Nav2 chain (mujoco_core + FAST-LIO2 + ICP + map_server +
# Nav2 + cmd_vel gate + velocity_arbiter), plus the deterministic baseline on
# a *second* action name, plus move_group for the frozen Stage-6/7 arm skills.
# The probe drives Nav2 to the delivery corridor standoff and the bounded
# deterministic final leg + P3 close into the P0 window; grasp/place are frozen.
#
# Frozen scene/config/probes are never edited.
#
# usage: run_openflex_nav_standoff_e2e.sh <p0-feasibility-dir> <outdir>
set -uo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
feasibility="${1:?P0 feasibility run directory required}"
outdir="${2:-${root}/artifacts/stage8_6_reliability/d2_nav_standoff/$(date +%Y%m%d_%H%M%S)_e2e}"
mkdir -p "${outdir}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export OPENFLEX_ROOT="${root}"
export OPENFLEX_WORKSPACE="${ws}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export PYTHONUNBUFFERED=1

sha256sum \
  "${root}/scripts/openflex_nav_standoff.py" \
  "${root}/scripts/probe_openflex_navstandoff_e2e.py" \
  "${root}/scripts/probe_openflex_reliability.py" \
  "${root}/scripts/probe_openflex_end_to_end.py" \
  "${root}/scripts/probe_openflex_carry_deliver.py" \
  "${root}/scripts/mobile_cerebellum.py" \
  "${root}/scripts/mobile_cerebellum_ros.py" \
  "${root}/scripts/run_openflex_nav_standoff_e2e.sh" \
  > "${outdir}/source_sha256.txt"

scene_dir="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9"
scene="${scene_dir}/scene.xml"
runtime="${scene_dir}/runtime.yaml"
shelf="${scene_dir}/shelf_scene.yaml"

bridge_params="${outdir}/bridge_params.yaml"
python3 "${root}/scripts/stage7_bridge_params.py" \
  --frozen-config "${runtime}" --output "${bridge_params}" \
  > "${outdir}/bridge_params.log" 2>&1

base_x="${OPENFLEX_D2_BASE_X:-0.0}"
base_y="${OPENFLEX_D2_BASE_Y:-3.6}"
base_yaw="${OPENFLEX_D2_BASE_YAW:--1.5707963267948966}"

cleanup_stack() {
  trap - EXIT INT TERM
  pkill -INT -f "mujoco_moveit.launch.py" 2>/dev/null || true
  pkill -INT -f "v9_nav2.launch.py" 2>/dev/null || true
  pkill -INT -f "mujoco_core.launch.py" 2>/dev/null || true
  sleep 2
  pkill -f "sim_navigation_baseline_not_nav2" 2>/dev/null || true
  pkill -f "sim_navigation_node" 2>/dev/null || true
  pkill -f "moveit_ros_move_group/move_group" 2>/dev/null || true
  pkill -f "velocity_arbiter" 2>/dev/null || true
  pkill -f "openflex_thesis_mujoco/mujoco_bridge" 2>/dev/null || true
  pkill -f icp_registration 2>/dev/null || true
  pkill -f lio_node 2>/dev/null || true
  pkill -f controller_server 2>/dev/null || true
  pkill -f planner_server 2>/dev/null || true
  pkill -f bt_navigator 2>/dev/null || true
  pkill -f behavior_server 2>/dev/null || true
  pkill -f velocity_smoother 2>/dev/null || true
  pkill -f "cmd_vel_safety_gate" 2>/dev/null || true
  for _ in $(seq 1 20); do
    if ! pgrep -f 'v9_nav2.launch.py|mujoco_moveit.launch.py|mujoco_core.launch.py|controller_server|planner_server|bt_navigator|mujoco_bridge|icp_registration|lio_node|velocity_arbiter|sim_navigation_baseline' >/dev/null 2>&1; then
      break
    fi
    sleep 1
  done
  # Force-kill any launch parent or child that ignored SIGINT, so a fresh run
  # never starts on top of a stale simulator on the same ROS domain.
  pkill -9 -f "mujoco_moveit.launch.py" 2>/dev/null || true
  pkill -9 -f "v9_nav2.launch.py" 2>/dev/null || true
  pkill -9 -f "mujoco_core.launch.py" 2>/dev/null || true
  pkill -9 -f "openflex_thesis_mujoco/mujoco_bridge" 2>/dev/null || true
  pkill -9 -f "velocity_arbiter" 2>/dev/null || true
  pkill -9 -f "sim_navigation_node" 2>/dev/null || true
  sleep 2
}
trap cleanup_stack EXIT INT TERM

echo "=== pre-flight cleanup ==="
cleanup_stack

wait_action() {
  local action="$1"
  for _ in $(seq 1 40); do
    if ros2 action list 2>/dev/null | grep -q "^${action}$"; then return 0; fi
    sleep 1
  done
  return 1
}

wait_nav2_ready() {
  local logfile="$1"
  local deadline=$((SECONDS + 300))
  while [ "${SECONDS}" -lt "${deadline}" ]; do
    # The deliverable is the served Nav2 action, so test it directly rather than
    # a log string that can race a slow lifecycle transition.  Localization must
    # also have published its TF for the pose chain to be usable.
    if grep -q "publishing TF map -> odom" "${logfile}" 2>/dev/null \
       && ros2 action list 2>/dev/null | grep -q "^/navigate_to_pose$"; then
      return 0
    fi
    sleep 3
  done
  return 1
}

set +u
source /opt/ros/humble/setup.bash
source "${ws}/install_lio/local_setup.bash"
source "${root}/install_icp_v9/local_setup.bash"
source "${root}/install_mapping/local_setup.bash"
source "${ws}/install_v2/local_setup.bash"
if [ -f "${ws}/install_v9_nav2/setup.bash" ]; then source "${ws}/install_v9_nav2/setup.bash"; fi
set -u
export PYTHONPATH="${ws}/src/openflex_thesis/openflex_thesis_mujoco:${ws}/src/openflex_thesis/openflex_thesis_control:${ws}/src/openflex_thesis/openflex_roboos_bridge:${root}/scripts:${PYTHONPATH:-}"

export OPENFLEX_SIM_SCENE_MODEL="${scene}"
export OPENFLEX_V9_EXPERIMENT_CONFIG="${runtime}"
export OPENFLEX_V9_SIM_INITIAL_BASE_X="${base_x}"
export OPENFLEX_V9_SIM_INITIAL_BASE_Y="${base_y}"
export OPENFLEX_V9_SIM_INITIAL_BASE_YAW="${base_yaw}"
export OPENFLEX_V9_INITIAL_POSE_X="${base_x}"
export OPENFLEX_V9_INITIAL_POSE_Y="${base_y}"
export OPENFLEX_V9_INITIAL_POSE_YAW="${base_yaw}"

echo "=== [E2E] launching v9 Nav2 stack at home (${base_x}, ${base_y}, ${base_yaw}) ==="
nav2_ready=0
for nav2_attempt in 1 2 3; do
  echo "=== [E2E] v9 Nav2 stack attempt ${nav2_attempt} ==="
  setsid "${root}/scripts/run_openflex_v9_nav2.sh" > "${outdir}/nav2_stack.log" 2>&1 &
  launcher=$!
  if wait_nav2_ready "${outdir}/nav2_stack.log"; then
    nav2_ready=1
    break
  fi
  echo "[E2E] nav2 stack attempt ${nav2_attempt} not ready; restarting" >&2
  kill -TERM -"${launcher}" 2>/dev/null || true
  sleep 5
  cleanup_stack
  trap cleanup_stack EXIT INT TERM
done
if [ "${nav2_ready}" != "1" ]; then
  echo "[E2E] nav2 stack did not become ready" >&2
  exit 1
fi

echo "=== [E2E] launching move_group for the frozen Stage-6/7 arm skills ==="
ros2 launch openflex_thesis_mujoco mujoco_moveit.launch.py \
  > "${outdir}/moveit.log" 2>&1 &
moveit_pid=$!
ready=0
for _ in $(seq 1 90); do
  if ros2 service list 2>/dev/null | grep -q "^/apply_planning_scene$" \
     && ros2 service list 2>/dev/null | grep -q "^/compute_ik$"; then
    ready=1; break
  fi
  sleep 2
done
if [ "${ready}" != "1" ]; then
  echo "[E2E] MoveIt services did not become ready" >&2
  exit 1
fi

echo "=== [E2E] launching deterministic baseline on /navigate_to_pose_baseline ==="
python3 -c 'from openflex_thesis_mujoco.sim_navigation_node import main; main()' \
  --ros-args -p use_sim_time:=true -p action_name:=/navigate_to_pose_baseline \
  -p max_linear_mps:=0.20 -p max_angular_rps:=0.35 \
  -p position_tolerance_m:=0.002 -p yaw_tolerance_rad:=0.003 \
  > "${outdir}/baseline_nav.log" 2>&1 &
baseline_pid=$!
wait_action "/navigate_to_pose_baseline" \
  || { echo "[E2E] /navigate_to_pose_baseline not ready" >&2; exit 1; }
wait_action "/navigate_to_pose" \
  || { echo "[E2E] /navigate_to_pose (Nav2) not ready" >&2; exit 1; }
sleep 5

echo "=== [E2E] running D2 end-to-end integration probe ==="
python3 "${root}/scripts/probe_openflex_navstandoff_e2e.py" \
  --shelf-scene "${shelf}" \
  --scene-model "${scene}" \
  --scene-config "${bridge_params}" \
  --color red \
  --obstacle-margin "${OPENFLEX_D2_OBSTACLE_MARGIN:-0.006}" \
  --feasibility-dir "${feasibility}" \
  --d1b-max-steps "${OPENFLEX_D2_D1B_MAX_STEPS:-2}" \
  --d1b-search-xy-m "${OPENFLEX_D2_D1B_SEARCH_XY:-0.05}" \
  --d1b-search-yaw-deg "${OPENFLEX_D2_D1B_SEARCH_YAW_DEG:-2.0}" \
  --d2-corridor-row-y "${OPENFLEX_D2_CORRIDOR_Y:-2.70}" \
  --d2-max-final-leg-m "${OPENFLEX_D2_MAX_FINAL_LEG_M:-0.75}" \
  --d2-p3-budget-m "${OPENFLEX_D2_P3_BUDGET_M:-0.15}" \
  --output "${outdir}" --execute > "${outdir}/probe.log" 2>&1 || echo "probe exit $?"

kill -TERM "${baseline_pid}" 2>/dev/null || true
kill -TERM -"${launcher}" 2>/dev/null || true
cleanup_stack

echo "=== result ==="
python3 - "${outdir}/result.json" <<'PY' 2>/dev/null || head -c 1500 "${outdir}/result.json" 2>/dev/null || true
import json, sys
d = json.load(open(sys.argv[1]))
nav = d.get('d2_nav') or {}
closed = d.get('closed_loop') or {}
print({'end_to_end_success': d.get('end_to_end_success'),
       'fail_closed': d.get('fail_closed'),
       'failure_reasons': d.get('failure_reasons'),
       'nav2_reached': nav.get('nav2_reached'),
       'nav2_call_count': nav.get('nav2_call_count'),
       'baseline_call_count': nav.get('baseline_call_count'),
       'carry_success': (closed.get('carry') or {}).get('carry_success'),
       'deliver_success': closed.get('deliver_success'),
       'physical_verification': d.get('physical_verification')})
PY
echo "=== done: ${outdir} ==="
