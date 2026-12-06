#!/usr/bin/env bash
# Stage 8.6 D2: run one arm (A = deterministic baseline, C = v9 Nav2 standoff)
# of the navigation-segment A/B in a fresh stack, so a failed attempt stays in
# the denominator instead of being retried away.
#
# Frozen scene/config/probes are never edited.
#
# usage: run_openflex_nav_standoff.sh <A|C> <p0-feasibility-dir> <outdir>
set -uo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
condition="${1:?condition A|C required}"
feasibility="${2:?P0 feasibility run directory required}"
outdir="${3:-${root}/artifacts/stage8_6_reliability/d2_nav_standoff/$(date +%Y%m%d_%H%M%S)_${condition}}"
case "${condition}" in
  A|C) ;;
  *) echo "condition must be A or C" >&2; exit 2 ;;
esac
mkdir -p "${outdir}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export OPENFLEX_ROOT="${root}"
export OPENFLEX_WORKSPACE="${ws}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export PYTHONUNBUFFERED=1

sha256sum \
  "${root}/scripts/openflex_nav_standoff.py" \
  "${root}/scripts/probe_openflex_nav_standoff.py" \
  "${root}/scripts/mobile_cerebellum.py" \
  "${root}/scripts/mobile_cerebellum_ros.py" \
  "${root}/scripts/openflex_reliability_docking.py" \
  "${root}/scripts/openflex_reliability_candidates.py" \
  "${root}/scripts/run_openflex_nav_standoff.sh" \
  > "${outdir}/source_sha256.txt"

scene_dir="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9"
scene="${scene_dir}/scene.xml"
runtime="${scene_dir}/runtime.yaml"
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
  # Force-kill any launch parent or child that ignored SIGINT, so a fresh arm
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
  for _ in $(seq 1 30); do
    if ros2 action list 2>/dev/null | grep -q "^${action}$"; then return 0; fi
    sleep 1
  done
  return 1
}

wait_nav2_ready() {
  local logfile="$1"
  local deadline=$((SECONDS + 180))
  while [ "${SECONDS}" -lt "${deadline}" ]; do
    local active
    active=$(grep -c "Managed nodes are active" "${logfile}" 2>/dev/null || true)
    if [ "${active:-0}" -ge 2 ] \
       && grep -q "publishing TF map -> odom" "${logfile}" 2>/dev/null; then
      return 0
    fi
    sleep 2
  done
  return 1
}

probe_args=()
probe_args+=(--condition "${condition}")
probe_args+=(--feasibility-dir "${feasibility}")
probe_args+=(--output "${outdir}")
probe_args+=(--corridor-row-y "${OPENFLEX_D2_CORRIDOR_Y:-2.70}")
probe_args+=(--max-final-leg-m "${OPENFLEX_D2_MAX_FINAL_LEG_M:-0.75}")
probe_args+=(--p3-budget-m "${OPENFLEX_D2_P3_BUDGET_M:-0.15}")
probe_args+=(--execute)

if [ "${condition}" = "A" ]; then
  set +u
  source /opt/ros/humble/setup.bash
  source "${ws}/install_v2/local_setup.bash"
  set -u
  export PYTHONPATH="${ws}/src/openflex_thesis/openflex_thesis_mujoco:${ws}/src/openflex_thesis/openflex_thesis_control:${ws}/src/openflex_thesis/openflex_roboos_bridge:${root}/scripts:${PYTHONPATH:-}"

  echo "=== [A] launching v9 MuJoCo bridge (ground-truth TF) at home ==="
  ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
    scene_model_path:="${scene}" \
    experiment_config:="${bridge_params}" \
    initial_base_x:="${base_x}" initial_base_y:="${base_y}" \
    initial_base_yaw:="${base_yaw}" \
    enable_viewer:=false publish_rgbd:=false publish_lidar:=false \
    publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
    start_lio_odom_tf_bridge:=false > "${outdir}/mujoco.log" 2>&1 &
  sleep 12

  echo "=== [A] launching velocity_arbiter + deterministic baseline ==="
  python3 -c 'from openflex_thesis_control.velocity_arbiter_node import main; main()' \
    --ros-args --params-file "${ws}/src/openflex_thesis/openflex_thesis_control/config/control.yaml" \
    -p require_physical_affordance:=false -p use_sim_time:=true \
    > "${outdir}/arbiter.log" 2>&1 &
  # Condition A mirrors the D1 frozen deterministic baseline exactly, but serves
  # the same baseline action name condition C uses, so the two arms share one
  # probe contract: ``/navigate_to_pose_baseline`` is always the deterministic
  # baseline and ``/navigate_to_pose`` is always Nav2 (unused in condition A).
  python3 -c 'from openflex_thesis_mujoco.sim_navigation_node import main; main()' \
    --ros-args -p use_sim_time:=true -p action_name:=/navigate_to_pose_baseline \
    -p max_linear_mps:=0.20 -p max_angular_rps:=0.35 \
    -p position_tolerance_m:=0.002 -p yaw_tolerance_rad:=0.003 \
    > "${outdir}/nav.log" 2>&1 &

  ready=0
  for _ in $(seq 1 60); do
    if ros2 service list 2>/dev/null | grep -q "^/thesis/set_control_mode$" \
       && ros2 topic list 2>/dev/null | grep -q "^/swerve_drive_controller/odom$"; then
      ready=1; break
    fi
    sleep 2
  done
  if [ "${ready}" != "1" ]; then
    echo "[A] arbiter/odom did not become ready" >&2; exit 1
  fi
  wait_action "/navigate_to_pose_baseline" \
    || { echo "[A] /navigate_to_pose_baseline not ready" >&2; exit 1; }
  sleep 4

  echo "=== [A] running D2 probe (condition A) ==="
  python3 "${root}/scripts/probe_openflex_nav_standoff.py" "${probe_args[@]}" \
    > "${outdir}/probe.log" 2>&1 || echo "probe exit $?"
else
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

  echo "=== [C] launching v9 Nav2 stack at home ==="
  setsid "${root}/scripts/run_openflex_v9_nav2.sh" > "${outdir}/nav2_stack.log" 2>&1 &
  launcher=$!
  if ! wait_nav2_ready "${outdir}/nav2_stack.log"; then
    echo "[C] nav2 stack did not become ready" >&2
    kill -TERM -"${launcher}" 2>/dev/null || true
    exit 1
  fi

  echo "=== [C] launching deterministic baseline on /navigate_to_pose_baseline ==="
  # The bounded final leg and the P3 nudges must land within the P0 window; the
  # Stage-8.6 recon showed the default 0.008 m stop tolerance under-shoots each
  # leg by ~7 mm, so both navigators use the same tight landing tolerance D1 used.
  python3 -c 'from openflex_thesis_mujoco.sim_navigation_node import main; main()' \
    --ros-args -p use_sim_time:=true -p action_name:=/navigate_to_pose_baseline \
    -p max_linear_mps:=0.20 -p max_angular_rps:=0.35 \
    -p position_tolerance_m:=0.002 -p yaw_tolerance_rad:=0.003 \
    > "${outdir}/baseline_nav.log" 2>&1 &

  wait_action "/navigate_to_pose_baseline" \
    || { echo "[C] /navigate_to_pose_baseline not ready" >&2; exit 1; }
  sleep 4

  echo "=== [C] running D2 probe (condition C) ==="
  python3 "${root}/scripts/probe_openflex_nav_standoff.py" "${probe_args[@]}" \
    > "${outdir}/probe.log" 2>&1 || echo "probe exit $?"
  kill -TERM -"${launcher}" 2>/dev/null || true
fi

echo "=== result ==="
python3 - "${outdir}/result.json" <<'PY' 2>/dev/null || head -c 1200 "${outdir}/result.json" 2>/dev/null || true
import json, sys
d = json.load(open(sys.argv[1]))
print({k: d.get(k) for k in (
    'condition', 'fail_closed', 'failure_reasons', 'standoff_outcome',
    'final_leg_outcome', 'close_outcome', 'inside_window', 'acceptance',
    'downstream_ik_feasible', 'path_length_m', 'elapsed_sec', 'safety_stop')})
PY
echo "=== done: ${outdir} ==="
