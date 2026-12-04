#!/usr/bin/env bash
# P2: same-denominator A/B of the deterministic nav baseline vs the v9 Nav2 chain.
#
# Each arm runs the same P1 probe, same task, same P0 plan and same start pose,
# N times.  Every attempt is a fresh stack launch, so a failed attempt stays in
# the denominator instead of being retried away.
#
# usage:
#   run_mobile_cerebellum_p2_ab.sh <p0-feasibility-dir> [pickup|delivery] [outdir] [repeats]
set -uo pipefail

root="/home/wgb/openflex_shop"
feasibility="${1:?P0 feasibility run directory required}"
task="${2:-delivery}"
outdir="${3:-${root}/artifacts/stage8_5_success_rate/p2_nav2_ab/$(date +%Y%m%d_%H%M%S)_${task}}"
repeats="${4:-3}"
mkdir -p "${outdir}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export OPENFLEX_ROOT="${root}"
export OPENFLEX_WORKSPACE="${root}/openflex_ws"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export PYTHONUNBUFFERED=1

scene_dir="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9"
export OPENFLEX_SIM_SCENE_MODEL="${scene_dir}/scene.xml"
export OPENFLEX_V9_EXPERIMENT_CONFIG="${scene_dir}/runtime.yaml"
export OPENFLEX_V9_SIM_INITIAL_BASE_X=0.0
export OPENFLEX_V9_SIM_INITIAL_BASE_Y=3.6
export OPENFLEX_V9_SIM_INITIAL_BASE_YAW=-1.5707963267948966
export OPENFLEX_V9_INITIAL_POSE_X=0.0
export OPENFLEX_V9_INITIAL_POSE_Y=3.6
export OPENFLEX_V9_INITIAL_POSE_YAW=-1.5707963267948966

# The probe imports openflex_thesis_msgs (ControlMode) so it can subscribe to
# /thesis/control_mode and drive the mode handshake.  Without the workspace on
# PYTHONPATH that import silently degrades to ControlMode=None, the probe never
# subscribes, and the run looks like a spurious "control_mode missing" failure.
# Source the same environment the P1 runner uses so both arms are comparable.
set +u
source /opt/ros/humble/setup.bash
source "${root}/openflex_ws/install_v2/local_setup.bash"
set -u
export PYTHONPATH="${root}/openflex_ws/src/openflex_thesis/openflex_thesis_mujoco:${root}/openflex_ws/src/openflex_thesis/openflex_thesis_control:${root}/openflex_ws/src/openflex_thesis/openflex_roboos_bridge:${root}/scripts:${PYTHONPATH:-}"

cleanup_nav2() {
  pkill -INT -f v9_nav2.launch.py 2>/dev/null || true
  sleep 2
  pkill -TERM -f v9_nav2.launch.py 2>/dev/null || true
  pkill -f "openflex_thesis_mujoco/mujoco_bridge" 2>/dev/null || true
  pkill -f icp_registration 2>/dev/null || true
  pkill -f lio_node 2>/dev/null || true
  pkill -f controller_server 2>/dev/null || true
  pkill -f planner_server 2>/dev/null || true
  pkill -f bt_navigator 2>/dev/null || true
  pkill -f behavior_server 2>/dev/null || true
  pkill -f velocity_smoother 2>/dev/null || true
  pkill -f velocity_arbiter 2>/dev/null || true
  pkill -f tf2_echo 2>/dev/null || true
  # Wait for the processes to actually disappear: leaving a half-alive stack
  # behind makes the next attempt's ICP/localization fail for reasons unrelated
  # to Nav2 itself.
  for _ in $(seq 1 20); do
    if ! pgrep -f 'v9_nav2.launch.py|controller_server|planner_server|bt_navigator|mujoco_bridge|icp_registration|lio_node|velocity_arbiter' >/dev/null 2>&1; then
      break
    fi
    sleep 1
  done
  sleep 2
}

# /navigate_to_pose appears as soon as bt_navigator is *configured*, which is
# well before the lifecycle managers finish activating the servers and before
# map -> base_link exists.  A probe launched then fails with a spurious
# "navigation_server_unavailable"/missing-TF, so wait for both lifecycle managers
# to log activation and for ICP to publish map -> odom.  We read the stack log
# rather than probing TF with tf2_echo: the latter uses the wall clock and races
# the sim-time transform, so it reports "no TF" even when the transform exists.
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

preflight_cleanup() {
  pkill -INT -f "mujoco_moveit.launch.py" 2>/dev/null || true
  pkill -INT -f "mujoco_core.launch.py" 2>/dev/null || true
  sleep 1
  pkill -f sim_navigation_node 2>/dev/null || true
  pkill -f velocity_arbiter 2>/dev/null || true
  pkill -f "openflex_thesis_mujoco/mujoco_bridge" 2>/dev/null || true
  sleep 2
}

echo "=== baseline arm (${repeats} attempts) ==="
for index in $(seq 1 "${repeats}"); do
  attempt_dir="${outdir}/baseline/run_${index}"
  echo "--- baseline run ${index} ---"
  preflight_cleanup
  "${root}/scripts/run_mobile_cerebellum_p1.sh" \
    "${feasibility}" "${task}" "${attempt_dir}" --via-row-y 2.70 \
    > "${outdir}/baseline_run_${index}.log" 2>&1
  echo "baseline run ${index} exit=$?"
  preflight_cleanup
done

echo "=== nav2 arm (${repeats} attempts) ==="
for index in $(seq 1 "${repeats}"); do
  attempt_dir="${outdir}/nav2/run_${index}"
  mkdir -p "${attempt_dir}"
  echo "--- nav2 run ${index} ---"
  preflight_cleanup
  cleanup_nav2
  setsid "${root}/scripts/run_openflex_v9_nav2.sh" \
    > "${attempt_dir}/nav2_stack.log" 2>&1 &
  launcher=$!
  if ! wait_nav2_ready "${attempt_dir}/nav2_stack.log"; then
    echo "nav2 stack did not reach active lifecycle / map TF" | tee "${attempt_dir}/result.json"
    kill -TERM -"${launcher}" 2>/dev/null || true
    cleanup_nav2
    continue
  fi
  # A short settle after activation lets costmaps take their first updates and
  # DDS finish discovery before the probe's 5 s action-server wait.
  sleep 5
  python3 "${root}/scripts/probe_mobile_cerebellum_p1.py" \
    --task "${task}" \
    --feasibility-dir "${feasibility}" \
    --output "${attempt_dir}" \
    --execute --via-row-y 2.70 \
    > "${attempt_dir}/probe.log" 2>&1
  echo "nav2 run ${index} probe exit=$?"
  kill -TERM -"${launcher}" 2>/dev/null || kill -TERM "${launcher}" 2>/dev/null || true
  cleanup_nav2
done

echo "=== evidence ==="
echo "outdir: ${outdir}"
find "${outdir}" -name result.json | sort
