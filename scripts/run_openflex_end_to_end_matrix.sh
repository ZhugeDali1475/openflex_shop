#!/usr/bin/env bash
# Stage 8 failure-injection matrix runner.
#
# Launches the same frozen v9 MuJoCo truth-map stack + deterministic navigation
# baseline as the Stage-8 happy-path runner, then runs one matrix cell via
# scripts/probe_openflex_end_to_end_matrix.py.
#
# usage:
#   run_openflex_end_to_end_matrix.sh <outdir> <plan|execute> <injection.json> [scene_dir]
# scene_dir defaults to the frozen v9 scene; pass a derived scene directory for
# the random-slot / unreachable-grasp cells.
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:?usage: <outdir> <plan|execute> <injection.json> [scene_dir]}"
mode="${2:-execute}"
injection="${3:?missing injection.json}"
scene_dir="${4:-${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9}"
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

scene="${scene_dir}/scene.xml"
runtime="${scene_dir}/runtime.yaml"
shelf="${scene_dir}/shelf_scene.yaml"
control="${ws}/src/openflex_thesis/openflex_thesis_control/config/control.yaml"

# Reuse the Stage-7 left-arm tuck overlay on the (possibly derived) frozen
# runtime config; the frozen assets are never edited.  For a derived scene the
# planner's nominal object pose must match the derived MJCF, so pass the exact
# derived position from derivation.json (recorded by the derivation CLI).
bridge_params="${outdir}/bridge_params.yaml"
nominal_args=()
pickup_pose_args=()
if [ -f "${scene_dir}/derivation.json" ]; then
  nominal_line="$(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print(" ".join(repr(float(v)) for v in d["new_position_world_m"]))' "${scene_dir}/derivation.json")"
  read -r ox oy oz <<< "${nominal_line}"
  nominal_args=(--object-nominal-pose "${ox}" "${oy}" "${oz}")
  echo "derived scene: object_nominal_pose=${ox},${oy},${oz}"
fi
pickup_y="$(python3 -c 'import json,sys; v=json.load(open(sys.argv[1])).get("pickup_y"); print("" if v is None else repr(float(v)))' "${injection}")"
if [ -n "${pickup_y}" ]; then
  pickup_pose_args=(--pickup-pose 0.25 "${pickup_y}" 0.0)
  echo "derived observation viewpoint: pickup_y=${pickup_y}"
fi
# The deterministic baseline's own action timeout is the only thing that bounds
# an injected unreachable goal; every other cell keeps the frozen 60 s default.
nav_timeout="$(python3 -c 'import json,sys; v=json.load(open(sys.argv[1])).get("nav_timeout_sec"); print(60.0 if v is None else float(v))' "${injection}")"
echo "navigation action timeout: ${nav_timeout}s"
python3 "${root}/scripts/stage7_bridge_params.py" \
  --frozen-config "${runtime}" --output "${bridge_params}" \
  "${nominal_args[@]}" "${pickup_pose_args[@]}" \
  > "${outdir}/bridge_params.log" 2>&1
cat "${outdir}/bridge_params.log"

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

echo "=== launching v9 MuJoCo bridge from ${scene_dir} at home (${base_x}, ${base_y}, ${base_yaw}) ==="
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

echo "=== launching move_group ==="
ros2 launch openflex_thesis_mujoco mujoco_moveit.launch.py \
  > "${outdir}/moveit.log" 2>&1 &

echo "=== launching velocity_arbiter + sim_navigation baseline ==="
python3 -c 'from openflex_thesis_control.velocity_arbiter_node import main; main()' \
  --ros-args --params-file "${control}" \
  -p require_physical_affordance:=false -p use_sim_time:=true \
  > "${outdir}/arbiter.log" 2>&1 &
python3 -c 'from openflex_thesis_mujoco.sim_navigation_node import main; main()' \
  --ros-args -p use_sim_time:=true -p max_linear_mps:=0.20 -p max_angular_rps:=0.35 \
  -p position_tolerance_m:=0.002 -p yaw_tolerance_rad:=0.003 \
  -p timeout_sec:="${nav_timeout}" \
  > "${outdir}/nav.log" 2>&1 &
sleep 2
if ! pgrep -f "sim_navigation_node" >/dev/null; then
  echo "sim_navigation baseline died during launch; see ${outdir}/nav.log" >&2
  tail -30 "${outdir}/nav.log" >&2
  exit 1
fi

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

echo "=== running matrix probe (mode=${mode}, injection=$(basename "${injection}")) ==="
python3 "${root}/scripts/probe_openflex_end_to_end_matrix.py" \
  --shelf-scene "${shelf}" \
  --scene-model "${scene}" \
  --scene-config "${bridge_params}" \
  --color "$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1])).get("color","red"))' "${injection}")" \
  --obstacle-margin "${obstacle_margin}" \
  --grasp-point "${grasp_point}" \
  --injection-json "${injection}" \
  --output "${outdir}" ${pickup_y:+--pickup-y "${pickup_y}"} "${extra[@]}" || echo "probe exit $?"

echo "=== result ==="
python3 - "$outdir/result.json" <<'PY' 2>/dev/null || head -c 1000 "${outdir}/result.json" 2>/dev/null || true
import json, sys
d = json.load(open(sys.argv[1]))
m = d.get('matrix') or {}
print({'category': m.get('category'),
       'observed_reason': m.get('observed_reason'),
       'expected_reasons': m.get('expected_reasons'),
       'attribution_ok': m.get('attribution_ok'),
       'end_to_end_success': d.get('end_to_end_success'),
       'fail_closed': d.get('fail_closed'),
       'failure_reasons': d.get('failure_reasons')})
PY
echo
echo "=== done: ${outdir} ==="