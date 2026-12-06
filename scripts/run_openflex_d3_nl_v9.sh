#!/usr/bin/env bash
# Stage 8.6 D3: natural language -> skill layer -> v9 pure-vision backend.
#
# One run:
#   1. (optional) ROS-free D3 contract tests;
#   2. RoboBrain2.5 GGUF (llama-server) decomposes the Chinese instruction into
#      exactly one registered skill call -- decomposition only, no poses/velocities/
#      object_id -- validated by the D3 contract; the model is then stopped so it
#      never shares the GPU with MuJoCo;
#   3. the frozen v9 truth-map stack (ground-truth ``map`` TF, one MoveIt
#      ``move_group``, the ``velocity_arbiter`` and the deterministic
#      ``sim_navigation`` baseline) is launched;
#   4. ``scripts/probe_openflex_d3_search_and_pick.py`` runs the v9 known-map
#      ActiveSearch over route-reachable stands -> pure-vision TargetObservation
#      -> Stage-6 online visual grasp -> Stage-7 carry -> D1 placement, and writes
#      the composite ``search_and_pick`` result.
#
# Frozen scene/config/probes are never edited; everything stays
# ``physical_verification=false``.  Failures are named and stay in the denominator.
#
# usage: run_openflex_d3_nl_v9.sh [outdir] [plan|execute]
#        OPENFLEX_RUN_OFFLINE_TESTS=1 run_openflex_d3_nl_v9.sh ...
#        OPENFLEX_D3_SKIP_MODEL=1 run_openflex_d3_nl_v9.sh ...   # offline NL? no; records blocker
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/stage8_6_reliability/d3_nl_v9/$(date +%Y%m%d_%H%M%S)}"
mode="${2:-plan}"
mkdir -p "${outdir}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export OPENFLEX_ROOT="${root}"
export OPENFLEX_WORKSPACE="${ws}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export PYTHONUNBUFFERED=1

task="${OPENFLEX_D3_TASK:-请把货架上的红色商品取下来，送到交付台并放稳。}"

sha256sum \
  "${root}/scripts/probe_openflex_d3_search_and_pick.py" \
  "${root}/scripts/openflex_d3_nl_dispatch.py" \
  "${root}/scripts/run_openflex_d3_nl_v9.sh" \
  "${root}/openflex_ws/src/openflex_thesis/openflex_roboos_bridge/openflex_roboos_bridge/search_and_pick_result.py" \
  > "${outdir}/source_sha256.txt"

if [ "${OPENFLEX_RUN_OFFLINE_TESTS:-0}" = "1" ]; then
  echo "=== ROS-free D3 contract tests ==="
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
    "${root}/scripts/tests/test_openflex_d3_contract.py" \
    | tee "${outdir}/offline_tests.log"
fi

# --- 1. RoboBrain2.5 decomposition -----------------------------------------
nl_failure=""
if [ "${OPENFLEX_D3_SKIP_MODEL:-0}" = "1" ]; then
  nl_failure="model_skipped_by_operator"
else
  echo "=== launching RoboBrain2.5 GGUF (llama-server :4567) ==="
  bash "${root}/scripts/run_robobrain25_gguf.sh" > "${outdir}/llama_server.log" 2>&1 &
  llm_pid="$!"
  ready=0
  for _ in $(seq 1 120); do
    if curl -sf --max-time 3 "http://127.0.0.1:4567/v1/models" > /dev/null 2>&1; then ready=1; break; fi
    if ! kill -0 "${llm_pid}" 2>/dev/null; then break; fi
    sleep 2
  done
  if [ "${ready}" != "1" ]; then
    nl_failure="llama_server_unavailable"
  else
    echo "=== RoboBrain2.5 NL decomposition (task: ${task}) ==="
    python3 "${root}/scripts/openflex_d3_nl_dispatch.py" \
      --task "${task}" --output "${outdir}/nl_result.json" \
      || nl_failure="nl_decomposition_rejected"
  fi
  echo "=== stopping llama-server to free the GPU for MuJoCo ==="
  kill "${llm_pid}" 2>/dev/null || true
  wait "${llm_pid}" 2>/dev/null || true
  pkill -f "llama-server" 2>/dev/null || true
  sleep 3
fi

query="${OPENFLEX_D3_QUERY:-红色的商品}"
color="${OPENFLEX_D3_COLOR:-red}"
if [ -f "${outdir}/nl_result.json" ]; then
  read -r query color < <(python3 - "$outdir/nl_result.json" <<'PY'
import json, sys
try:
    d = json.load(open(sys.argv[1]))
except Exception:
    print('红色的商品 red'); raise SystemExit
call = d.get('skill_call') or {}
args = call.get('arguments') or {}
if call.get('name') == 'search_and_pick' and d.get('validated'):
    print(args.get('query') or '红色的商品', args.get('color') or 'red')
else:
    print('红色的商品 red')
PY
)
fi
echo "=== decomposed skill call: search_and_pick(query=${query}, color=${color}) ==="

if [ -n "${nl_failure}" ]; then
  python3 - "$outdir" "$nl_failure" <<'PY'
import json, sys
outdir, failure = sys.argv[1], sys.argv[2]
record = {'scope': 'd3_nl_v9_pure_vision_search_and_pick_NOT_PHYSICAL',
          'physical_verification': False, 'nl_outcome': failure,
          'end_to_end_success': False, 'happy_path': False,
          'failure_reasons': [f'nl:{failure}'],
          'note': 'NL decomposition is a prerequisite; no motion is commanded without it.'}
open(outdir + '/nl_blocker.json', 'w').write(json.dumps(record, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(record, ensure_ascii=False))
PY
  echo "=== NL prerequisite failed (${nl_failure}); recorded as named blocker ==="
  # The NL decomposition is the D3 prerequisite: without a validated
  # search_and_pick(query,color) there is no "NL drives v9" happy path to claim.
  # Fail closed here and keep the row named.  Set OPENFLEX_D3_FORCE_CHAIN=1 to run
  # the v9 chain only for debugging (recorded as a non-NL bypass).
  if [ "${OPENFLEX_D3_FORCE_CHAIN:-0}" != "1" ]; then
    echo "=== stopping: no validated NL skill call; nothing executed ==="
    exit 2
  fi
  echo "=== OPENFLEX_D3_FORCE_CHAIN=1: running the v9 chain without NL (debug-only; NOT a happy path) ==="
fi

# --- 2. v9 truth-map stack + D3 probe --------------------------------------
set +u
source /opt/ros/humble/setup.bash
source "${ws}/install_v2/local_setup.bash"
set -u

scene_dir="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9"
scene="${scene_dir}/scene.xml"
runtime="${scene_dir}/runtime.yaml"
shelf="${scene_dir}/shelf_scene.yaml"
control="${ws}/src/openflex_thesis/openflex_thesis_control/config/control.yaml"

bridge_params="${outdir}/bridge_params.yaml"
python3 "${root}/scripts/stage7_bridge_params.py" \
  --frozen-config "${runtime}" --output "${bridge_params}" \
  > "${outdir}/bridge_params.log" 2>&1
cat "${outdir}/bridge_params.log"

base_x="${OPENFLEX_PROBE_BASE_X:-0.0}"
base_y="${OPENFLEX_PROBE_BASE_Y:-3.6}"
base_yaw="${OPENFLEX_PROBE_BASE_YAW:--1.5707963267948966}"

extra=()
if [ "${mode}" = "execute" ]; then extra+=(--execute); fi
obstacle_margin="${OPENFLEX_PROBE_OBSTACLE_MARGIN:-0.006}"
grasp_point="${OPENFLEX_PROBE_GRASP_POINT:-support_top_mid}"
lift_height="${OPENFLEX_PROBE_RETREAT_LIFT_HEIGHT:-0.18}"
feasibility_dir="${OPENFLEX_PROBE_FEASIBILITY_DIR:-${root}/artifacts/stage8_5_success_rate/base_pose_feasibility/full_20261204_105201}"
d1b_args=(--feasibility-dir "${feasibility_dir}" --d1b-max-steps 2 --docking-timeout 60.0 --d1b-search-xy-m 0.05 --d1b-search-yaw-deg 2.0)
d1c_args=(--release-drop-clearance 0.002 --d1c-min-edge-margin 0.020)
d1e_args=(--d1e-max-candidates 4)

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

echo "=== launching velocity_arbiter + sim_navigation baseline ==="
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
if [ "${ready}" != "1" ]; then echo "MoveIt/arbiter services did not become ready" >&2; exit 1; fi
nav_ready=0
for _ in $(seq 1 30); do
  if ros2 action list 2>/dev/null | grep -q "^/navigate_to_pose$"; then nav_ready=1; break; fi
  sleep 1
done
if [ "${nav_ready}" != "1" ]; then echo "sim_navigation action did not become ready" >&2; exit 1; fi
sleep 5

echo "=== running D3 search_and_pick probe (mode=${mode}) ==="
python3 "${root}/scripts/probe_openflex_d3_search_and_pick.py" \
  --shelf-scene "${shelf}" \
  --scene-model "${scene}" \
  --scene-config "${bridge_params}" \
  --query "${query}" \
  --color "${color}" \
  --obstacle-margin "${obstacle_margin}" \
  --grasp-point "${grasp_point}" \
  --retreat-lift-height "${lift_height}" \
  "${d1b_args[@]}" "${d1c_args[@]}" "${d1e_args[@]}" \
  --output "${outdir}" "${extra[@]}" || echo "probe exit $?"

echo "=== summary ==="
python3 - "$outdir/result.json" <<'PY' 2>/dev/null || head -c 1500 "${outdir}/result.json" 2>/dev/null || true
import json, sys
d = json.load(open(sys.argv[1]))
sp = d.get('search_and_pick') or {}
search = sp.get('search') or {}
d3 = d.get('d3') or {}
print(json.dumps({
    'end_to_end_success': d.get('end_to_end_success'),
    'fail_closed': d.get('fail_closed'),
    'search_outcome': search.get('outcome'),
    'attachment_verified': search.get('attachment_verified'),
    'grasp_verified': (search.get('grasp') or {}).get('grasp_verified'),
    'transport_safe': (search.get('grasp') or {}).get('transport_safe'),
    'viewpoints_observed': search.get('viewpoints_observed'),
    'viewpoints_total': search.get('viewpoints_total'),
    'failure_reasons': d.get('failure_reasons'),
    'search_and_pick_failure_reasons': sp.get('failure_reasons'),
}, ensure_ascii=False))
PY
echo
echo "=== done: ${outdir} ==="
