#!/usr/bin/env bash
# Stage 8.6 D1: end-to-end closed loop with D1-a vertical-extraction retreat and
# D1-b P0-cell station docking.
#
# This is the Stage-8 happy-path stack unchanged (frozen v9 MuJoCo truth-map
# stack, ground-truth ``map`` TF, one MoveIt ``move_group``, the
# ``velocity_arbiter`` and the deterministic ``sim_navigation`` baseline).  The
# behavioural changes live only in the probe subclass
# ``scripts/probe_openflex_reliability.py``:
#   * D1-a: after ``PlaceStatus.verified`` raise ``lift_joint`` >= payload
#     height + 2 cm, then retrace the audited place plan with the same lift
#     offset on every waypoint.
#   * D1-b: navigate to the nearest contact-free feasible P0 delivery cell
#     (``select_docking_target`` off ``load_task_base_plan(feasibility_dir,
#     'delivery')``) and verify the measured arrival against the P0 IK/collision
#     oracle (<=2 bounded nudges).
#
# Frozen scene/config/probes are never edited.
#
# usage: run_openflex_reliability.sh [outdir] [plan|execute]
#        OPENFLEX_RUN_OFFLINE_TESTS=1 run_openflex_reliability.sh ...  # run
#        the ROS-free D1-a unit tests before launching the simulator
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/stage8_6_reliability/d1_place_release/$(date +%Y%m%d_%H%M%S)}"
mode="${2:-plan}"
mkdir -p "${outdir}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export OPENFLEX_ROOT="${root}"
export OPENFLEX_WORKSPACE="${ws}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export PYTHONUNBUFFERED=1

# Record the exact sources used for this denominator row.
sha256sum \
  "${root}/scripts/probe_openflex_reliability.py" \
  "${root}/scripts/openflex_reliability_geometry.py" \
  "${root}/scripts/openflex_reliability_docking.py" \
  "${root}/scripts/openflex_reliability_release.py" \
  "${root}/scripts/openflex_derived_place_probe.py" \
  "${root}/scripts/openflex_reliability_candidates.py" \
  "${root}/scripts/probe_openflex_release_place.py" \
  "${root}/scripts/run_openflex_reliability.sh" \
  > "${outdir}/source_sha256.txt"

if [ "${OPENFLEX_RUN_OFFLINE_TESTS:-0}" = "1" ]; then
  echo "=== ROS-free D1 offline tests ==="
  PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
    "${root}/scripts/tests/test_openflex_reliability_retreat.py" \
    "${root}/scripts/tests/test_openflex_reliability_docking.py" \
    "${root}/scripts/tests/test_openflex_reliability_release.py" \
    "${root}/scripts/tests/test_openflex_reliability_candidates.py" \
    | tee "${outdir}/offline_tests.log"
fi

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
lift_height="${OPENFLEX_PROBE_RETREAT_LIFT_HEIGHT:-0.18}"
feasibility_dir="${OPENFLEX_PROBE_FEASIBILITY_DIR:-${root}/artifacts/stage8_5_success_rate/base_pose_feasibility/full_20261204_105201}"
d1b_args=()
if [ "${OPENFLEX_PROBE_DISABLE_D1B:-0}" = "1" ]; then
  d1b_args+=(--disable-d1b)
else
  d1b_args+=(--feasibility-dir "${feasibility_dir}")
fi
d1b_args+=(--d1b-max-steps "${OPENFLEX_PROBE_D1B_MAX_STEPS:-2}")
d1b_args+=(--docking-timeout "${OPENFLEX_PROBE_DOCKING_TIMEOUT:-60.0}")
d1b_args+=(--d1b-search-xy-m "${OPENFLEX_PROBE_D1B_SEARCH_XY:-0.05}")
d1b_args+=(--d1b-search-yaw-deg "${OPENFLEX_PROBE_D1B_SEARCH_YAW_DEG:-2.0}")

d1c_args=()
if [ "${OPENFLEX_PROBE_DISABLE_D1C:-0}" = "1" ]; then
  d1c_args+=(--disable-d1c)
else
  d1c_args+=(--release-drop-clearance "${OPENFLEX_PROBE_RELEASE_DROP:-0.002}")
  d1c_args+=(--d1c-min-edge-margin "${OPENFLEX_PROBE_MIN_EDGE_MARGIN:-0.020}")
fi

d1e_args=()
if [ "${OPENFLEX_PROBE_DISABLE_D1E:-0}" = "1" ]; then
  d1e_args+=(--disable-d1e)
else
  d1e_args+=(--d1e-max-candidates "${OPENFLEX_PROBE_D1E_MAX_CANDIDATES:-4}")
fi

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

echo "=== running D1 reliability probe (mode=${mode}) ==="
python3 "${root}/scripts/probe_openflex_reliability.py" \
  --shelf-scene "${shelf}" \
  --scene-model "${scene}" \
  --scene-config "${bridge_params}" \
  --color red \
  --obstacle-margin "${obstacle_margin}" \
  --grasp-point "${grasp_point}" \
  --retreat-lift-height "${lift_height}" \
  "${d1b_args[@]}" \
  "${d1c_args[@]}" \
  "${d1e_args[@]}" \
  --output "${outdir}" "${extra[@]}" || echo "probe exit $?"

echo "=== result ==="
python3 - "$outdir/result.json" <<'PY' 2>/dev/null || head -c 1200 "${outdir}/result.json" 2>/dev/null || true
import json, sys
d = json.load(open(sys.argv[1]))
search = d.get('search_leg') or {}
detection = search.get('detection') or {}
approach = d.get('approach') or {}
closed = d.get('closed_loop') or {}
reliability = closed.get('reliability') or d.get('reliability') or {}
d1b = d.get('d1b') or {}
plan = d1b.get('plan') or {}
docking = d1b.get('docking') or {}
d1c = closed.get('d1c') or d.get('d1c') or {}
geometry = d1c.get('geometry') or {}
d1e = d.get('d1e') or {}
selection = d1e.get('selection') or {}
carry = closed.get('carry') or {}
print({'end_to_end_success': d.get('end_to_end_success'),
       'fail_closed': d.get('fail_closed'),
       'failure_reasons': d.get('failure_reasons'),
       'approach_ok': approach.get('approach_ok'),
       'detection_outcome': detection.get('outcome'),
       'unique_authorized': search.get('unique_candidate_authorized'),
       'independent_grasp_verified': search.get('independent_grasp_verified'),
       'd1b_enabled': d1b.get('enabled'),
       'd1b_outcome': d1b.get('outcome'),
       'd1b_station_quality': plan.get('station_quality'),
       'd1b_plan_center_xyyaw': d1b.get('plan_center_xyyaw'),
       'd1b_target_xyyaw': d1b.get('target_xyyaw'),
       'd1b_target_source': (d1b.get('target_selection') or {}).get('target_source'),
       'd1b_plan_center_contact': (d1b.get('target_selection') or {}).get(
           'plan_center_contact_count'),
       'd1b_docking_outcome': docking.get('outcome'),
       'd1b_docking_steps': docking.get('steps_used'),
       'd1b_initial_error': docking.get('initial_error'),
       'd1b_final_error': docking.get('final_error'),
       'carry_recovered_by_d1b': carry.get('carry_recovered_by_d1b'),
       'd1c_outcome': d1c.get('outcome'),
       'd1c_release_center_xy': geometry.get('release_center_xy'),
       'd1c_release_center_z': geometry.get('release_center_z'),
       'd1c_drop_clearance_m': geometry.get('drop_clearance_m'),
       'd1c_edge_margin_m': geometry.get('edge_margin_m'),
       'd1c_chosen_reach_m': geometry.get('chosen_reach_m'),
       'd1c_place_probe': (d1c.get('place_probe') or {}).get('script'),
       'd1c_place_probe_strict_yaw': (d1c.get('place_probe') or {}).get(
           'strict_yaw_search'),
       'd1c_table_clearance_m': (d1c.get('place_probe') or {}).get(
           'table_clearance_m'),
       'd1c_preplace_safety_lift_m': (d1c.get('place_probe') or {}).get(
           'preplace_safety_lift_m'),
       'd1c_place_probe_candidate_ranking': (d1c.get('place_probe') or {}).get(
           'candidate_ranking'),
       'd1e_target_xyyaw': selection.get('target_xyyaw'),
       'd1e_target_source': selection.get('target_source'),
       'd1e_target_joint_margin_rad': selection.get('target_joint_margin_rad'),
       'd1e_target_manipulability_min_sv': selection.get(
           'target_manipulability_min_sv'),
       'd1e_candidate_count': selection.get('candidate_count'),
       'd1e_candidate_xyyaws': [c.get('xyyaw') for c in (
           selection.get('candidates') or [])],
       'delivery_target_map': closed.get('delivery_target_map'),
       'deliver_success': closed.get('deliver_success'),
       'release_status': closed.get('release_status'),
       'independent_release_verified': closed.get('independent_release_verified'),
       'retreat_strategy': closed.get('retreat_strategy'),
       'retreat_lift_height_m': reliability.get('measured_lift_height_m'),
       'retreat_lift_ok': (reliability.get('vertical_lift') or {}).get('ok'),
       'd1a_acceptance': reliability.get('d1a_acceptance'),
       'safety_stop': (d.get('approach') or {}).get('safety_stop') or closed.get('safety_stop')})
PY
echo
echo "=== done: ${outdir} ==="