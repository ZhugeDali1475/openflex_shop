#!/usr/bin/env bash
# Run the frozen E2 station-selection ablation (B0-B3) as plan-only observations.
#
# Mirrors run_l1_e1_formal_batch.sh: an isolated v9 MuJoCo state source plus a
# single plan-only move_group per method (the move_group configuration is shared
# across the four E2 policies, so it is launched once per method name only to
# keep the run/record layout identical to E1).  No controller, base bridge,
# grasp executor or Oracle is started; no motion is executed.
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/l1_e2_formal_run}"
repetitions="${E2_REPETITIONS:-2}"
planning_time="${E2_PLANNING_TIME:-3.0}"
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

scene="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9/scene.xml"
v9cfg="${ws}/install_v2/openflex_thesis_mujoco/share/openflex_thesis_mujoco/config/mujoco_v9_nav2.yaml"
frozen="${ws}/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_frozen.yaml"
supplement="${ws}/src/openflex_thesis/openflex_thesis_experiments/config/l1_e2_station_frozen.yaml"
proto="${outdir}/l1_protocol_manifest_1568.jsonl"

python3 "${root}/scripts/audit_openflex_l1_protocol.py" \
  --manifest "${proto}" --audit-output "${outdir}/l1_protocol_audit.json" >/dev/null

cleanup_stack() {
  pkill -INT -f "sim_moveit.launch.py" 2>/dev/null || true
  pkill -INT -f "mujoco_core.launch.py" 2>/dev/null || true
  sleep 3
  pkill -f "moveit_ros_move_group/move_group" 2>/dev/null || true
  pkill -f "openflex_thesis_mujoco/mujoco_bridge" 2>/dev/null || true
  pkill -f "wait_for_robot_state" 2>/dev/null || true
  pkill -f "thesis_mujoco_robot_state_publisher" 2>/dev/null || true
  sleep 3
}

launch_stack() {
  cleanup_stack
  ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
    scene_model_path:="${scene}" \
    experiment_config:="${v9cfg}" \
    enable_viewer:=false publish_rgbd:=false publish_lidar:=false \
    publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
    start_lio_odom_tf_bridge:=false > "${outdir}/mujoco_sim.log" 2>&1 &
  sleep 12
  ros2 launch openarmx_integrated_moveit_config sim_moveit.launch.py \
    use_rviz:=false require_controllers:=false \
    start_command_bridge:=false start_base_navigation_bridge:=false \
    start_pick_task_executor:=false start_joint_posture_executor:=false \
    whole_body_solver_strategy:=hierarchical \
    stage_zero_routing_enabled:=true \
    stage_c_analytic_correction_enabled:=true \
    > "${outdir}/moveit.log" 2>&1 &
  local ready=0
  for _ in $(seq 1 90); do
    if ros2 service list 2>/dev/null | grep -q "^/compute_ik$"; then ready=1; break; fi
    sleep 2
  done
  if [ "${ready}" != "1" ]; then
    echo "[E2] MoveIt did not become ready" >&2
    cleanup_stack
    return 1
  fi
  sleep 5
}

run_method() {
  local method="$1"
  echo "=== [E2] method=${method} ==="
  python3 "${root}/scripts/run_l1_e2_formal.py" \
    --frozen-manifest "${frozen}" --supplement "${supplement}" \
    --protocol-manifest "${proto}" --method "${method}" \
    --output "${outdir}/${method}.jsonl" \
    --planning-time "${planning_time}" --repetitions "${repetitions}"
}

trap cleanup_stack EXIT INT TERM
launch_stack
run_method B0_fixed_station
run_method B1_reachability_score
run_method B2_condition_preserving
run_method B3_condition_and_path_validation
cleanup_stack

echo "=== aggregating ==="
python3 "${root}/scripts/summarize_l1_e2_formal.py" --run-dir "${outdir}" \
  --output "${outdir}/l1_e2_formal_summary.json"
echo "=== done: ${outdir} ==="
