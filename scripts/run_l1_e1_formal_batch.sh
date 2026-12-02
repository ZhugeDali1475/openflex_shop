#!/usr/bin/env bash
# Run the corrected E1 formal repetitions for all four frozen solver strategies.
#
# Method switching is done by (re)launching the isolated v9 MuJoCo state source
# and a single plan-only move_group with the matching launch parameters.  Each
# method writes its own JSONL of openflex_l1_results-compatible rows.  No
# controller, base bridge, grasp executor or Oracle is started.
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/l1_e1_formal_run}"
repetitions="${E1_REPETITIONS:-10}"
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

run_method() {
  local method="$1" strategy="$2" routing="$3" correction="$4"
  echo "=== [E1] method=${method} strategy=${strategy} routing=${routing} correction=${correction} ==="
  cleanup_stack
  ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
    scene_model_path:="${scene}" \
    experiment_config:="${v9cfg}" \
    enable_viewer:=false publish_rgbd:=false publish_lidar:=false \
    publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
    start_lio_odom_tf_bridge:=false > "${outdir}/${method}_sim.log" 2>&1 &
  sleep 12
  ros2 launch openarmx_integrated_moveit_config sim_moveit.launch.py \
    use_rviz:=false require_controllers:=false \
    start_command_bridge:=false start_base_navigation_bridge:=false \
    start_pick_task_executor:=false start_joint_posture_executor:=false \
    whole_body_solver_strategy:="${strategy}" \
    stage_zero_routing_enabled:="${routing}" \
    stage_c_analytic_correction_enabled:="${correction}" \
    > "${outdir}/${method}_moveit.log" 2>&1 &
  local ready=0
  for _ in $(seq 1 90); do
    if ros2 service list 2>/dev/null | grep -q "^/compute_ik$"; then ready=1; break; fi
    sleep 2
  done
  if [ "${ready}" != "1" ]; then
    echo "[E1] MoveIt did not become ready for ${method}" >&2
    cleanup_stack
    return 1
  fi
  sleep 5
  python3 "${root}/scripts/run_l1_e1_formal.py" \
    --frozen-manifest "${frozen}" --protocol-manifest "${proto}" \
    --method "${method}" --output "${outdir}/${method}.jsonl" \
    --repetitions "${repetitions}"
  cleanup_stack
}

run_method hierarchical_routed hierarchical true true
run_method hierarchical_no_route hierarchical false true
run_method hierarchical_no_analytic_correction hierarchical true false
run_method direct_full_space direct_full_space true true

echo "=== aggregating ==="
python3 "${root}/scripts/summarize_l1_e1_formal.py" --run-dir "${outdir}" \
  --output "${outdir}/l1_e1_formal_summary.json"
echo "=== done: ${outdir} ==="
