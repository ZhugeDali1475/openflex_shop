#!/usr/bin/env bash
# G3 acceptance: launch one plan-only `hierarchical_routed` stack, then drive the
# corrected formal runner five times to prove reproducibility, seed insensitivity
# and resume soundness.  Evidence only; never an E1 result.
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/l1_e1_stage4_diagnosis/g3_acceptance}"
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

run_formal() {  # method output repetitions
  python3 "${root}/scripts/run_l1_e1_formal.py" \
    --frozen-manifest "${frozen}" --protocol-manifest "${proto}" \
    --method "$1" --output "$2" --repetitions "$3" "${@:4}"
}

cleanup_stack
ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
  scene_model_path:="${scene}" experiment_config:="${v9cfg}" \
  enable_viewer:=false publish_rgbd:=false publish_lidar:=false \
  publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
  start_lio_odom_tf_bridge:=false > "${outdir}/acceptance_sim.log" 2>&1 &
sleep 12
ros2 launch openarmx_integrated_moveit_config sim_moveit.launch.py \
  use_rviz:=false require_controllers:=false \
  start_command_bridge:=false start_base_navigation_bridge:=false \
  start_pick_task_executor:=false start_joint_posture_executor:=false \
  whole_body_solver_strategy:=hierarchical \
  stage_zero_routing_enabled:=true stage_c_analytic_correction_enabled:=true \
  > "${outdir}/acceptance_moveit.log" 2>&1 &
for _ in $(seq 1 90); do
  if ros2 service list 2>/dev/null | grep -q "^/compute_ik$"; then break; fi
  sleep 2
done
sleep 5

rm -f "${outdir}"/run_[abc].jsonl "${outdir}"/run_[abc].jsonl.run_manifest.json
run_formal hierarchical_routed "${outdir}/run_a.jsonl" 1
run_formal hierarchical_routed "${outdir}/run_b.jsonl" 1
run_formal hierarchical_routed "${outdir}/run_c.jsonl" 2

# resume: 36-row stage, snapshot, then resume with repetitions=2 -> 72, snapshot
rm -f "${outdir}/resume_stage.jsonl" "${outdir}/resume_stage.jsonl.run_manifest.json"
run_formal hierarchical_routed "${outdir}/resume_stage.jsonl" 1
cp "${outdir}/resume_stage.jsonl" "${outdir}/resume_partial.jsonl"
run_formal hierarchical_routed "${outdir}/resume_stage.jsonl" 2
cp "${outdir}/resume_stage.jsonl" "${outdir}/resume_full.jsonl"

cleanup_stack

python3 "${root}/scripts/analyze_l1_e1_acceptance.py" \
  --dir "${outdir}" --output "${outdir}/l1_e1_g3_acceptance.json"
echo "=== [G3] done: ${outdir} ==="
