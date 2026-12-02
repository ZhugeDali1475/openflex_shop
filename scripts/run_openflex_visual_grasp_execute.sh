#!/usr/bin/env bash
# Stage 6: ONLINE visual grasp execution + independent attachment verification.
#
# Brings up the v9 MuJoCo bridge (RGB-D on, ground-truth ``map`` TF, spawned at
# the known red-visible viewpoint) plus a single MoveIt ``move_group``.  Unlike
# the Stage-5 plan-only runner this one leaves the trajectory controllers owned
# by the MuJoCo bridge so ``/move_action`` can *execute*.
#
# Pass ``execute`` as the second argument to command motion; without it the
# probe only solves IK and plans (safe dry run).
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/stage6_visual_grasp_execute/$(date +%Y%m%d_%H%M%S)}"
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

# Stationary execution starts at a pose that both keeps the target visible to
# the head camera *and* admits a horizontal-jaw grasp (the object is 0.16 m tall,
# so the jaws must close horizontally).  A reachability/visibility sweep found
# the base must be offset laterally (object in front of the right shoulder) and
# kept near the observation distance; (0.25, 0.60) satisfies both.
base_x="${OPENFLEX_PROBE_BASE_X:-0.25}"
base_y="${OPENFLEX_PROBE_BASE_Y:-0.60}"
base_yaw="${OPENFLEX_PROBE_BASE_YAW:-0.0}"

extra=()
if [ "${mode}" = "execute" ]; then extra+=(--execute); fi
if [ "${mode}" = "survey" ]; then extra+=(--ik-survey); fi
# Planner-side clearance margin (m) around the frozen shelf AABBs; overridable
# for sweeps without editing the probe.  See probe constant OBSTACLE_CLEARANCE_M.
obstacle_margin="${OPENFLEX_PROBE_OBSTACLE_MARGIN:-0.006}"
# Grasp-centre estimator from the segmented target volume (see probe
# --grasp-point).  ``support_top_mid`` takes the accurate cloud-centroid lateral
# centre and the vertical midpoint of the sensed top face and the frozen support
# surface beneath it, which recovers the physical grasp height of a tall box
# whose single visible face is its top plane.
grasp_point="${OPENFLEX_PROBE_GRASP_POINT:-support_top_mid}"

cleanup_stack() {
  pkill -INT -f "sim_moveit.launch.py" 2>/dev/null || true
  pkill -INT -f "mujoco_moveit.launch.py" 2>/dev/null || true
  pkill -INT -f "mujoco_core.launch.py" 2>/dev/null || true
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

echo "=== launching v9 MuJoCo bridge (RGB-D + ground-truth TF) at (${base_x}, ${base_y}, ${base_yaw}) ==="
ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
  scene_model_path:="${scene}" \
  experiment_config:="${runtime}" \
  initial_base_x:="${base_x}" \
  initial_base_y:="${base_y}" \
  initial_base_yaw:="${base_yaw}" \
  enable_viewer:=false publish_rgbd:=true publish_lidar:=false \
  publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
  start_lio_odom_tf_bridge:=false > "${outdir}/mujoco.log" 2>&1 &
sleep 12

echo "=== launching move_group (bridge owns the trajectory controllers) ==="
# The canonical sim bring-up uses mujoco_moveit.launch.py: the standard (full)
# collision robot description and moveit_manage_controllers=false.  The
# sim_moveit.launch.py variant uses a *reduced* surface-collision profile, which
# lets MoveIt plan trajectories whose hand geometry physically strikes the shelf
# in MuJoCo (observed as a MUJOCO_SAFETY_STOP).  Use the canonical config.
ros2 launch openflex_thesis_mujoco mujoco_moveit.launch.py \
  > "${outdir}/moveit.log" 2>&1 &

ready=0
for _ in $(seq 1 90); do
  if ros2 service list 2>/dev/null | grep -q "^/apply_planning_scene$" \
     && ros2 service list 2>/dev/null | grep -q "^/compute_ik$"; then
    ready=1; break
  fi
  sleep 2
done
if [ "${ready}" != "1" ]; then
  echo "MoveIt services did not become ready" >&2
  exit 1
fi
# give the bridge a moment to own the controller action servers
sleep 5

echo "=== running online visual grasp probe (mode=${mode}) ==="
python3 "${root}/scripts/probe_openflex_visual_grasp_execute.py" \
  --shelf-scene "${shelf}" \
  --color red \
  --obstacle-margin "${obstacle_margin}" \
  --grasp-point "${grasp_point}" \
  --output "${outdir}" "${extra[@]}" || echo "probe exit $?"

echo "=== result ==="
head -c 600 "${outdir}/result.json" 2>/dev/null || true
echo
echo "=== done: ${outdir} ==="
