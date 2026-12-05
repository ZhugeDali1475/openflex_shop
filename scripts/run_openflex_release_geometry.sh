#!/usr/bin/env bash
# Stage 8.6 D1-c derived P0 delivery feasibility sweep (depth/lower release).
#
# Launches the frozen v9 MuJoCo bridge + one MoveIt ``move_group`` (the same
# plan-only stack the Stage-8.5 P0 map used) and runs the derived delivery sweep
# for the D1-c deeper/lower release targets.  Nothing frozen is edited: the
# recorded release reference is moved deeper/lower at run time only, and each
# variant records the source P0 map SHA, the derived target and the derived
# result SHA.
#
# The recorded delivery TCP z is 0.858042.  D1-c wants the arm to descend to the
# settled object centre (0.845) plus <=2 mm, i.e. a hand target z of 0.847 --
# 0.011 m below the recorded TCP.  ``drop`` moves the derived TCP z down by that
# amount.
#
# Variants (coarse grid only, so each sweep is short):
#   source_control : depth 0.000  drop 0.000  (reproduce the frozen source map)
#   d1c_low        : depth 0.000  drop 0.011  (recorded pose lowered to z=0.847)
#   d1c_low_deep   : depth 0.004  drop 0.011  (also nudged deeper)
#
# usage: run_openflex_release_geometry.sh <outdir>
set -eo pipefail

root="/home/wgb/openflex_shop"
ws="${root}/openflex_ws"
outdir="${1:-${root}/artifacts/stage8_6_reliability/d1c_release_geometry/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "${outdir}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export OPENFLEX_ROOT="${root}"
export OPENFLEX_WORKSPACE="${ws}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export PYTHONUNBUFFERED=1

source_p0="${OPENFLEX_SOURCE_P0_MAP:-${root}/artifacts/stage8_5_success_rate/base_pose_feasibility/full_20261204_105201}"

scene_dir="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9"
scene="${scene_dir}/scene.xml"
shelf="${scene_dir}/shelf_scene.yaml"
runtime="${scene_dir}/runtime.yaml"

sha256sum \
  "${root}/scripts/probe_openflex_release_geometry.py" \
  "${root}/scripts/openflex_reliability_release.py" \
  "${root}/scripts/base_pose_reference.py" \
  "${source_p0}/feasible_region_delivery.csv" \
  "${source_p0}/summary_delivery.json" \
  > "${outdir}/source_sha256.txt"

set +u
source /opt/ros/humble/setup.bash
source "${ws}/install_v2/local_setup.bash"
set -u

bridge_params="${outdir}/bridge_params.yaml"
python3 "${root}/scripts/stage7_bridge_params.py" \
  --frozen-config "${runtime}" --output "${bridge_params}" \
  > "${outdir}/bridge_params.log" 2>&1
cat "${outdir}/bridge_params.log"

cleanup_stack() {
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

echo "=== launching v9 MuJoCo bridge at home (0.0, 3.6) ==="
ros2 launch openflex_thesis_mujoco mujoco_core.launch.py \
  scene_model_path:="${scene}" \
  experiment_config:="${bridge_params}" \
  initial_base_x:="0.0" initial_base_y:="3.6" \
  initial_base_yaw:="-1.5707963267948966" \
  enable_viewer:=false publish_rgbd:=true publish_lidar:=false \
  publish_ground_truth_tf:=true publish_ground_truth_odom_tf:=true \
  start_lio_odom_tf_bridge:=false > "${outdir}/mujoco.log" 2>&1 &
sleep 12

echo "=== launching move_group ==="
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
sleep 5

grid_args=(--task delivery --span-x 0.10 --span-y 0.10 --step-x 0.05 --step-y 0.05
  --span-yaw-deg 5.0 --step-yaw-deg 2.5 --fine-bases 0 --seed-mode reference
  --obstacle-margin 0.006 --scene-model "${scene}" --shelf-scene "${shelf}"
  --scene-config "${bridge_params}")

run_variant() {
  local name="$1" depth="$2" drop="$3"
  echo "=== derived sweep ${name}: depth=${depth} drop=${drop} ==="
  local variant_dir="${outdir}/${name}"
  mkdir -p "${variant_dir}"
  python3 "${root}/scripts/probe_openflex_release_geometry.py" \
    --depth-m "${depth}" --drop-m "${drop}" \
    --source-p0-map "${source_p0}/feasible_region_delivery.csv" \
    --source-p0-summary "${source_p0}/summary_delivery.json" \
    "${grid_args[@]}" --output "${variant_dir}" \
    > "${variant_dir}/probe.log" 2>&1 || echo "variant ${name} exit $?"
  tail -c 1200 "${variant_dir}/probe.log" 2>/dev/null || true
}

run_variant source_control 0.0 0.0
run_variant d1c_low 0.0 0.011
run_variant d1c_low_deep 0.004 0.011

echo "=== derived feasibility summary ==="
python3 - "${outdir}" <<'PY'
import json, sys
from pathlib import Path
outdir = Path(sys.argv[1])
rows = []
for name in ('source_control', 'd1c_low', 'd1c_low_deep'):
    result = outdir / name / 'result.json'
    summary = outdir / name / 'summary_delivery.json'
    if not result.is_file():
        rows.append({'variant': name, 'present': False})
        continue
    data = json.loads(result.read_text())
    task = (data.get('tasks') or {}).get('delivery') or {}
    coarse = (task.get('coarse') or {}).get('summary') or {}
    rows.append({
        'variant': name,
        'present': True,
        'depth_m': (data.get('d1c_derived_release') or {}).get('depth_m'),
        'drop_m': (data.get('d1c_derived_release') or {}).get('drop_m'),
        'feasible_bases': coarse.get('feasible_bases'),
        'feasible_base_fraction': coarse.get('feasible_base_fraction'),
        'task_orientation_feasible_bases':
            coarse.get('task_orientation_feasible_bases'),
        'source_p0_map_sha256': data.get('d1c_source_p0_map_sha256'),
    })
print(json.dumps(rows, indent=2))
(outdir / 'derived_summary.json').write_text(
    json.dumps(rows, indent=2, sort_keys=True) + '\n')
PY

echo "=== done: ${outdir} ==="
