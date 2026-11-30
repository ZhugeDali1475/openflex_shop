#!/usr/bin/env bash
# Build and save a frozen MuJoCo map from simulated MID-360 + IMU data.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
[[ "${ROS_DOMAIN_ID}" == "83" ]] || { echo "mapping requires ROS_DOMAIN_ID=83" >&2; exit 1; }

set +u
source /opt/ros/humble/setup.bash
source "${root}/openflex_ws/install_v2/local_setup.bash"
source "${root}/openflex_ws/install_lio/local_setup.bash"
if [[ ! -f "${root}/install_mapping/local_setup.bash" ]]; then
    echo "missing install_mapping; build interface and pgo as documented in openflex_thesis_mujoco/README.md" >&2
    exit 1
fi
source "${root}/install_mapping/local_setup.bash"
gtsam_root="${OPENFLEX_GTSAM_ROOT:-${HOME}/.local/openflex_gtsam/usr}"
if [[ -d "${gtsam_root}/lib/x86_64-linux-gnu" ]]; then
    export LD_LIBRARY_PATH="${gtsam_root}/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
fi
set -u

timestamp="$(date +%Y%m%d_%H%M%S)"
map_root="${OPENFLEX_MUJOCO_MAP_ROOT:-${root}/local_dependencies/openflex_thesis/mujoco_maps}"
map_dir="${map_root}/map_${timestamp}"
map3d="${map_dir}/3d"
map2d="${map_dir}/2d"
mkdir -p "${map3d}" "${map2d}"
launch_log="${map_dir}/mapping_launch.log"
drive_report="${map_dir}/collection_report.json"
launch_pid=""

cleanup() {
    if [[ -n "${launch_pid}" ]]; then
        # ros2 launch forks the component nodes; start it in its own session so
        # an interrupted collection cannot leave duplicate action servers.
        kill -INT -- "-${launch_pid}" 2>/dev/null || kill -INT "${launch_pid}" 2>/dev/null || true
        sleep 2
        kill -TERM -- "-${launch_pid}" 2>/dev/null || kill -TERM "${launch_pid}" 2>/dev/null || true
        wait "${launch_pid}" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

launch_args=(
    "enable_viewer:=${OPENFLEX_MUJOCO_MAPPING_VIEWER:-false}"
    "lidar_rate_hz:=${OPENFLEX_MUJOCO_MAPPING_LIDAR_RATE_HZ:-10.0}"
)
if [[ -n "${OPENFLEX_SIM_SCENE_MODEL:-}" ]]; then
    launch_args+=("scene_model_path:=${OPENFLEX_SIM_SCENE_MODEL}")
fi
if [[ -n "${OPENFLEX_SIM_SCENE_CONFIG:-}" ]]; then
    launch_args+=("experiment_config:=${OPENFLEX_SIM_SCENE_CONFIG}")
fi

setsid ros2 launch openflex_thesis_mujoco mujoco_mapping.launch.py "${launch_args[@]}" >"${launch_log}" 2>&1 &
launch_pid=$!

deadline=$((SECONDS + 180))
until ros2 topic list 2>/dev/null | grep -qx "/livox/lidar"; do
    (( SECONDS < deadline )) || { echo "timed out waiting for /livox/lidar; see ${launch_log}" >&2; exit 1; }
    sleep 1
done
until ros2 topic list 2>/dev/null | grep -qx "/fastlio2/lio_odom"; do
    (( SECONDS < deadline )) || { echo "timed out waiting for FAST-LIO2; see ${launch_log}" >&2; exit 1; }
    sleep 1
done
until ros2 service list 2>/dev/null | grep -qx "/pgo/save_maps"; do
    (( SECONDS < deadline )) || { echo "timed out waiting for PGO; see ${launch_log}" >&2; exit 1; }
    sleep 1
done

drive_args=(--output "${drive_report}")
# Default to the committed route that covers both shelf vantage columns down to
# y=0.5; this is the route the frozen map was built from. Override with
# OPENFLEX_MUJOCO_MAPPING_WAYPOINTS_JSON for a different coverage run.
waypoints_json="${OPENFLEX_MUJOCO_MAPPING_WAYPOINTS_JSON:-${root}/scripts/openflex_v9_both_shelf_low_waypoints.json}"
if [[ -n "${waypoints_json}" ]]; then
    drive_args+=(--waypoints-json "${waypoints_json}")
fi
python3 "${root}/scripts/drive_openflex_mujoco_mapping.py" "${drive_args[@]}"

ros2 service call /pgo/save_maps interface/srv/SaveMaps \
    "{file_path: '${map3d}', save_patches: true}"

ros2 run pgo pcd_to_nav2_map \
    --pcd "${map3d}/map.pcd" \
    --out-dir "${map2d}" \
    --poses "${map3d}/poses.txt" \
    --resolution 0.05 \
    --z-min 0.05 \
    --z-max 3.0 \
    --obstacle-z-min 0.05 \
    --obstacle-z-max 2.5 \
    --inflation-radius 0.0 \
    --obstacle-min-hits 2 \
    --free-min-hits 3 \
    --min-obstacle-cluster 3 \
    --crop-to-poses-margin 2.5 \
    --raycast-max-range 4.5 \
    --pose-free-half-extents "${OPENFLEX_MUJOCO_MAPPING_FREE_HALF_X:-0.53}" \
                             "${OPENFLEX_MUJOCO_MAPPING_FREE_HALF_Y:-0.52}"

python3 "${root}/scripts/audit_openflex_mujoco_map.py" \
    --map-3d "${map3d}" --map-2d "${map2d}" --run-report "${drive_report}"

echo "Mujoco map saved: ${map_dir}"

