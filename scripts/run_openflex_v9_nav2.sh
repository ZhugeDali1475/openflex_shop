#!/usr/bin/env bash
# Start the formal v9 known-map Nav2 chain in a simulation-only domain.
# The velocity arbiter starts in HOLD; this command never requests NAV2 mode.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export OPENFLEX_ROOT="${OPENFLEX_ROOT:-${root}}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
[[ "${ROS_DOMAIN_ID}" == "83" ]] || {
    echo "v9 Nav2 requires ROS_DOMAIN_ID=83" >&2
    exit 1
}

set +u
source /opt/ros/humble/setup.bash
source "${root}/openflex_ws/install_lio/local_setup.bash"
source "${root}/install_icp_v9/local_setup.bash"
source "${root}/install_mapping/local_setup.bash"
source "${root}/openflex_ws/install_v2/local_setup.bash"
if [[ -f "${root}/openflex_ws/install_v9_nav2/setup.bash" ]]; then
    source "${root}/openflex_ws/install_v9_nav2/setup.bash"
fi
if ! ros2 pkg prefix swerve_navigation >/dev/null 2>&1 && \
   [[ -f "${root}/openflex_ws/install_v9_nav2/share/swerve_navigation/local_setup.bash" ]]; then
    # A package-level fallback keeps a manually installed local overlay usable
    # when it has ament resources but no colcon-core package metadata yet.
    source "${root}/openflex_ws/install_v9_nav2/share/swerve_navigation/local_setup.bash"
fi
if ! ros2 pkg prefix swerve_navigation >/dev/null 2>&1; then
    echo "missing v9 swerve_navigation overlay; build/install swerve_navigation first" >&2
    exit 1
fi
set -u

args=()
if [[ -n "${OPENFLEX_SIM_SCENE_MODEL:-}" ]]; then
    args+=("scene_model_path:=${OPENFLEX_SIM_SCENE_MODEL}")
fi
if [[ -n "${OPENFLEX_KNOWN_MAP_YAML:-}" ]]; then
    args+=("map_yaml:=${OPENFLEX_KNOWN_MAP_YAML}")
fi
if [[ -n "${OPENFLEX_KNOWN_MAP_PCD:-}" ]]; then
    args+=("pcd_path:=${OPENFLEX_KNOWN_MAP_PCD}")
fi
if [[ -n "${OPENFLEX_V9_EXPERIMENT_CONFIG:-}" ]]; then
    # Known-map search runs place the red test item at its scene nominal via the
    # scene's runtime.yaml; the default keeps the nav-only item-out-of-the-loop
    # profile so a plain navigation run is unaffected.
    args+=("experiment_config:=${OPENFLEX_V9_EXPERIMENT_CONFIG}")
fi
args+=(
    "enable_viewer:=${OPENFLEX_V9_NAV2_VIEWER:-false}"
    "sim_initial_base_x:=${OPENFLEX_V9_SIM_INITIAL_BASE_X:-0.0}"
    "sim_initial_base_y:=${OPENFLEX_V9_SIM_INITIAL_BASE_Y:-0.0}"
    "sim_initial_base_yaw:=${OPENFLEX_V9_SIM_INITIAL_BASE_YAW:-0.0}"
    "initial_pose_x:=${OPENFLEX_V9_INITIAL_POSE_X:-0.0}"
    "initial_pose_y:=${OPENFLEX_V9_INITIAL_POSE_Y:-0.0}"
    "initial_pose_yaw:=${OPENFLEX_V9_INITIAL_POSE_YAW:-0.0}"
)

exec ros2 launch openflex_thesis_mujoco v9_nav2.launch.py "${args[@]}"
