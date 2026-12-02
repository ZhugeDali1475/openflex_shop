#!/usr/bin/env bash
# Stage 3: online known-map target search on the FORMAL v9 Nav2 chain.
#
# Formal stack only: real Nav2 (bt_navigator/controller_server/...) + FAST-LIO +
# ICP + frozen map, plus the openflex_roboos_bridge navigation node that hosts
# SearchSkill.  No proportional sim_navigation_node is ever started.  The scene
# is the frozen v9 single-red scene, and the MuJoCo bridge takes the object's
# true shelf nominal from the scene runtime.yaml so the queried item is actually
# in view; that placement is never passed to the perception path or the profile.
#
# Usage:
#   scripts/run_openflex_v9_known_map_search.sh [out.json] [nav2.log] [bridge.log] [timeout_s]
# Environment:
#   OPENFLEX_SEARCH_QUERY (default 红色的快递盒)
#   OPENFLEX_SEARCH_COLOR (default red)
set -uo pipefail

root="${OPENFLEX_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
cd "${root}"
scene="${root}/local_dependencies/openflex_thesis/retail_fixture_single_red_runtime_20261116_left_v9"
runtime="${root}/local_dependencies/openflex_roboos"
mkdir -p "${runtime}"

export ROS_DOMAIN_ID=83
export OPENFLEX_ROOT="${root}"

# Frozen v9 start pose (matches the frozen map's origin) and known-map assets.
export OPENFLEX_V9_SIM_INITIAL_BASE_X=0.0
export OPENFLEX_V9_SIM_INITIAL_BASE_Y=3.6
export OPENFLEX_V9_SIM_INITIAL_BASE_YAW=4.71238898038469
export OPENFLEX_V9_INITIAL_POSE_X=0.0
export OPENFLEX_V9_INITIAL_POSE_Y=3.6
export OPENFLEX_V9_INITIAL_POSE_YAW=-1.5707963267948966
export OPENFLEX_KNOWN_MAP_YAML="${root}/local_dependencies/openflex_thesis/mujoco_maps/map_20261130_195114/2d/map.yaml"
export OPENFLEX_KNOWN_MAP_PCD="${root}/local_dependencies/openflex_thesis/mujoco_maps/map_20261130_195114/3d/map.pcd"

# Known-map search scene: object at its shelf nominal (from runtime.yaml), not
# the nav-only item-out-of-the-loop profile.
export OPENFLEX_V9_EXPERIMENT_CONFIG="${scene}/runtime.yaml"
export OPENFLEX_SIM_SCENE_MODEL="${scene}/scene.xml"
export OPENFLEX_SIM_SCENE_CONFIG="${scene}/runtime.yaml"
export OPENFLEX_SIM_SHELF_SCENE_CONFIG="${scene}/shelf_scene.yaml"
export OPENFLEX_KNOWN_MAP_PROFILE="${root}/openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/known_map_profile.yaml"
export OPENFLEX_KNOWN_MAP_ROOT="${root}"
export OPENFLEX_ENABLE_SIM_NAV=1
export OPENFLEX_ENABLE_SIM_MANIPULATION=1
# On the v9 chain /navigate_to_pose is the real Nav2 action server (with the
# offline sampled-geometry preflight), not the legacy proportional baseline.
export OPENFLEX_NAV_POSE_BACKEND="nav2_navigate_to_pose_action_offline_geometry_preflight_NOT_PHYSICAL"

out="${1:-/tmp/opencode/v9_known_map_search.json}"
log="${2:-/tmp/opencode/v9_known_map_search.nav2.log}"
bridge_log="${3:-/tmp/opencode/v9_known_map_search.bridge.log}"
timeout_s="${4:-420}"

# Kill any leftover OpenFleX/ROS processes in the sim domain.  Matched by argv
# patterns that this script's own argv does not contain.
cleanup() {
    pat="/opt/ros/humble/lib|openflex_shop/openflex_ws|openflex_shop/install_|run_openflex_v9|mujoco_bridge|velocity_arbiter|cmdvel_logger"
    pids=$(ps -eo pid,args | grep -E "$pat" | grep -v "grep -E" | awk '{print $1}')
    if [[ -n "${pids}" ]]; then
        echo "leftover ROS pids: ${pids}"
        kill -INT ${pids} 2>/dev/null || true
        sleep 3
        kill -TERM ${pids} 2>/dev/null || true
        sleep 2
        kill -KILL ${pids} 2>/dev/null || true
    else
        echo "no leftover ROS processes"
    fi
    sleep 1
}
trap cleanup EXIT INT TERM

echo "=== pre-flight cleanup ==="
pat_pre="openflex_shop/openflex_ws|run_openflex_v9|mujoco_bridge|velocity_arbiter"
pids=$(ps -eo pid,args | grep -E "$pat_pre" | grep -v "grep -E" | awk '{print $1}')
if [[ -n "${pids}" ]]; then kill -INT ${pids} 2>/dev/null || true; sleep 3; kill -KILL ${pids} 2>/dev/null || true; fi

echo "=== launching formal v9 Nav2 ==="
setsid bash "${root}/scripts/run_openflex_v9_nav2.sh" >"${log}" 2>&1 &
nav_pid=$!
echo "nav2 launch pid ${nav_pid}"

set +u
source /opt/ros/humble/setup.bash
source "${root}/openflex_ws/install_lio/local_setup.bash"
source "${root}/install_icp_v9/local_setup.bash"
source "${root}/install_mapping/local_setup.bash"
source "${root}/openflex_ws/install_v2/local_setup.bash"
[[ -f "${root}/openflex_ws/install_v9_nav2/setup.bash" ]] && source "${root}/openflex_ws/install_v9_nav2/setup.bash"
set -u
export PYTHONPATH="${root}/openflex_ws/src/openflex_thesis/openflex_roboos_bridge:${root}/openflex_ws/src/openflex_thesis/openflex_thesis_control:${root}/openflex_ws/src/openflex_thesis/openflex_thesis_mujoco:${PYTHONPATH:-}"

echo "=== waiting for localization + Nav2 ACTIVE (up to 240 s) ==="
ready_out=$(python3 - <<'PY'
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.action import ActionClient
from std_msgs.msg import Bool
from nav2_msgs.action import NavigateToPose
from lifecycle_msgs.srv import GetState

rclpy.init()
node = Node("v9_known_map_search_ready")
ok = {"loc": False}
latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
node.create_subscription(Bool, "/localization_ok", lambda m: ok.__setitem__("loc", bool(m.data)), latched)
client = ActionClient(node, NavigateToPose, "navigate_to_pose")
bt = node.create_client(GetState, "/bt_navigator/get_state")
deadline = time.time() + 240
while time.time() < deadline:
    rclpy.spin_once(node, timeout_sec=0.3)
    if not (ok["loc"] and client.server_is_ready() and bt.wait_for_service(timeout_sec=0.1)):
        continue
    fut = bt.call_async(GetState.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=1.0)
    if fut.done() and fut.result() is not None and fut.result().current_state.id == 3:
        print("READY")
        break
else:
    print("NOT_READY")
node.destroy_node()
rclpy.shutdown()
PY
)
echo "readiness: ${ready_out}"
if [[ "${ready_out}" != *READY* || "${ready_out}" == *NOT_READY* ]]; then
    echo "Nav2/localization not ready; aborting before starting the bridge"
    exit 3
fi

echo "=== launching known-map bridge (SearchSkill host) ==="
/usr/bin/python3 -m openflex_roboos_bridge.navigation_node --ros-args \
    -p use_sim_time:=true \
    -p scene_config:="${OPENFLEX_SIM_SCENE_CONFIG}" \
    -p scene_model:="${OPENFLEX_SIM_SCENE_MODEL}" \
    -p journal:="${runtime}/navigation_operations.jsonl" \
    >"${bridge_log}" 2>&1 &
bridge_pid=$!
echo "bridge pid ${bridge_pid}"

echo "=== waiting for /search_and_pick gateway (up to 60 s) ==="
python3 - <<'PY'
import json, time, urllib.request
deadline = time.time() + 60
while time.time() < deadline:
    try:
        req = urllib.request.Request("http://127.0.0.1:18553/status",
                                     data=json.dumps({"request_id": "__ready__"}).encode(),
                                     method="POST", headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=2) as response:
            if isinstance(json.loads(response.read().decode()), dict):
                print("GATEWAY_READY")
                break
    except Exception:
        time.sleep(1.0)
else:
    print("GATEWAY_NOT_READY")
PY

echo "=== online known-map search (timeout ${timeout_s}s) ==="
python3 "${root}/scripts/run_openflex_v9_known_map_search.py" \
    --query "${OPENFLEX_SEARCH_QUERY:-红色的快递盒}" \
    --color "${OPENFLEX_SEARCH_COLOR:-red}" \
    --timeout "${timeout_s}" --output "${out}" \
    || echo "client exit $?"

echo "=== done ==="
