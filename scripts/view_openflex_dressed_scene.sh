#!/usr/bin/env bash
# Open the interactive MuJoCo viewer on the dressed supermarket scene (v2).
#
# Usage:
#   scripts/view_openflex_dressed_scene.sh              # default dressed scene
#   scripts/view_openflex_dressed_scene.sh <scene.xml>  # any scene
#
# The scene is only *displayed*: physics is not stepped by any controller and
# no ROS node is started. Drag to orbit, scroll to zoom, Space to pause/step.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

default_scene="${root}/local_dependencies/openflex_thesis/retail_fixture_supermarket_dressed_20261208_left_v3/scene.xml"
scene="${1:-${default_scene}}"

if [[ ! -f "${scene}" ]]; then
  echo "scene not found: ${scene}" >&2
  exit 1
fi

# Prefer the project venv (newer MuJoCo), fall back to system python.
if [[ -x "${root}/supermarket_scene/.venv/bin/python" ]]; then
  py="${root}/supermarket_scene/.venv/bin/python"
else
  py="/usr/bin/python3"
fi

export MUJOCO_GL=glfw
export DISPLAY="${DISPLAY:-:0}"

echo "MuJoCo viewer -> ${scene}"
echo "interpreter   -> ${py}"
exec "${py}" -m mujoco.viewer --mjcf="${scene}"
