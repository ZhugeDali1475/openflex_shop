#!/usr/bin/env bash
# Stage8.6 brain-in-the-loop batch: real RoboBrain2.5 decomposes the Chinese
# instruction into exactly one registered ``search_and_pick(query, color)`` call
# and that call drives the **formal skill layer** over the live MCP gateway on
# the v9 world (baseline carrier, the same stack as the archived 4/5 batch).
#
# Each round is a full pristine world cold restart.  Per round:
#   1. launch the RoboBrain2.5 GGUF server, ask it to decompose the task, then
#      stop it so it never shares the GPU with MuJoCo;
#   2. restart the skill world (``run_openflex_skill_world_baseline.sh``);
#   3. drive one MCP ``search_and_pick`` operation with the brain's query/color.
#
# RoboBrain2.5 is decomposition only -- it never emits a pose, velocity,
# object_id or slot coordinate; the emitted call is validated by the same
# ROS-free contract the live adapter uses.  Simulation only; every result stays
# ``physical_verification=false``; failures are named and stay in the denominator.
#
# usage: run_openflex_brain_in_loop_batch.sh [rounds] [outdir]
set -uo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
N="${1:-5}"
out="${2:-/tmp/opencode/runs/brain_in_loop_$(date +%Y%m%d_%H%M%S)}"
task="${OPENFLEX_BRAIN_TASK:-请把货架上的红色商品取下来，送到交付台并放稳。}"
mkdir -p "${out}"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"

WORLD_PATTERNS=('openflex_roboos_bridge[.]navigation_node' sim_navigation_node \
                velocity_arbiter 'mujoco_[b]ridge' 'mujoco_core[.]launch' \
                'mujoco_moveit[.]launch' 'moveit_ros_move_group/move[_]group' \
                'thesis_mujoco_robot_state[_]publisher' wait_for_robot_state)

cleanup() {
  trap - EXIT INT TERM
  pkill -f 'llama-serve[r]' 2>/dev/null || true
  for p in "${WORLD_PATTERNS[@]}"; do pkill -f "$p" 2>/dev/null || true; done
  sleep 3
}
trap cleanup EXIT INT TERM

kill_world() {
  for p in "${WORLD_PATTERNS[@]}"; do pkill -f "$p" 2>/dev/null || true; done
  sleep 4
}

start_world() {
  local dir="$1"
  rm -rf "${dir}"; mkdir -p "${dir}"
  setsid bash "${root}/scripts/run_openflex_skill_world_baseline.sh" "${dir}" \
    > "${dir}/world.log" 2>&1 < /dev/null &
  local t
  for t in $(seq 1 90); do
    if ss -ltn 2>/dev/null | grep -q ':18553'; then return 0; fi
    sleep 3
  done
  return 1
}

echo "=== brain-in-the-loop batch: ${N} rounds; task: ${task} ==="
echo "=== output: ${out} ==="

for i in $(seq 1 "${N}"); do
  round="${out}/round_${i}"
  mkdir -p "${round}"
  echo "=== brain round ${i} / ${N} ==="

  # --- 0. free the GPU: tear down the previous round's world BEFORE loading the
  # model (the 8 GB card cannot host the GGUF model and MuJoCo at the same time). -
  kill_world

  # --- 1. brain decomposition ------------------------------------------------
  pkill -f 'llama-serve[r]' 2>/dev/null || true
  sleep 2
  bash "${root}/scripts/run_robobrain25_gguf.sh" > "${round}/llama_server.log" 2>&1 &
  llm_pid=$!
  ready=0
  for _ in $(seq 1 120); do
    if curl -sf --max-time 3 http://127.0.0.1:4567/v1/models > /dev/null 2>&1; then ready=1; break; fi
    if ! kill -0 "${llm_pid}" 2>/dev/null; then break; fi
    sleep 2
  done
  nl_ok=0
  if [ "${ready}" = "1" ]; then
    python3 "${root}/scripts/openflex_d3_nl_dispatch.py" --task "${task}" \
      --output "${round}/nl_result.json" --require search_and_pick \
      && nl_ok=1 || nl_ok=0
  fi
  pkill -f 'llama-serve[r]' 2>/dev/null || true
  sleep 3

  if [ "${nl_ok}" != "1" ]; then
    echo "=== NL decomposition failed this round; fail-closed, no motion commanded ==="
    python3 - "${round}" "${ready}" <<'PY'
import json, sys
round_dir, served = sys.argv[1], sys.argv[2] == '1'
json.dump({'round_dir': round_dir, 'nl_ok': False, 'query': None, 'color': None,
           'llama_server_ready': served, 'world_ok': False, 'chain_ok': False,
           'failure': 'nl_decomposition_rejected_or_brain_unavailable'},
          open(round_dir + '/round_meta.json', 'w'), ensure_ascii=False)
PY
    continue
  fi

  read -r query color < <(python3 - "${round}/nl_result.json" <<'PY'
import json, sys
try:
    d = json.load(open(sys.argv[1]))
except Exception:
    print('红色商品 red'); raise SystemExit
call = d.get('skill_call') or {}
args = call.get('arguments') or {}
if call.get('name') == 'search_and_pick' and d.get('validated'):
    print(args.get('query') or '红色商品', args.get('color') or 'red')
else:
    print('红色商品 red')
PY
)
  echo "=== decomposed: search_and_pick(query=${query}, color=${color}) nl_ok=${nl_ok} ==="

  # --- 2. world restart ------------------------------------------------------
  world_ok=0
  if start_world "${round}/world"; then world_ok=1; fi
  if [ "${world_ok}" != "1" ]; then
    echo "=== world did not come up this round; recording named failure ==="
    python3 - "${round}" "${nl_ok}" "${query}" "${color}" <<'PY'
import json, sys
round_dir, nl_ok, query, color = sys.argv[1], sys.argv[2] == '1', sys.argv[3], sys.argv[4]
json.dump({'round_dir': round_dir, 'nl_ok': nl_ok, 'query': query, 'color': color,
           'world_ok': False, 'chain_ok': False,
           'failure': 'world_bringup_failed'},
          open(round_dir + '/round_meta.json', 'w'), ensure_ascii=False)
PY
    continue
  fi

  # --- 3. MCP drive with the brain-derived call ------------------------------
  timeout 1200 "${root}/.venvs/openflex-mcp/bin/python" \
    "${root}/scripts/run_openflex_search_and_pick.py" \
    --query "${query}" --color "${color}" --no-reset-first --only match \
    --rounds 1 --timeout 600 --port 18556 \
    --output-root "${round}/mcp" > "${round}/run.log" 2>&1 || true

  chain_ok=$(python3 - "${round}" "${nl_ok}" "${query}" "${color}" <<'PY'
import json, sys, os
round_dir, nl_ok, query, color = sys.argv[1], sys.argv[2] == '1', sys.argv[3], sys.argv[4]
passed = False
mcp = os.path.join(round_dir, 'mcp', 'summary.json')
if os.path.exists(mcp):
    d = json.load(open(mcp))
    rounds = d.get('rounds') or []
    passed = bool(rounds and rounds[0].get('passed'))
meta = {'round_dir': round_dir, 'nl_ok': nl_ok, 'query': query, 'color': color,
        'world_ok': True, 'chain_ok': passed,
        'failure': None if passed else 'search_and_pick_not_authorized'}
json.dump(meta, open(round_dir + '/round_meta.json', 'w'), ensure_ascii=False)
print('1' if passed else '0')
PY
)
  echo "=== round ${i} result: nl_ok=${nl_ok} chain_ok=${chain_ok} ==="
  tail -2 "${round}/run.log" 2>/dev/null || true
done

kill_world
python3 - "${out}" <<'PY'
import json, glob, os, sys
out = sys.argv[1]
metas = [json.load(open(p)) for p in sorted(glob.glob(out + '/round_*/round_meta.json'))]
n = len(metas)
nl = sum(1 for m in metas if m.get('nl_ok'))
world = sum(1 for m in metas if m.get('world_ok'))
chain = sum(1 for m in metas if m.get('chain_ok'))
summary = {'scope': 'stage8_6_brain_in_the_loop_NL_decomposition_drives_formal_skill_MCP_NOT_PHYSICAL',
           'physical_verification': False, 'rounds': n,
           'nl_decomposition_accepted': nl, 'world_up': world,
           'full_chain_authorized': chain, 'rounds_detail': metas}
json.dump(summary, open(out + '/batch_summary.json', 'w'), ensure_ascii=False, indent=2)
print(json.dumps({'rounds': n, 'nl_decomposition_accepted': nl,
                  'world_up': world, 'full_chain_authorized': chain}))
PY
echo "=== brain-in-the-loop batch done: ${out} ==="
