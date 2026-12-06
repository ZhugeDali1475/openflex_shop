#!/usr/bin/env bash
# Stage 8.6 D2 end-to-end integration orchestrator.
#
# The frozen Stage-6/7 arm chain and the v9 Nav2 stack are both individually
# validated but their co-hosting is subject to two known intermittent faults
# (a MoveIt-exclusivity heartbeat gap during the grasp, and a slow Nav2
# lifecycle transition).  So the integration is attempted up to a bounded
# number of times; *every* attempt is kept on disk and counted, and the run is
# only reported as "wired" when one attempt actually drives a delivery
# navigation goal through Nav2 (/navigate_to_pose).  Nothing is retried away.
#
# usage: run_d2_e2e.sh <p0-feasibility-dir> <outdir-base> [max-attempts]
set -uo pipefail

root="/home/wgb/openflex_shop"
feasibility="${1:?P0 feasibility run directory required}"
outbase="${2:-${root}/artifacts/stage8_6_reliability/d2_nav_standoff/e2e_$(date +%Y%m%d_%H%M%S)}"
attempts="${3:-3}"
mkdir -p "${outbase}"

echo "=== D2 E2E: up to ${attempts} attempts -> ${outbase} ==="
for attempt in $(seq 1 "${attempts}"); do
  outdir="${outbase}/attempt${attempt}"
  echo "=== [E2E attempt ${attempt}] -> ${outdir} ==="
  bash "${root}/scripts/run_openflex_nav_standoff_e2e.sh" \
    "${feasibility}" "${outdir}" > "${outdir}.log" 2>&1
  rc=$?
  echo "  exit=${rc}"
  if [ -f "${outdir}/result.json" ]; then
    reached=$(python3 - "${outdir}/result.json" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
nav = d.get('d2_nav') or {}
print('1' if nav.get('nav2_reached') else '0')
PY
)
    echo "  nav2_reached=${reached}"
    if [ "${reached}" = "1" ]; then
      echo "  integration wired on attempt ${attempt}; stopping bounded retries"
      break
    fi
  else
    echo "  missing result.json (named infra/first-fault attempt, kept)"
  fi
done

echo "=== collecting E2E summary ==="
python3 - "${outbase}" "${attempts}" <<'PY'
import hashlib, json, pathlib, sys
base, attempts = pathlib.Path(sys.argv[1]), int(sys.argv[2])
summary = {
    'scope': 'stage8_6_d2_navstandoff_e2e_summary',
    'physical_verification': False,
    'object_memory_used': False,
    'max_attempts': attempts,
    'attempts': [],
    'integration_wired': False,
    'wired_attempt': None,
    # Condition B (Nav2 + ground-truth-TF isolation) is a *named blocker*, not a
    # silent omission: the frozen v9 chain hardcodes publish_ground_truth_tf=false
    # and starts the LIO/ICP chain, so it can never be merged into condition C.
    'condition_B': {
        'status': 'named_blocker_not_run',
        'reason': ('v9_nav2.launch.py hardcodes publish_ground_truth_tf=false and '
                   'starts the LIO/ICP localization chain; an isolated ground-truth-TF '
                   'condition would need a launch the frozen v9 chain does not expose. '
                   'This is exactly the map-frame mismatch that blocks the co-hosted '
                   'grasp, so condition B is reported separately, never merged into C.'),
    },
}
for attempt in range(1, attempts + 1):
    result = base / f'attempt{attempt}' / 'result.json'
    entry = {'attempt': attempt, 'present': result.is_file()}
    if result.is_file():
        doc = json.loads(result.read_text())
        nav = doc.get('d2_nav') or {}
        closed = doc.get('closed_loop') or {}
        entry.update({
            'end_to_end_success': doc.get('end_to_end_success'),
            'fail_closed': doc.get('fail_closed'),
            'failure_reasons': doc.get('failure_reasons'),
            'nav2_reached': nav.get('nav2_reached'),
            'nav2_call_count': nav.get('nav2_call_count'),
            'baseline_call_count': nav.get('baseline_call_count'),
            'standoff_plan': nav.get('standoff_plan'),
            'navigation_calls': nav.get('navigation_calls'),
            'carry_success': (closed.get('carry') or {}).get('carry_success'),
            'deliver_success': closed.get('deliver_success'),
            'safety_stop': doc.get('safety_stop'),
            'result_sha256': hashlib.sha256(result.read_bytes()).hexdigest(),
        })
        if entry['nav2_reached'] and not summary['integration_wired']:
            summary['integration_wired'] = True
            summary['wired_attempt'] = attempt
    summary['attempts'].append(entry)
summary['attempt_count'] = len(summary['attempts'])
summary['nav2_wired_count'] = sum(
    1 for a in summary['attempts'] if a.get('nav2_reached'))
(base / 'D2_E2E_SUMMARY.json').write_text(
    json.dumps(summary, ensure_ascii=False, indent=2, default=str) + '\n')
print('integration_wired=%s wired_attempt=%s' % (
    summary['integration_wired'], summary['wired_attempt']))
print(base / 'D2_E2E_SUMMARY.json')
PY
echo "=== done: ${outbase} ==="
