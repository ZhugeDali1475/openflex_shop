#!/usr/bin/env bash
# Stage 8.6 D2 A/B orchestrator: 3 deterministic-baseline runs (condition A) and
# 3 v9-Nav2 standoff runs (condition C) on the same frozen scene and home start,
# each in a freshly brought-up stack so a failed attempt stays in the
# denominator.  Condition B (Nav2 + isolated ground-truth TF) is *not* run and
# is recorded as a named blocker instead of being merged into C.
#
# usage: run_d2_ab.sh <p0-feasibility-dir> <outdir-base> [repeats]
set -uo pipefail

root="/home/wgb/openflex_shop"
feasibility="${1:?P0 feasibility run directory required}"
outbase="${2:-${root}/artifacts/stage8_6_reliability/d2_nav_standoff/ab_$(date +%Y%m%d_%H%M%S)}"
repeats="${3:-3}"
mkdir -p "${outbase}"

echo "=== D2 A/B: ${repeats} x A + ${repeats} x C -> ${outbase} ==="
for condition in A C; do
  for index in $(seq 1 "${repeats}"); do
    outdir="${outbase}/run${index}_${condition}"
    echo "=== [${condition} ${index}/${repeats}] -> ${outdir} ==="
    bash "${root}/scripts/run_openflex_nav_standoff.sh" \
      "${condition}" "${feasibility}" "${outdir}" \
      > "${outdir}.log" 2>&1
    rc=$?
    echo "  exit=${rc}"
    if [ ! -f "${outdir}/result.json" ]; then
      echo "  MISSING result.json (named as infra_failure)"
    fi
  done
done

echo "=== collecting A/B summary ==="
python3 - "${outbase}" "${repeats}" <<'PY'
import json, sys, hashlib, pathlib
base, repeats = sys.argv[1], int(sys.argv[2])
summary = {
    'scope': 'stage8_6_d2_nav_standoff_ab_summary',
    'physical_verification': False,
    'object_memory_used': False,
    'repeats': repeats,
    'condition_B': {
        'status': 'named_blocker_not_run',
        'reason': ('v9_nav2.launch.py hardcodes publish_ground_truth_tf=false and '
                   'starts the LIO/ICP localization chain; an isolated ground-truth-TF '
                   'condition would need a launch the frozen v9 chain does not expose, '
                   'so condition B is reported separately and never merged into C.'),
    },
    'runs': {},
}
for condition in ('A', 'C'):
    runs = []
    for index in range(1, repeats + 1):
        path = pathlib.Path(base) / f'run{index}_{condition}' / 'result.json'
        if not path.is_file():
            runs.append({'run': index, 'condition': condition,
                         'present': False, 'outcome': 'infra_result_missing',
                         'accept': False})
            continue
        doc = json.loads(path.read_text())
        runs.append({
            'run': index, 'condition': condition, 'present': True,
            'fail_closed': doc.get('fail_closed'),
            'failure_reasons': doc.get('failure_reasons'),
            'standoff_outcome': doc.get('standoff_outcome'),
            'final_leg_outcome': doc.get('final_leg_outcome'),
            'close_outcome': doc.get('close_outcome'),
            'inside_window': doc.get('inside_window'),
            'downstream_ik_feasible': doc.get('downstream_ik_feasible'),
            'accept': (doc.get('acceptance') or {}).get('accept'),
            'safety_stop': doc.get('safety_stop'),
            'path_length_m': doc.get('path_length_m'),
            'elapsed_sec': doc.get('elapsed_sec'),
            'final_error_m': (doc.get('final_error') or {}).get('distance_m'),
            'standoff_error_m': (doc.get('standoff_error') or {}).get('distance_m'),
            'station_xyyaw': doc.get('station_xyyaw'),
            'probe_sha256': hashlib.sha256(
                (pathlib.Path(base) / f'run{index}_{condition}' / 'result.json')
                .read_bytes()).hexdigest(),
        })
    summary['runs'][condition] = runs
    summary[f'{condition}_accept_count'] = sum(1 for r in runs if r.get('accept'))
    summary[f'{condition}_denominator'] = len(runs)

summary['A_success_rate'] = '%d/%d' % (
    summary['A_accept_count'], summary['A_denominator'])
summary['C_success_rate'] = '%d/%d' % (
    summary['C_accept_count'], summary['C_denominator'])
(pathlib.Path(base) / 'D2_AB_SUMMARY.json').write_text(
    json.dumps(summary, ensure_ascii=False, indent=2, default=str) + '\n')
print('A=%s  C=%s' % (summary['A_success_rate'], summary['C_success_rate']))
print(pathlib.Path(base) / 'D2_AB_SUMMARY.json')
PY
echo "=== done: ${outbase} ==="
