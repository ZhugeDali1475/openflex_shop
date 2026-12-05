#!/usr/bin/env python3
"""D1-c derived P0 delivery feasibility sweep for a deeper/lower release target.

This is a thin runner around the frozen ``probe_base_pose_feasibility`` sweep.
It builds a *derived* delivery reference -- the recorded release TCP pose moved
``--depth-m`` deeper towards the delivery surface centre and lowered ``--drop-m``
-- then hands the rest of the command line (grid, scene, output, ...) to the
frozen probe.  Nothing frozen is edited: the reference used by the frozen probe
is replaced at run time (the same runtime-patch pattern the Stage-8 probe uses
for the grasp-convention filter).

The derived sweep answers the D1-c question "does a reachable deeper release
point exist?"  Every attempted base is kept in the denominator and the result is
annotated with the source P0 map and derived-target SHA-256 provenance.
"""

import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

import base_pose_reference  # noqa: E402
import openflex_reliability_release as rel  # noqa: E402
import probe_base_pose_feasibility as frozen  # noqa: E402


def _sha256(path):
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except (OSError, TypeError, ValueError):
        return None


def _split_arguments(argv):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--depth-m', type=float, required=True)
    parser.add_argument('--drop-m', type=float, default=0.0)
    parser.add_argument('--source-p0-map', type=Path, default=None)
    parser.add_argument('--source-p0-summary', type=Path, default=None)
    known, rest = parser.parse_known_args(argv)
    return known, rest


def _output_from(rest):
    for index, value in enumerate(rest):
        if value == '--output' and index + 1 < len(rest):
            return Path(rest[index + 1]).expanduser()
    return None


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    known, rest = _split_arguments(argv)
    reference = rel.derived_delivery_reference(
        deepcopy(base_pose_reference.REFERENCES['delivery']),
        known.depth_m, known.drop_m)
    base_pose_reference.REFERENCES['delivery'] = reference
    output = _output_from(rest)
    try:
        frozen.main(rest)
    finally:
        if output is not None and (output / 'result.json').is_file():
            data = json.loads((output / 'result.json').read_text())
            data['d1c_derived_release'] = reference['derived_release']
            data['d1c_source_p0_map_sha256'] = _sha256(known.source_p0_map)
            data['d1c_source_p0_summary_sha256'] = _sha256(known.source_p0_summary)
            data['d1c_runner_source_sha256'] = _sha256(Path(__file__))
            data['d1c_reference_source_sha256'] = _sha256(
                ROOT / 'scripts' / 'base_pose_reference.py')
            (output / 'result.json').write_text(
                json.dumps(data, indent=2, sort_keys=True) + '\n')
            derived_summary = {}
            for task in ('delivery',):
                summary = output / f'summary_{task}.json'
                if summary.is_file():
                    derived_summary[task] = _sha256(summary)
            (output / 'derived_map_sha256.json').write_text(
                json.dumps({
                    'scope': 'stage8_6_d1c_derived_p0_release_geometry',
                    'physical_verification': False,
                    'depth_m': known.depth_m, 'drop_m': known.drop_m,
                    'reference_tcp_position_m': reference['tcp_position_m'],
                    'source_p0_map_sha256': data.get('d1c_source_p0_map_sha256'),
                    'derived_result_sha256': _sha256(output / 'result.json'),
                    'derived_summary_sha256': derived_summary,
                }, indent=2, sort_keys=True) + '\n')
            print(json.dumps({
                'output': str(output),
                'depth_m': known.depth_m, 'drop_m': known.drop_m,
                'delivery_coarse_feasible': (
                    data.get('tasks', {}).get('delivery', {})
                    .get('coarse', {}).get('summary', {}).get('feasible_bases')),
            }))


if __name__ == '__main__':
    main()
