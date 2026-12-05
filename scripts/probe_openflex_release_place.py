#!/usr/bin/env python3
"""Runner for the derived strict-yaw-search place probe (D1-c enabler).

Drop-in replacement for ``probe_openflex_place_trajectory.py``: it monkeypatches
the frozen module's ``PlaceProbe`` with the patched class from
``openflex_derived_place_probe`` and then calls the frozen ``main()`` unchanged,
so the CLI, the report schema, the SHA provenance and the ``result.json`` output
path are byte-for-byte the frozen behaviour -- only the yaw-search patch differs.

Frozen assets are never edited; the patch is applied to an in-memory copy of the
frozen source whose SHA-256 is asserted before use.
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

import probe_openflex_place_trajectory as frozen  # noqa: E402
from openflex_derived_place_probe import load_patched_place_class  # noqa: E402


def main():
    place_class, frozen_sha = load_patched_place_class()
    frozen.PlaceProbe = place_class
    # The frozen ``main`` looks ``PlaceProbe`` up in its module globals, so this
    # swaps in the patched class without touching any frozen line.
    frozen.main()
    _ = frozen_sha


if __name__ == '__main__':
    main()
