"""Derived place-planning probe with a strict yaw search (D1-c enabler).

The frozen ``probe_openflex_place_trajectory.PlaceProbe.run`` queries the
pre-place IK over a fixed yaw order and **stops at the first pre-place-feasible
yaw**; it then tries the ``place`` IK only at that single yaw.  At the D1-c
lowered release height the first yaw (``0`` rad) is pre-place-feasible but
place-infeasible, so the frozen planner rejects the whole plan even though a
later yaw is feasible for **both** -- the exact "first feasible candidate"
weakness the master plan assigns to D1-e.

This module never edits the frozen probe.  It reads its source, verifies the
frozen SHA-256, applies one documented byte-exact patch to the yaw loop that
requires *both* the pre-place and the place IK before accepting a yaw, and
execs the patched source into a private namespace.  Everything else is
byte-identical to the frozen planner, so there is no planning drift.
"""

import hashlib
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FROZEN_PLACE_PROBE = ROOT / 'scripts' / 'probe_openflex_place_trajectory.py'
FROZEN_PLACE_PROBE_SHA256 = (
    'f029f8f9a2713916d99ba2b6edb6fccad612e0e3f7e12cf6e1f18d78c166c61b')

# D1-c requires the arm to descend closed to the settled contact height before
# the jaws open.  The frozen yaw loop accepts the first pre-place-feasible yaw
# and then never retries the place IK at another yaw.  The patch keeps the same
# yaw order and the same IK/validity gates, but only accepts a yaw once *both*
# the pre-place and the place IK resolve -- a stricter acceptance test.
_OLD_BLOCK = """                preplace = [release[0], release[1], release[2] + 0.10]
                before = None
                entry['orientation_attempts'] = []
                for object_yaw in [candidate[2] - base[2], math.pi, 0.0, math.pi / 2, -math.pi / 2]:
                    before, attempts = goal_ik(preplace, state, object_yaw)
                    entry['orientation_attempts'].append({'object_yaw': object_yaw, 'attempts': attempts})
                    if before is not None:
                        break
                if before is None:
                    continue
                lowered, entry['place_ik'] = goal_ik(release, before, object_yaw)
                if lowered is None:
                    continue
"""

_NEW_BLOCK = """                preplace = [release[0], release[1], release[2] + 0.10]
                before = None
                lowered = None
                entry['orientation_attempts'] = []
                for object_yaw in [candidate[2] - base[2], math.pi, 0.0, math.pi / 2, -math.pi / 2]:
                    preplace_solution, preplace_attempts = goal_ik(preplace, state, object_yaw)
                    record = {'object_yaw': object_yaw, 'attempts': preplace_attempts}
                    if preplace_solution is not None:
                        place_solution, place_attempts = goal_ik(release, preplace_solution, object_yaw)
                        record['place_attempts'] = place_attempts
                        if place_solution is not None:
                            before, lowered = preplace_solution, place_solution
                            entry['place_ik'] = place_attempts
                    entry['orientation_attempts'].append(record)
                    if before is not None:
                        break
                if before is None or lowered is None:
                    continue
"""


def patched_source():
    """Return the frozen source with the strict-yaw-search patch applied."""
    text = FROZEN_PLACE_PROBE.read_text()
    digest = hashlib.sha256(text.encode('utf-8')).hexdigest()
    if digest != FROZEN_PLACE_PROBE_SHA256:
        raise RuntimeError(
            f'frozen place probe SHA mismatch: {digest} '
            f'!= {FROZEN_PLACE_PROBE_SHA256}')
    occurrences = text.count(_OLD_BLOCK)
    if occurrences != 1:
        raise RuntimeError(
            f'expected exactly one frozen yaw-search block, found {occurrences}')
    return text.replace(_OLD_BLOCK, _NEW_BLOCK), digest


def patch_sha256():
    """SHA-256 of this derived-patch module (recorded in probe evidence)."""
    return hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


def load_patched_place_class():
    """Exec the patched frozen source and return ``(PlaceProbe, frozen_sha)``."""
    source, frozen_sha = patched_source()
    namespace = {
        '__name__': 'openflex_derived_place_probe_generated',
        '__file__': str(FROZEN_PLACE_PROBE),
    }
    exec(compile(source, str(FROZEN_PLACE_PROBE) + '.d1c_patched', 'exec'),
         namespace)
    place_class = namespace['PlaceProbe']
    # Keep a private copy of the un-patched class available for tests/tools.
    place_class.frozen_source_sha256 = frozen_sha
    return place_class, frozen_sha
