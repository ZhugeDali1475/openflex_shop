"""Derived place-planning probe: strict yaw search (D1-c) + table-gap guard (D1-d).

The frozen ``probe_openflex_place_trajectory.PlaceProbe.run`` queries the
pre-place IK over a fixed yaw order and **stops at the first pre-place-feasible
yaw**; it then tries the ``place`` IK only at that single yaw.  At the D1-c
lowered release height the first yaw (``0`` rad) is pre-place-feasible but
place-infeasible, so the frozen planner rejects the whole plan even though a
later yaw is feasible for **both** -- the exact "first feasible candidate"
weakness the master plan assigns to D1-e.

D1-d additionally tightens the swept clearance: the frozen audit only rejects a
MuJoCo contact when ``dist <= 0``, so a millimetre-scale table graze is invisible
at plan time and only fires ``MUJOCO_SAFETY_STOP`` during execution.  The D1-d
patch inflates the delivery-surface geom margin to the required keep-out while
auditing, so any audited sample whose robot link is within the keep-out of the
delivery table top is rejected *by name*; and it raises the pre-place approach
target by a small safety lift so the approach itself keeps the extra margin.

This module never edits the frozen probe.  It reads its source, verifies the
frozen SHA-256, applies documented byte-exact patches (above the frozen planner
only), and execs the patched source into a private namespace.  Everything else
is byte-identical to the frozen planner, so there is no planning drift.
"""

import hashlib
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FROZEN_PLACE_PROBE = ROOT / 'scripts' / 'probe_openflex_place_trajectory.py'
FROZEN_PLACE_PROBE_SHA256 = (
    'f029f8f9a2713916d99ba2b6edb6fccad612e0e3f7e12cf6e1f18d78c166c61b')

# D1-d: raise the pre-place approach target by this much so the approach keeps
# extra table clearance (and the plan is not merely rejected).
D1D_PREPLACE_SAFETY_LIFT_M = 0.005
# D1-d: minimum robot-link clearance to the delivery table top required at every
# audited sample (only tightens the frozen ``dist <= 0`` contact gate).
D1D_TABLE_CLEARANCE_M = 0.002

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

_NEW_BLOCK = """                preplace = [release[0], release[1], release[2] + 0.10 + D1D_PREPLACE_SAFETY_LIFT_M]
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


# D1-d: the frozen audit skips any positive-distance contact.  The patch inflates
# the delivery-surface geom margin to the keep-out while auditing, so contacts in
# ``(0, keep-out]`` are generated; a robot link that close to the delivery table
# top is rejected by name instead of passing silently until execution.
_OLD_CLEARANCE = """                mujoco.mj_forward(guard.model, guard.data)
                for contact in guard.data.contact[:guard.data.ncon]:
                    if contact.dist > 0:
                        continue
"""

_NEW_CLEARANCE = """                _d1d_geom = mujoco.mj_name2id(guard.model, mujoco.mjtObj.mjOBJ_GEOM, affordance['geom'])
                _d1d_margin = float(guard.model.geom_margin[_d1d_geom])
                guard.model.geom_margin[_d1d_geom] = max(_d1d_margin, D1D_TABLE_CLEARANCE_M)
                mujoco.mj_forward(guard.model, guard.data)
                guard.model.geom_margin[_d1d_geom] = _d1d_margin
                for contact in guard.data.contact[:guard.data.ncon]:
                    if contact.dist > 0:
                        if (contact.dist <= D1D_TABLE_CLEARANCE_M
                                and _d1d_geom in (contact.geom1, contact.geom2)):
                            _d1d_side = (contact.geom1 if int(guard.model.body_rootid[guard.model.geom_bodyid[contact.geom1]]) == guard.robot else contact.geom2)
                            _d1d_body = int(guard.model.geom_bodyid[_d1d_side])
                            if int(guard.model.body_rootid[_d1d_body]) == guard.robot:
                                phase.update(rejected_sample=index, table_clearance={
                                    'link': mujoco.mj_id2name(guard.model, mujoco.mjtObj.mjOBJ_BODY, _d1d_body),
                                    'distance_m': float(contact.dist),
                                    'required_m': D1D_TABLE_CLEARANCE_M})
                                return False
                        continue
"""


def patched_source():
    """Return the frozen source with the D1-c and D1-d patches applied."""
    text = FROZEN_PLACE_PROBE.read_text()
    digest = hashlib.sha256(text.encode('utf-8')).hexdigest()
    if digest != FROZEN_PLACE_PROBE_SHA256:
        raise RuntimeError(
            f'frozen place probe SHA mismatch: {digest} '
            f'!= {FROZEN_PLACE_PROBE_SHA256}')
    for label, old in (('yaw-search', _OLD_BLOCK),
                       ('table-gap', _OLD_CLEARANCE)):
        occurrences = text.count(old)
        if occurrences != 1:
            raise RuntimeError(
                f'expected exactly one frozen {label} block, found {occurrences}')
    text = text.replace(_OLD_BLOCK, _NEW_BLOCK)
    text = text.replace(_OLD_CLEARANCE, _NEW_CLEARANCE)
    return text, digest


def patch_sha256():
    """SHA-256 of this derived-patch module (recorded in probe evidence)."""
    return hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


def load_patched_place_class():
    """Exec the patched frozen source and return ``(PlaceProbe, frozen_sha)``."""
    source, frozen_sha = patched_source()
    namespace = {
        '__name__': 'openflex_derived_place_probe_generated',
        '__file__': str(FROZEN_PLACE_PROBE),
        'D1D_PREPLACE_SAFETY_LIFT_M': D1D_PREPLACE_SAFETY_LIFT_M,
        'D1D_TABLE_CLEARANCE_M': D1D_TABLE_CLEARANCE_M,
    }
    exec(compile(source, str(FROZEN_PLACE_PROBE) + '.d1d_patched', 'exec'),
         namespace)
    place_class = namespace['PlaceProbe']
    # Keep a private copy of the un-patched class available for tests/tools.
    place_class.frozen_source_sha256 = frozen_sha
    place_class.d1d_preplace_safety_lift_m = D1D_PREPLACE_SAFETY_LIFT_M
    place_class.d1d_table_clearance_m = D1D_TABLE_CLEARANCE_M
    return place_class, frozen_sha
