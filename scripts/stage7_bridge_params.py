#!/usr/bin/env python3
"""Stage-7 carry helper: derive the bridge parameter file for a carry run.

The frozen v9 runtime config (``runtime.yaml``) is authoritative for the scene,
object and delivery geometry.  Stage 7 needs one extra bridge parameter --
a tucked ``inactive_arm_park_positions`` -- because the frozen default park
pose reaches ~0.53 m laterally and grazes the delivery table on the final
approach (see the Stage-7a first-execute run).  We do **not** modify the frozen
asset; instead we deep-merge the single override on top of an unmodified copy
of the frozen config and hand the result to ``mujoco_core.launch.py`` as its
``experiment_config`` (the launch already applies it after the package default
``mujoco.yaml`` and before the explicit launch-argument overrides).

The chosen tuck ``[-0.726, -3.121, -1.420, 0.150, 0, 0, 0]`` keeps the left
arm at 0.59-1.12 m (above the floor, at the delivery slab height) while cutting
its lateral reach from 0.53 m to 0.22 m, clearing both the slab edge and the
near legs of the delivery table.  It was selected offline against the frozen
v9 model (self-collision-free, >=0.15 rad joint-limit margin).
"""

from pathlib import Path
import argparse
import json

import yaml

STAGE7_LEFT_ARM_PARK = [-0.726, -3.121, -1.420, 0.150, 0.0, 0.0, 0.0]
BRIDGE_NODE = "openflex_thesis_mujoco_bridge"


def build(frozen_config: Path, park):
    document = yaml.safe_load(frozen_config.read_text())
    if not isinstance(document, dict):
        raise ValueError("frozen experiment config must be a mapping")
    bridge = document.setdefault(BRIDGE_NODE, {})
    parameters = bridge.setdefault("ros__parameters", {})
    parameters["inactive_arm_park_positions"] = list(park)
    parameters["hold_left_arm_park"] = True
    return document


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frozen-config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--park", type=float, nargs=7, default=STAGE7_LEFT_ARM_PARK)
    arguments = parser.parse_args()
    frozen = arguments.frozen_config.expanduser().resolve(strict=True)
    document = build(frozen, arguments.park)
    output = arguments.output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(yaml.safe_dump(document, sort_keys=False))
    print(json.dumps({
        "frozen_config": str(frozen),
        "output": str(output),
        "inactive_arm_park_positions": list(arguments.park),
    }))


if __name__ == "__main__":
    main()
