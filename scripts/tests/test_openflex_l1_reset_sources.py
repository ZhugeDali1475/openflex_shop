from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[2]
BRIDGE = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/openflex_thesis_mujoco/bridge_node.py"
MUJOCO_CONFIG = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/mujoco.yaml"
SUPPLEMENT = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_experiments/config/l1_e1_scene_target_supplement.yaml"


def test_bridge_fallback_and_mujoco_profile_use_same_left_park():
    bridge = BRIDGE.read_text(encoding="utf-8")
    assert '"inactive_arm_park_positions": [-2.8, -1.2, 0.4, 1.2, 0.0, 0.0, 0.0]' in bridge
    config = yaml.safe_load(MUJOCO_CONFIG.read_text(encoding="utf-8"))
    params = config["openflex_thesis_mujoco_bridge"]["ros__parameters"]
    assert params["inactive_arm_park_positions"] == [-2.8, -1.2, 0.4, 1.2, 0.0, 0.0, 0.0]


def test_supplement_tracks_the_updated_bridge_source_hash():
    supplement = yaml.safe_load(SUPPLEMENT.read_text(encoding="utf-8"))
    expected = supplement["initial_state"]["candidate_reset_profile"]["source_sha256"]["bridge_node"]
    import hashlib
    assert hashlib.sha256(BRIDGE.read_bytes()).hexdigest() == expected
