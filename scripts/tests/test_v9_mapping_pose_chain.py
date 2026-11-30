from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[2]
LIO_MAPPING = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/lio_sim_mujoco_mapping.yaml"
PGO_MAPPING = ROOT / "openflex_ws/src/openflex_thesis/openflex_thesis_mujoco/config/pgo_sim_mujoco_mapping.yaml"


def test_mapping_cloud_and_pgo_keyframes_share_wheel_odom_base_frame():
    lio = yaml.safe_load(LIO_MAPPING.read_text(encoding="utf-8"))
    pgo = yaml.safe_load(PGO_MAPPING.read_text(encoding="utf-8"))
    assert lio["body_frame"] == "base_link"
    assert lio["odom_topic"] == "/swerve_drive_controller/odom"
    assert pgo["cloud_topic"] == "/fastlio2/body_cloud"
    assert pgo["local_frame"] == "base_link"
    assert pgo["odom_topic"] == "/swerve_drive_controller/odom"
    assert lio["body_cloud_self_filter_enabled"] is True
