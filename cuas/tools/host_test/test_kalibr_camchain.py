"""SIL camchain is Kalibr-shaped and explicitly not a measured bag."""

from __future__ import annotations

from pathlib import Path

YAML = (
    Path(__file__).resolve().parents[2]
    / "src"
    / "cuas_core"
    / "config"
    / "camchain-imucam-sil.yaml"
)
DOC = Path(__file__).resolve().parents[2] / "docs" / "kalibr-sil-placeholder.md"


def test_sil_yaml_is_kalibr_shaped_and_unmeasured():
    text = YAML.read_text(encoding="utf-8")
    assert "T_cam_imu:" in text
    assert "timeshift_cam_imu: 0.0" in text
    assert "intrinsics:" in text
    assert "camera_model: pinhole" in text
    assert "measured: false" in text
    assert "cannot run kalibr_calibrate_imu_camera" in text
    assert "Cannot run real Kalibr without a camera" in text
    # Documented FRD → optical, not identity.
    assert "- [0.0, 1.0, 0.0, 0.0]" in text
    assert "- [1.0, 0.0, 0.0, -0.05]" in text


def test_placeholder_doc_says_no_camera():
    text = DOC.read_text(encoding="utf-8")
    assert "no camera" in text.lower()
    assert "not a calibration" in text.lower()


if __name__ == "__main__":
    test_sil_yaml_is_kalibr_shaped_and_unmeasured()
    test_placeholder_doc_says_no_camera()
    print("kalibr_camchain_yaml ok")
