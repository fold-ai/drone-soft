"""Pixel-on-target contract for 1×1 m / 2–3 m UAS vs bird-sized (no ROS).

Matches cuas_core LockProofUasSize / LockProofBird and handover.yaml §2.6.
Apparent span: fx * size_m / range_m, fx = (imgsz/2) / tan(fov_az/2).
"""

from __future__ import annotations

import math
from pathlib import Path

YAML = Path(__file__).resolve().parents[1] / "config" / "handover.yaml"
RADIO_SIL = Path(__file__).resolve().parents[1] / "config" / "radio_sil.yaml"

# MVP strapdown GS RGB (handover.yaml)
FOV_AZ_RAD = 1.745
IMGSZ = 1280
PX_MIN_LOCK = 6.0
MIN_BOX_AREA_PX = 64.0  # LockAcceptance default


def fx_px(imgsz: int = IMGSZ, fov_az: float = FOV_AZ_RAD) -> float:
    return (0.5 * imgsz) / math.tan(0.5 * fov_az)


def apparent_span_px(size_m: float, range_m: float) -> float:
    return fx_px() * size_m / max(range_m, 1e-9)


def square_lock_ok(size_m: float, range_m: float) -> bool:
    span = apparent_span_px(size_m, range_m)
    return span >= PX_MIN_LOCK and (span * span) >= MIN_BOX_AREA_PX


def test_handover_yaml_gates():
    text = YAML.read_text(encoding="utf-8")
    assert "px_min_lock: 6" in text
    assert "class_bird_max: 0.30" in text
    assert "seeker_confirm_m: 3" in text
    assert "seeker_confirm_n: 5" in text
    assert "t_coast_uplink_abort_s: 2.0" in text
    radio = RADIO_SIL.read_text(encoding="utf-8")
    assert "delay_ms: 30.0" in radio
    assert "Not live Silvus" in radio


def test_one_meter_and_two_to_three_meter_accepted():
    assert square_lock_ok(1.0, 60.0)
    assert square_lock_ok(2.5, 80.0)
    assert square_lock_ok(3.0, 80.0)
    assert square_lock_ok(2.5, 150.0)


def test_one_meter_too_far_fails():
    assert not square_lock_ok(1.0, 250.0)


def test_bird_sized_rejected_at_lock_range():
    assert not square_lock_ok(0.25, 60.0)
    assert not square_lock_ok(0.40, 80.0)
