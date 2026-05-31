"""calib 단위테스트 — pure-python (ROS 무의존)."""
from __future__ import annotations

import math
from pathlib import Path

import pytest

from scout_reactor.calib import AxisCalib, ServoCalib, load_calib_or_default


def test_axis_identity():
    a = AxisCalib(sign=1, offset=0)
    assert a.desired_to_effective(0) == 0
    assert a.desired_to_effective(45) == 45
    assert a.desired_to_effective(-30) == -30


def test_axis_offset_only():
    a = AxisCalib(sign=1, offset=15)
    assert a.desired_to_effective(0) == 15
    assert a.desired_to_effective(30) == 45
    assert a.desired_to_effective(-15) == 0


def test_axis_sign_flip():
    a = AxisCalib(sign=-1, offset=0)
    assert a.desired_to_effective(30) == -30
    assert a.desired_to_effective(-45) == 45
    assert a.desired_to_effective(0) == 0


def test_axis_sign_plus_offset_tilt_calib():
    """실제 측정값: tilt sign=-1, offset=-90."""
    a = AxisCalib(sign=-1, offset=-90)
    assert a.desired_to_effective(0) == -90
    assert a.desired_to_effective(-30) == -60
    assert a.desired_to_effective(-90) == 0


def test_axis_round_trip():
    a = AxisCalib(sign=-1, offset=-90)
    for d in (-90, -60, -30, 0):
        eff = a.desired_to_effective(d)
        back = a.effective_to_desired(eff)
        assert math.isclose(back, d, abs_tol=0.5)


def test_servo_calib_default():
    c = ServoCalib.default()
    assert c.pan.sign == 1 and c.pan.offset == 0
    assert c.tilt.sign == 1 and c.tilt.offset == 0


def test_servo_calib_from_dict_actual():
    """현 실측값 (pan sign=+1/offset=+15, tilt sign=-1/offset=-90)."""
    c = ServoCalib.from_dict({
        'pan':  {'sign': 1, 'offset': 15, 'scale': 1.0},
        'tilt': {'sign': -1, 'offset': -90, 'scale': 1.0},
    })
    assert c.pan.desired_to_effective(0) == 15
    assert c.tilt.desired_to_effective(0) == -90
    assert c.pan.desired_to_effective(30) == 45


def test_load_calib_missing_file_fallback(tmp_path: Path):
    c = load_calib_or_default(tmp_path / 'nonexistent.yaml')
    assert c.pan.sign == 1 and c.pan.offset == 0


def test_load_calib_none_fallback():
    c = load_calib_or_default(None)
    assert c.pan.sign == 1 and c.pan.offset == 0


def test_load_calib_real_file(tmp_path: Path):
    yaml = pytest.importorskip('yaml')
    p = tmp_path / 'calib.yaml'
    p.write_text(yaml.safe_dump({
        'pan':  {'sign': 1, 'offset': 15, 'scale': 1.0},
        'tilt': {'sign': -1, 'offset': -90, 'scale': 1.0},
    }))
    c = load_calib_or_default(p)
    assert c.pan.offset == 15
    assert c.tilt.sign == -1 and c.tilt.offset == -90
