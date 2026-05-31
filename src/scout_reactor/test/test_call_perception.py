"""call_perception 단위테스트 — pure helpers + FSM (mediapipe 없이)."""
from __future__ import annotations

import math
from collections import deque

import pytest

from scout_reactor.call_perception import (
    CallEvent,
    CallPerception,
    HandDetection,
    PerceptionParams,
    ServoCmdDeg,
    State,
    bearing_from_servo,
    classify_hand_raise,
    compute_servo_command,
    is_locked,
    preprocess_image,
    search_sweep_cmd,
)


# ── classify_hand_raise ────────────────────────────────
def test_classify_open_palm_up():
    assert classify_hand_raise('Open_Palm', wrist_y_norm=0.2, wave_active=False) is True


def test_classify_open_palm_mid_no_wave():
    # Open_Palm 인데 위 아님, wave 도 없음 → False
    assert classify_hand_raise('Open_Palm', wrist_y_norm=0.6, wave_active=False) is False


def test_classify_wave_anywhere():
    # wave 가 있으면 위치 무관 True
    assert classify_hand_raise(None, wrist_y_norm=0.8, wave_active=True) is True


def test_classify_none():
    assert classify_hand_raise(None, wrist_y_norm=0.1, wave_active=False) is False


def test_classify_other_gesture_up():
    # Closed_Fist 라도 wave 없으면 False
    assert classify_hand_raise('Closed_Fist', wrist_y_norm=0.1, wave_active=False) is False


# ── compute_servo_command ──────────────────────────────
def test_servo_cmd_centered_no_change():
    cmd_pan, cmd_tilt = compute_servo_command(
        0.5, 0.5, 10.0, -5.0, fov_h_deg=60, fov_v_deg=45,
        kp_pan=0.4, kp_tilt=0.3)
    assert math.isclose(cmd_pan, 10.0)
    assert math.isclose(cmd_tilt, -5.0)


def test_servo_cmd_right_increases_pan():
    # wrist 가 우측 (x>0.5) → cmd_pan 증가
    cmd_pan, _ = compute_servo_command(
        0.8, 0.5, 0.0, 0.0, fov_h_deg=60, fov_v_deg=45,
        kp_pan=0.4, kp_tilt=0.3)
    assert cmd_pan > 0


def test_servo_cmd_top_increases_tilt():
    # wrist 가 위 (y<0.5) → cmd_tilt 증가 (위로 올림)
    _, cmd_tilt = compute_servo_command(
        0.5, 0.2, 0.0, 0.0, fov_h_deg=60, fov_v_deg=45,
        kp_pan=0.4, kp_tilt=0.3)
    assert cmd_tilt > 0


def test_servo_cmd_clamp():
    cmd_pan, _ = compute_servo_command(
        1.0, 0.5, 89.0, 0.0, fov_h_deg=180, fov_v_deg=45,
        kp_pan=1.0, kp_tilt=1.0, pan_limit_deg=90.0)
    assert cmd_pan == 90.0


# ── is_locked ──────────────────────────────────────────
def test_is_locked_insufficient_history():
    assert is_locked([0.1, 0.2], tolerance_deg=2.0, hold_frames=5) is False


def test_is_locked_all_within_tolerance():
    h = [0.5, -0.3, 0.1, 0.2, -0.4]
    assert is_locked(h, tolerance_deg=2.0, hold_frames=5) is True


def test_is_locked_one_exceeds():
    h = [0.5, -0.3, 5.0, 0.2, -0.4]   # 3rd exceeds
    assert is_locked(h, tolerance_deg=2.0, hold_frames=5) is False


def test_is_locked_deque():
    h = deque([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])
    # 최근 3개만 검사
    assert is_locked(h, tolerance_deg=1.0, hold_frames=3) is True
    assert is_locked(h, tolerance_deg=0.4, hold_frames=3) is False  # 0.5 > 0.4


# ── bearing_from_servo ─────────────────────────────────
def test_bearing_zero():
    assert math.isclose(bearing_from_servo(0, pan_sign=1, yaw_offset_rad=0.0), 0.0)


def test_bearing_45():
    b = bearing_from_servo(45, pan_sign=1, yaw_offset_rad=0.0)
    assert math.isclose(b, math.pi / 4)


def test_bearing_sign_flip():
    b = bearing_from_servo(45, pan_sign=-1, yaw_offset_rad=0.0)
    assert math.isclose(b, -math.pi / 4)


def test_bearing_with_yaw_offset():
    # Stage 2: vicpinky 좌측 마운트 (yaw_offset=π/2)
    b = bearing_from_servo(0, pan_sign=1, yaw_offset_rad=math.pi / 2)
    assert math.isclose(b, -math.pi / 2)


# ── search_sweep_cmd ───────────────────────────────────
def test_sweep_zero_phase():
    cmd_pan, cmd_tilt = search_sweep_cmd(0.0, amplitude_deg=60, period_sec=8.0)
    assert math.isclose(cmd_pan, 0.0, abs_tol=1e-9)
    assert math.isclose(cmd_tilt, 0.0)


def test_sweep_quarter_period_max():
    # period/4 = sin(π/2) = 1 → 최대 amplitude
    cmd_pan, _ = search_sweep_cmd(2.0, amplitude_deg=60, period_sec=8.0)
    assert math.isclose(cmd_pan, 60.0, abs_tol=1e-9)


def test_sweep_half_period_zero():
    cmd_pan, _ = search_sweep_cmd(4.0, amplitude_deg=60, period_sec=8.0)
    assert math.isclose(cmd_pan, 0.0, abs_tol=1e-9)


def test_sweep_invalid_period():
    cmd_pan, cmd_tilt = search_sweep_cmd(5.0, amplitude_deg=60, period_sec=0)
    assert (cmd_pan, cmd_tilt) == (0.0, 0.0)


# ── preprocess_image ───────────────────────────────────
def test_preprocess_no_invert_passthrough():
    # mount_inverted=False → 입력 그대로
    sentinel = object()
    assert preprocess_image(sentinel, mount_inverted=False) is sentinel


def test_preprocess_none_image():
    assert preprocess_image(None, mount_inverted=True) is None


def test_preprocess_numpy_fallback():
    np = pytest.importorskip('numpy')
    img = np.array([[1, 2, 3], [4, 5, 6], [7, 8, 9]])
    out = preprocess_image(img, mount_inverted=True)
    # 180° 회전 → 첫번째 행/열 끝값이 마지막 위치
    assert out[0, 0] == 9
    assert out[-1, -1] == 1


# ── CallPerception FSM ─────────────────────────────────
def _hd(x=0.5, y=0.5, gesture='Open_Palm', wave=False, conf=0.9):
    return HandDetection(x, y, gesture, conf, wave)


def test_fsm_starts_stopped():
    p = CallPerception()
    assert p.state == State.STOPPED


def test_fsm_enable_enters_searching():
    p = CallPerception(PerceptionParams(search_period_sec=8.0,
                                        search_pan_amplitude_deg=60))
    r = p.tick(None, ServoCmdDeg(0, 0), t_now=0.0, enable=True)
    assert r.state == State.SEARCHING
    assert r.cmd is not None
    # sweep 시작은 sin(0)=0
    assert math.isclose(r.cmd.pan_deg, 0.0, abs_tol=1e-9)


def test_fsm_disable_returns_stopped():
    p = CallPerception()
    p.tick(None, ServoCmdDeg(0, 0), t_now=0.0, enable=True)   # → SEARCHING
    r = p.tick(None, ServoCmdDeg(0, 0), t_now=0.1, enable=False)
    assert r.state == State.STOPPED
    assert r.cmd is None


def test_fsm_raised_hand_enters_tracking():
    p = CallPerception()
    p.tick(None, ServoCmdDeg(0, 0), t_now=0.0)  # SEARCHING
    r = p.tick(_hd(x=0.6, y=0.2), ServoCmdDeg(0, 0), t_now=0.1)
    # raised → TRACKING + P-control cmd
    assert r.state == State.TRACKING
    assert r.cmd is not None
    assert r.event is None


def test_fsm_lock_on_publishes_event():
    p = CallPerception(PerceptionParams(
        lock_tolerance_deg=10.0, lock_hold_frames=3, fov_h_deg=60, fov_v_deg=45,
    ))
    p.tick(None, ServoCmdDeg(0, 0), t_now=0.0)  # SEARCHING
    # wave=True 로 raised 강제, 손 중앙(0.5, 0.5)이라 오차 0 → 빠른 lock
    # event 는 LOCKED 진입 첫 tick 에만 채워짐 → 발견 시 capture
    event_seen = None
    for i in range(8):
        r = p.tick(_hd(x=0.5, y=0.5, wave=True), ServoCmdDeg(0, 0),
                   t_now=0.1 + i * 0.05)
        if r.event is not None:
            event_seen = r.event
            assert r.state == State.LOCKED
            break
    assert event_seen is not None, 'LOCKED 진입 + event 미발행'
    assert math.isclose(event_seen.bearing_rad, 0.0, abs_tol=1e-6)


def test_fsm_hand_lost_returns_to_searching():
    p = CallPerception(PerceptionParams(hold_lost_frames=3))
    p.tick(None, ServoCmdDeg(0, 0), t_now=0.0)
    p.tick(_hd(x=0.4, y=0.3), ServoCmdDeg(0, 0), t_now=0.1)   # TRACKING
    # 손 사라짐 — 3 tick 연속
    p.tick(None, ServoCmdDeg(0, 0), t_now=0.15)
    p.tick(None, ServoCmdDeg(0, 0), t_now=0.2)
    r = p.tick(None, ServoCmdDeg(0, 0), t_now=0.25)
    # hold_lost_frames 충족 → SEARCHING
    assert r.state == State.SEARCHING


def test_fsm_bearing_uses_servo_pan_at_lock():
    """LOCKED 시점의 servo pan 이 bearing 으로 산출되는지."""
    p = CallPerception(PerceptionParams(
        lock_tolerance_deg=10.0, lock_hold_frames=3, pan_sign=1, yaw_offset_rad=0.0,
    ))
    p.tick(None, ServoCmdDeg(0, 0), t_now=0.0)
    event_seen = None
    for i in range(8):
        r = p.tick(_hd(x=0.5, y=0.5, wave=True), ServoCmdDeg(30.0, 0.0),
                   t_now=0.1 + i * 0.05)
        if r.event is not None:
            event_seen = r.event
            break
    assert event_seen is not None
    assert math.isclose(event_seen.bearing_rad, math.radians(30.0))
