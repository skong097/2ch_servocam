"""call_perception — scout_cam 영상에서 손든 사람 lock-on + bearing 산출.

ROS 무의존 pure-python (mediapipe + numpy 의존). ROS 노드는 별 wrapper
(call_detector_node) 가 영상/servo_state subscribe → tick() 호출 → 결과로
servo cmd + event publish.

상태머신 (spec §7.1):
  ENABLE=true → SEARCHING → TRACKING ⟷ (raised-hand lost N frames) → SEARCHING
                                    ↘ (오차<tol × hold_frames) → LOCKED
  LOCKED → /call/event 1회 발행 → COOLDOWN → (cooldown_sec) → SEARCHING
  LOCKED → (hand lost) → SEARCHING
  ENABLE=false → STOPPED (servo cmd 미발행)

state 별 servo cmd:
  SEARCHING : 좌우 sweep (search_sweep_cmd)
  TRACKING  : wrist 중심 P-control (compute_servo_command)
  LOCKED    : 위치 hold
  COOLDOWN  : 위치 hold
  STOPPED   : cmd 미발행

순수 함수 (test 가능):
  preprocess_image, classify_hand_raise, compute_servo_command,
  is_locked, bearing_from_servo, search_sweep_cmd

스테이트풀:
  CallPerception(params).tick(image, servo_state, t_now, enable) → CallPerceptionResult
"""
from __future__ import annotations

import enum
import math
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any


# ── state enum ─────────────────────────────────────────
class State(enum.Enum):
    SEARCHING = 'searching'
    TRACKING = 'tracking'
    LOCKED = 'locked'
    COOLDOWN = 'cooldown'
    STOPPED = 'stopped'


# ── params dataclass ───────────────────────────────────
@dataclass
class PerceptionParams:
    # 영상/마운트
    mount_inverted: bool = False     # True → 180° 회전 (상하+좌우 동시)
    mirror_horizontal: bool = False  # True → 좌우 반전 (selfie mirror)

    # 카메라 시야각 (FOV) — 실측 후 보정
    fov_h_deg: float = 60.0
    fov_v_deg: float = 45.0

    # P-control gain (정규화 오차 → servo 각도 변화량 deg)
    kp_pan: float = 0.4
    kp_tilt: float = 0.3

    # lock-on 판정
    lock_tolerance_deg: float = 2.0
    lock_hold_frames: int = 5

    # raised-hand lost 판정
    hold_lost_frames: int = 15      # ≈ 0.5s @ 30fps

    # gesture classify
    up_threshold: float = 0.4       # wrist_y_norm < 이 값이면 "위"

    # SEARCH sweep
    search_pan_amplitude_deg: float = 60.0
    search_period_sec: float = 8.0
    search_tilt_center_deg: float = 0.0

    # cooldown (event 재발행 간격)
    cooldown_sec: float = 5.0

    # 좌표계 변환 (cmd 출력 단계에서 ROS 노드가 적용 — 본 모듈은 deg 단위로 처리)
    # bearing 계산 시 yaw_offset 만 본 모듈에서 (joint1 frame 변환)
    pan_sign: int = 1
    tilt_sign: int = 1
    yaw_offset_rad: float = 0.0


# ── 결과 dataclass ─────────────────────────────────────
@dataclass
class ServoCmdDeg:
    pan_deg: float
    tilt_deg: float


@dataclass
class CallEvent:
    bearing_rad: float
    tilt_rad: float
    confidence: float
    lock_duration_ms: float


@dataclass
class CallPerceptionResult:
    state: State
    cmd: ServoCmdDeg | None = None    # state 가 STOPPED 면 None
    event: CallEvent | None = None    # LOCKED 진입 tick 만 채움
    debug: dict[str, Any] = field(default_factory=dict)


# ── 순수 helper 함수 ──────────────────────────────────

def preprocess_image(image, mount_inverted: bool, mirror_horizontal: bool = False):
    """입력 영상에 보정 적용.

    적용 순서: mount_inverted (180° 회전) → mirror_horizontal (좌우 반전).
    둘 다 False 면 그대로 반환. image 는 ndarray 또는 None.
    """
    if image is None:
        return image
    if not mount_inverted and not mirror_horizontal:
        return image
    try:
        import cv2
        out = image
        if mount_inverted:
            out = cv2.rotate(out, cv2.ROTATE_180)
        if mirror_horizontal:
            out = cv2.flip(out, 1)   # 1 = horizontal flip (좌우)
        return out
    except ImportError:
        try:
            import numpy as np
            out = image
            if mount_inverted:
                out = np.flip(np.flip(out, 0), 1).copy()
            if mirror_horizontal:
                out = np.flip(out, 1).copy()
            return out
        except ImportError:
            return image


def classify_hand_raise(
    gesture_name: str | None,
    wrist_y_norm: float,
    wave_active: bool,
    up_threshold: float = 0.4,
) -> bool:
    """손든 상태 판정.

    조건 (OR):
      - gesture 가 Open_Palm 인데 wrist_y_norm < up_threshold (위로 올림)
      - wave active (좌우 흔듦 — 위치 무관)
    """
    if wave_active:
        return True
    if gesture_name == 'Open_Palm' and wrist_y_norm < up_threshold:
        return True
    return False


def compute_servo_command(
    wrist_x_norm: float,
    wrist_y_norm: float,
    cur_pan_deg: float,
    cur_tilt_deg: float,
    fov_h_deg: float,
    fov_v_deg: float,
    kp_pan: float,
    kp_tilt: float,
    pan_limit_deg: float = 90.0,
    tilt_limit_deg: float = 90.0,
) -> tuple[float, float]:
    """현재 servo 각도 + wrist 정규화 좌표 → 다음 servo cmd (deg).

    중심 정렬 P-control. 정규화 오차 (-0.5..+0.5) × FOV → 절대 각도 변화량 deg.
    좌표계 convention:
      - wrist_x_norm: 0=좌측, 1=우측. err = (x - 0.5)
        → +err → 카메라가 더 우측을 봐야 → cmd_pan = cur + kp * err * fov_h
      - wrist_y_norm: 0=위, 1=아래. err = (y - 0.5)
        → +err → 카메라가 더 아래를 봐야 → cmd_tilt = cur - kp * err * fov_v
        (tilt 부호는 마운트 convention. 본 함수는 "위로 올림 = +" 정의)
    """
    err_pan = wrist_x_norm - 0.5
    err_tilt = wrist_y_norm - 0.5
    cmd_pan = cur_pan_deg + kp_pan * err_pan * fov_h_deg
    cmd_tilt = cur_tilt_deg - kp_tilt * err_tilt * fov_v_deg
    cmd_pan = max(-pan_limit_deg, min(pan_limit_deg, cmd_pan))
    cmd_tilt = max(-tilt_limit_deg, min(tilt_limit_deg, cmd_tilt))
    return cmd_pan, cmd_tilt


def is_locked(
    err_history: list[float] | deque[float],
    tolerance_deg: float,
    hold_frames: int,
) -> bool:
    """오차 history 의 마지막 hold_frames 개가 모두 tolerance 이내면 True."""
    if len(err_history) < hold_frames:
        return False
    recent = list(err_history)[-hold_frames:]
    return all(abs(e) <= tolerance_deg for e in recent)


def bearing_from_servo(
    pan_deg: float,
    pan_sign: int,
    yaw_offset_rad: float,
) -> float:
    """servo pan (deg) → OMX frame 의 bearing (rad).

    bearing = (pan_deg * pan_sign) → rad → - yaw_offset_rad
    """
    bearing_in_scout_frame_rad = math.radians(pan_deg * pan_sign)
    return bearing_in_scout_frame_rad - yaw_offset_rad


def search_sweep_cmd(
    t_phase_sec: float,
    amplitude_deg: float,
    period_sec: float,
    tilt_center_deg: float = 0.0,
) -> tuple[float, float]:
    """좌우 sweep 명령. sin(2π t / period) × amplitude.

    SEARCHING state 진입 후 경과 시간 (t_phase_sec) 을 인자로 받음.
    """
    if period_sec <= 0:
        return 0.0, tilt_center_deg
    omega = 2.0 * math.pi / period_sec
    cmd_pan = amplitude_deg * math.sin(omega * t_phase_sec)
    return cmd_pan, tilt_center_deg


# ── FSM 클래스 ────────────────────────────────────────
class CallPerception:
    """scout_cam 영상 한 frame + servo state 받아 다음 servo cmd + lock-on event 산출.

    mediapipe HandLandmarker / GestureRecognizer 는 detector 가 추출한 결과를
    HandDetection 으로 받음 (본 클래스는 mediapipe 의존 X — wrapper 측 책임).
    이 분리로 단위테스트가 mediapipe 없이 가능.
    """

    def __init__(self, params: PerceptionParams | None = None):
        self.params = params or PerceptionParams()
        self.state: State = State.STOPPED
        self._err_pan_history: deque[float] = deque(maxlen=64)
        self._err_tilt_history: deque[float] = deque(maxlen=64)
        self._lost_count: int = 0
        self._cooldown_end_t: float = 0.0
        self._search_start_t: float = 0.0
        self._tracking_start_t: float = 0.0

    def tick(
        self,
        hand_detection: 'HandDetection | None',
        servo_state_deg: ServoCmdDeg,
        t_now: float,
        enable: bool = True,
    ) -> CallPerceptionResult:
        """한 tick 진행. hand_detection 이 None 이면 손 미감지 frame."""
        p = self.params

        # ENABLE/DISABLE 처리
        if not enable:
            self.state = State.STOPPED
            return CallPerceptionResult(state=State.STOPPED, cmd=None)

        if self.state == State.STOPPED:
            # enable 복귀 → SEARCHING
            self.state = State.SEARCHING
            self._search_start_t = t_now
            self._lost_count = 0

        # raised-hand 여부
        raised = False
        if hand_detection is not None:
            raised = classify_hand_raise(
                gesture_name=hand_detection.gesture_name,
                wrist_y_norm=hand_detection.wrist_y_norm,
                wave_active=hand_detection.wave_active,
                up_threshold=p.up_threshold,
            )

        # ── 상태별 처리 ────────────────────────────────────
        if self.state == State.SEARCHING:
            if raised:
                self.state = State.TRACKING
                self._tracking_start_t = t_now
                self._err_pan_history.clear()
                self._err_tilt_history.clear()
                # TRACKING tick 으로 fall through (다음 if)

        if self.state == State.TRACKING:
            if hand_detection is None or not raised:
                self._lost_count += 1
                if self._lost_count >= p.hold_lost_frames:
                    self.state = State.SEARCHING
                    self._search_start_t = t_now
                    self._lost_count = 0
                    # SEARCHING tick 으로 fall through
                else:
                    # 아직 lost confirm 안 됨 — 위치 hold
                    return CallPerceptionResult(state=State.TRACKING,
                                                cmd=servo_state_deg)
            else:
                self._lost_count = 0
                # P-control
                cmd_pan, cmd_tilt = compute_servo_command(
                    wrist_x_norm=hand_detection.wrist_x_norm,
                    wrist_y_norm=hand_detection.wrist_y_norm,
                    cur_pan_deg=servo_state_deg.pan_deg,
                    cur_tilt_deg=servo_state_deg.tilt_deg,
                    fov_h_deg=p.fov_h_deg, fov_v_deg=p.fov_v_deg,
                    kp_pan=p.kp_pan, kp_tilt=p.kp_tilt,
                )
                # 오차 history (servo state 기준 — 정렬 수렴 판정)
                err_pan_deg = (hand_detection.wrist_x_norm - 0.5) * p.fov_h_deg
                err_tilt_deg = (hand_detection.wrist_y_norm - 0.5) * p.fov_v_deg
                self._err_pan_history.append(err_pan_deg)
                self._err_tilt_history.append(err_tilt_deg)
                if (is_locked(self._err_pan_history, p.lock_tolerance_deg, p.lock_hold_frames)
                        and is_locked(self._err_tilt_history, p.lock_tolerance_deg, p.lock_hold_frames)):
                    # LOCKED 진입 + event 발행
                    self.state = State.LOCKED
                    bearing = bearing_from_servo(
                        servo_state_deg.pan_deg, p.pan_sign, p.yaw_offset_rad)
                    tilt_rad = math.radians(servo_state_deg.tilt_deg * p.tilt_sign)
                    lock_dur_ms = (t_now - self._tracking_start_t) * 1000.0
                    conf = hand_detection.confidence
                    event = CallEvent(
                        bearing_rad=bearing, tilt_rad=tilt_rad,
                        confidence=conf, lock_duration_ms=lock_dur_ms)
                    self._cooldown_end_t = t_now + p.cooldown_sec
                    return CallPerceptionResult(
                        state=State.LOCKED,
                        cmd=ServoCmdDeg(servo_state_deg.pan_deg, servo_state_deg.tilt_deg),
                        event=event,
                    )
                return CallPerceptionResult(state=State.TRACKING,
                                            cmd=ServoCmdDeg(cmd_pan, cmd_tilt))

        if self.state == State.LOCKED:
            if not raised:
                self.state = State.SEARCHING
                self._search_start_t = t_now
                self._lost_count = 0
            else:
                return CallPerceptionResult(state=State.LOCKED, cmd=servo_state_deg)

        if self.state == State.COOLDOWN:
            if t_now >= self._cooldown_end_t and not raised:
                self.state = State.SEARCHING
                self._search_start_t = t_now
                self._lost_count = 0
            else:
                return CallPerceptionResult(state=State.COOLDOWN, cmd=servo_state_deg)

        # SEARCHING (또는 fall-through 후)
        cmd_pan, cmd_tilt = search_sweep_cmd(
            t_phase_sec=t_now - self._search_start_t,
            amplitude_deg=p.search_pan_amplitude_deg,
            period_sec=p.search_period_sec,
            tilt_center_deg=p.search_tilt_center_deg,
        )
        return CallPerceptionResult(state=State.SEARCHING,
                                    cmd=ServoCmdDeg(cmd_pan, cmd_tilt))


# ── HandDetection (wrapper 가 채워서 tick 에 전달) ─────
@dataclass
class HandDetection:
    """mediapipe HandLandmarker/GestureRecognizer 결과 요약 — wrapper 가 변환."""
    wrist_x_norm: float       # 0=좌, 1=우
    wrist_y_norm: float       # 0=위, 1=아래
    gesture_name: str | None  # 'Open_Palm' 등
    confidence: float
    wave_active: bool         # WaveDetector 결과
