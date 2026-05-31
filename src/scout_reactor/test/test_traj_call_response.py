"""traj_call_response 단위테스트 — bearing parametric + clamp + safety gate."""
from __future__ import annotations

import math
import os

import pytest

# OMX_ROBOT=sim 강제 (test_trajectories_real.py 패턴) — sim 4축
os.environ.setdefault('OMX_ROBOT', 'sim')

from scout_reactor.trajectories_call import (
    clamp_bearing,
    traj_call_response,
    JOINT1_LIMIT_RAD,
)


VELOCITY_GATE_RAD_S = 2.5


def _max_velocity_per_joint(traj):
    """trajectory 의 각 joint 별 segment max velocity."""
    max_v = [0.0] * len(traj.joint_names)
    for i in range(1, len(traj.points)):
        p0, p1 = traj.points[i - 1], traj.points[i]
        t0 = p0.time_from_start.sec + p0.time_from_start.nanosec * 1e-9
        t1 = p1.time_from_start.sec + p1.time_from_start.nanosec * 1e-9
        dt = t1 - t0
        if dt <= 0:
            continue
        for j in range(len(traj.joint_names)):
            v = abs(p1.positions[j] - p0.positions[j]) / dt
            if v > max_v[j]:
                max_v[j] = v
    return max_v


# ── clamp_bearing ──────────────────────────────────────
@pytest.mark.parametrize('bearing,expected', [
    (0.0,  0.0),
    (0.5,  0.5),
    (1.2,  1.2),
    (1.5,  1.2),    # clamp
    (-0.5, -0.5),
    (-1.2, -1.2),
    (-1.5, -1.2),   # clamp
    (10.0, 1.2),
    (-10.0, -1.2),
])
def test_clamp_bearing(bearing, expected):
    assert clamp_bearing(bearing) == expected


# ── trajectory 구조 ────────────────────────────────────
def test_traj_basic_zero_bearing():
    t = traj_call_response(0.0)
    assert len(t.joint_names) == 4   # OMX_ROBOT=sim 가정
    assert t.joint_names[0] == 'joint1'
    assert len(t.points) == 8
    # 시작/종료 HOME (ROS msg 의 positions 는 array.array — list 로 변환 후 비교)
    assert list(t.points[0].positions) == [0.0, -1.0, 0.5, 0.5]
    assert list(t.points[-1].positions) == [0.0, -1.0, 0.5, 0.5]


# ── joint1 ∈ ±1.2 rad ─────────────────────────────────
@pytest.mark.parametrize('bearing', [-1.5, -1.2, -0.5, 0.0, 0.5, 1.2, 1.5, 3.14])
def test_joint1_within_limit(bearing):
    t = traj_call_response(bearing)
    for p in t.points:
        assert abs(p.positions[0]) <= JOINT1_LIMIT_RAD + 1e-9, \
            f'joint1={p.positions[0]} out of ±{JOINT1_LIMIT_RAD} for bearing={bearing}'


# ── velocity safety gate (모든 joint, 모든 bearing) ────
@pytest.mark.parametrize('bearing', [-1.5, -1.2, -0.5, 0.0, 0.5, 1.2, 1.5])
def test_velocity_within_safe_gate(bearing):
    t = traj_call_response(bearing)
    max_v = _max_velocity_per_joint(t)
    for j_idx, v in enumerate(max_v):
        assert v <= VELOCITY_GATE_RAD_S, \
            f'joint{j_idx+1} v={v:.2f} > gate {VELOCITY_GATE_RAD_S} for bearing={bearing}'


# ── joint1 이 실제로 bearing 으로 가는지 ─────────────────
@pytest.mark.parametrize('bearing,expected_j1', [
    (0.0, 0.0),
    (0.5, 0.5),
    (-0.7, -0.7),
    (1.5, 1.2),     # clamp 적용
    (-1.5, -1.2),
])
def test_joint1_reaches_bearing(bearing, expected_j1):
    t = traj_call_response(bearing)
    # LOOK_MID 와 NOD 자세에서 joint1 == bearing (또는 clamp 된 값)
    look_mid_idx = 1  # points[1] = LOOK_MID @ 1.4s
    assert math.isclose(t.points[look_mid_idx].positions[0], expected_j1, abs_tol=1e-6)


# ── HOME 시작 → HOME 종료 (chain 안전) ─────────────────
def test_starts_and_ends_at_home():
    t = traj_call_response(0.7)
    HOME_4 = [0.0, -1.0, 0.5, 0.5]
    assert list(t.points[0].positions) == HOME_4
    assert list(t.points[-1].positions) == HOME_4
