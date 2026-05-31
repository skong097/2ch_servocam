"""CALL_RESPONSE trajectory factory — bearing 방향으로 joint1 회전 + NOD ×2 + HOME.

omx_reactor.trajectories 의 helper (_point, _traj, JOINT_NAMES, HOME) 재사용.
real 모드 (OMX_ROBOT=real) 시 joint5=0 auto-padding 은 omx_reactor 의 _point() 가 책임.

Safety:
  - joint1 ∈ ±1.2 rad clamp (omx_reactor 의 다른 모션과 동일)
  - velocity peak ≈ 2.0 rad/s (≤ 2.5 rad/s 안전 게이트)
  - 시작/종료 HOME — chain 시 velocity = 0 경계

Trajectory shape (총 ~4.3s):
  0.0  HOME
  0.4  HOME (settle)
  1.4  LOOK_MID = [j1=bearing, -1.0, 0.5, 0.5] (joint1 회전 + 정자세)
  1.9  NOD_DN  = [j1, -1.0, 0.5, 1.0]
  2.4  NOD_UP  = [j1, -1.0, 0.5, 0.0]
  2.9  NOD_DN
  3.4  NOD_UP
  3.8  LOOK_MID
  4.3  HOME
"""
from __future__ import annotations

from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# omx_reactor 의 helper 재사용 — 같은 colcon workspace 라 import 가능
from omx_reactor.trajectories import _point, _traj, HOME  # noqa: F401

JOINT1_LIMIT_RAD = 1.2


def shift_joint1(traj: JointTrajectory, delta_rad: float) -> JointTrajectory:
    """trajectory 의 모든 point 의 joint1 을 delta_rad 만큼 shift (± clamp).

    omx_reactor 의 reaction motion (HANDS_UP_WAVE, NOD 등) 은 joint1=0 또는
    ±0.x 의 base 위치 사용. 그 motion 을 bearing 방향으로 옮긴 변형.
    """
    out = JointTrajectory()
    out.joint_names = list(traj.joint_names)
    new_points = []
    for p in traj.points:
        new_p = JointTrajectoryPoint()
        positions = list(p.positions)
        positions[0] = max(-JOINT1_LIMIT_RAD,
                           min(JOINT1_LIMIT_RAD, positions[0] + delta_rad))
        new_p.positions = positions
        # time_from_start 복사
        new_p.time_from_start = Duration(
            sec=p.time_from_start.sec,
            nanosec=p.time_from_start.nanosec,
        )
        new_points.append(new_p)
    out.points = new_points
    return out


def clamp_bearing(bearing_rad: float, limit: float = JOINT1_LIMIT_RAD) -> float:
    """joint1 한계 ±limit 안으로 자른 값."""
    return max(-limit, min(limit, bearing_rad))


def traj_call_response(bearing_rad: float) -> JointTrajectory:
    """bearing 방향으로 회전 후 NOD ×2. ±1.2 rad clamp 적용."""
    j1 = clamp_bearing(bearing_rad)
    LOOK_MID = [j1, -1.0, 0.5, 0.5]
    NOD_DN   = [j1, -1.0, 0.5, 1.0]
    NOD_UP   = [j1, -1.0, 0.5, 0.0]
    return _traj([
        _point(HOME,     0.4),
        _point(LOOK_MID, 1.4),    # 회전 + 정자세
        _point(NOD_DN,   1.9),
        _point(NOD_UP,   2.4),
        _point(NOD_DN,   2.9),
        _point(NOD_UP,   3.4),
        _point(LOOK_MID, 3.8),
        _point(HOME,     4.3),
    ])
