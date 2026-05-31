"""scout_servo Arduino 와의 시리얼 프로토콜 — 순수 함수 (ROS / pyserial 무의존).

프로토콜 (115200 8N1, 라인 단위 ASCII):
  PC → Arduino:
    "P<int>,T<int>\\n"   목표 각도 (deg, 정수, -90..+90 sketch clamp)
    "R\\n"               목표를 (0, 0) 으로 리셋
  Arduino → PC:
    "S<int>,<int>\\n"    현재 추정 각도 echo (50Hz)
    "B\\n"               boot/ready (setup 직후 1회)

scout_servo_node 가 본 모듈의 함수만 사용 — pyserial 호출은 노드가 책임.
"""
from __future__ import annotations

from typing import NamedTuple


class ServoCmd(NamedTuple):
    pan_deg: int
    tilt_deg: int


class ServoState(NamedTuple):
    pan_deg: int
    tilt_deg: int


def build_cmd_line(cmd: ServoCmd) -> bytes:
    """ServoCmd → b'P<int>,T<int>\\n'. clamp 는 Arduino sketch 가 책임."""
    return f'P{int(cmd.pan_deg)},T{int(cmd.tilt_deg)}\n'.encode()


def build_reset_line() -> bytes:
    """목표를 (0, 0) 으로 리셋."""
    return b'R\n'


def parse_line(line: str) -> ServoState | str | None:
    """Arduino → PC 한 줄 parse.

    반환:
      - ServoState     : 'S<int>,<int>' 라인
      - 'B'            : boot/ready 라인 (보내기 직후 1회)
      - None           : 빈 줄 / 형식 미일치 (무시)
    """
    s = line.strip()
    if not s:
        return None
    if s == 'B':
        return 'B'
    if s[0] != 'S':
        return None
    try:
        body = s[1:].split(',')
        if len(body) != 2:
            return None
        return ServoState(pan_deg=int(body[0]), tilt_deg=int(body[1]))
    except (ValueError, IndexError):
        return None
