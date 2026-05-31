"""scout_serial 단위테스트 — pure-python, fake serial 없이 함수 직접."""
from __future__ import annotations

from scout_reactor.scout_serial import (
    ServoCmd,
    ServoState,
    build_cmd_line,
    build_reset_line,
    parse_line,
)


def test_build_cmd_zero():
    assert build_cmd_line(ServoCmd(0, 0)) == b'P0,T0\n'


def test_build_cmd_signs():
    assert build_cmd_line(ServoCmd(45, -10)) == b'P45,T-10\n'
    assert build_cmd_line(ServoCmd(-90, 90)) == b'P-90,T90\n'


def test_build_cmd_truncates_float():
    # Arduino 는 int 만 받음 — float 들어와도 int 캐스팅
    assert build_cmd_line(ServoCmd(15.7, -10.2)) == b'P15,T-10\n'


def test_build_reset_line():
    assert build_reset_line() == b'R\n'


def test_parse_boot():
    assert parse_line('B') == 'B'
    assert parse_line('B\r\n') == 'B'      # CRLF strip


def test_parse_state_normal():
    assert parse_line('S15,-10') == ServoState(15, -10)
    assert parse_line('S0,0\r\n') == ServoState(0, 0)
    assert parse_line('S-90,90') == ServoState(-90, 90)


def test_parse_empty_or_none():
    assert parse_line('') is None
    assert parse_line('   ') is None
    assert parse_line('\r\n') is None


def test_parse_garbage():
    assert parse_line('hello') is None
    assert parse_line('P15,T-10') is None      # cmd echo? — 우리는 S 만 처리
    assert parse_line('S15') is None           # comma 없음
    assert parse_line('S15,abc') is None       # int parse fail
    assert parse_line('S15,10,99') is None     # 3 fields


def test_round_trip():
    # PC → Arduino → PC 의 의미적 round-trip
    cmd = ServoCmd(45, -20)
    line = build_cmd_line(cmd)
    # Arduino 가 즉시 echo 한다고 가정 (실제론 1°/loop ramp 하지만 endpoint 검증)
    echo_line = f'S{cmd.pan_deg},{cmd.tilt_deg}'
    parsed = parse_line(echo_line)
    assert isinstance(parsed, ServoState)
    assert (parsed.pan_deg, parsed.tilt_deg) == (cmd.pan_deg, cmd.tilt_deg)
