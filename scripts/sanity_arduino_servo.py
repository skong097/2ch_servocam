#!/usr/bin/env python3
# PYTHON_ARGCOMPLETE_OK
"""scout_servo.ino 업로드 검증 — 서보 배선 전후 모두 사용 가능.

Arduino 의 시리얼 echo (`S<pan>,<tilt>` 라인) 가 목표값으로 1°/loop ramp
하는지 확인. 서보가 배선되어 있으면 그쪽도 같이 회전한다.

사용 예:
  python3 scripts/sanity_arduino_servo.py
  python3 scripts/sanity_arduino_servo.py --port /dev/serial/by-id/usb-Arduino__www.arduino.cc__Arduino_Uno_*-if00 --pan 60
  python3 scripts/sanity_arduino_servo.py --raw           # 디버그: 전체 raw dump
  python3 scripts/sanity_arduino_servo.py --no-auto-reset # DTR 안 건드림 (이미 stty -hupcl 한 경우)
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

try:
    import serial  # pyserial
except ImportError:
    sys.exit("pyserial 미설치 — `sudo apt install -y python3-serial` 또는 `pip install pyserial`")

try:
    import argcomplete  # optional, tab completion
except ImportError:
    argcomplete = None

try:
    import yaml  # pyyaml — calib YAML 로드용 (없어도 동작)
except ImportError:
    yaml = None

# scout_reactor 프로젝트 루트 기준 default config 경로
_DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / 'config' / 'scout_servo_calib.yaml'


def _load_calib(path: Path) -> dict:
    """calib YAML 로드. 파일 없거나 pyyaml 미설치 시 빈 dict."""
    if yaml is None or not path.exists():
        return {}
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        return data
    except Exception as e:
        print(f'  ⚠ calib 로드 실패 ({path}): {e} — default 사용')
        return {}


def _read_lines(s: 'serial.Serial', n: int) -> list[str]:
    out = []
    for _ in range(n):
        line = s.readline().decode(errors='replace').strip()
        if line:
            out.append(line)
    return out


def _open_serial(port: str, baud: int, no_auto_reset: bool) -> 'serial.Serial':
    """Auto-reset (DTR pulse) 를 가능하면 막아서 open. Arduino Uno 가 매 open 마다
    리셋되는 것을 방지 — 리셋되면 tgt 값이 초기화돼 명령이 무시되는 것처럼 보임.
    """
    if no_auto_reset:
        s = serial.Serial()
        s.port = port
        s.baudrate = baud
        s.timeout = 1
        s.dtr = False        # open 전에 DTR LOW 로 설정 → reset pulse 회피
        s.rts = False
        s.open()
    else:
        s = serial.Serial(port, baud, timeout=1)
    return s


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        '--port',
        default='/dev/serial/by-id/usb-Arduino__www.arduino.cc__Arduino_Uno_12724551266420810881-if00',
        help='Arduino serial device (default: Arduino Uno by-id symlink — USB enumeration swap 무관)')
    parser.add_argument('--baud', type=int, default=115200, help='baud (default: 115200)')
    parser.add_argument('--pan',  type=int, default=45, choices=range(-90, 91),
                        metavar='[-90..90]', help='pan 목표 (default: 45)')
    parser.add_argument('--tilt', type=int, default=0,  choices=range(-90, 91),
                        metavar='[-90..90]', help='tilt 목표 (default: 0)')
    parser.add_argument('--hold', type=float, default=2.0,
                        help='각 단계 후 echo 수집 시간(초) (default: 2.0)')
    # CLI 명시 vs config 자동 적용 구분 위해 default=None
    parser.add_argument('--pan-sign',  type=int, choices=[-1, 1], default=None,
                        help='pan 부호 override. 미지정 시 config 의 pan.sign')
    parser.add_argument('--tilt-sign', type=int, choices=[-1, 1], default=None,
                        help='tilt 부호 override. 미지정 시 config 의 tilt.sign')
    parser.add_argument('--pan-offset',  type=int, default=None,
                        help='pan  영점 override (deg). 미지정 시 config 의 pan.offset')
    parser.add_argument('--tilt-offset', type=int, default=None,
                        help='tilt 영점 override (deg). 미지정 시 config 의 tilt.offset')
    parser.add_argument('--config', type=Path, default=_DEFAULT_CONFIG,
                        help=f'calib YAML 경로 (default: {_DEFAULT_CONFIG})')
    parser.add_argument('--no-config', action='store_true',
                        help='config 무시하고 default (sign=1, offset=0) 사용')
    parser.add_argument('--raw', action='store_true',
                        help='디버그: 매 단계 후 read_all() 로 raw 전체 출력 + 추가 진단')
    parser.add_argument('--no-auto-reset', action='store_true',
                        help='open 시 DTR pulse 회피 (Arduino 이미 실행 중인 상태로 attach)')
    if argcomplete:
        argcomplete.autocomplete(parser)
    args = parser.parse_args()

    # config 로드 → CLI override 없으면 config 값 적용 → 그것도 없으면 default
    cfg = {} if args.no_config else _load_calib(args.config)
    pan_cfg  = cfg.get('pan',  {}) or {}
    tilt_cfg = cfg.get('tilt', {}) or {}
    args.pan_sign    = args.pan_sign    if args.pan_sign    is not None else int(pan_cfg.get('sign',   1))
    args.tilt_sign   = args.tilt_sign   if args.tilt_sign   is not None else int(tilt_cfg.get('sign',  1))
    args.pan_offset  = args.pan_offset  if args.pan_offset  is not None else int(pan_cfg.get('offset', 0))
    args.tilt_offset = args.tilt_offset if args.tilt_offset is not None else int(tilt_cfg.get('offset', 0))
    if cfg:
        print(f'loaded calib from {args.config}:')
        print(f'  pan : sign={args.pan_sign:+d}, offset={args.pan_offset:+d}')
        print(f'  tilt: sign={args.tilt_sign:+d}, offset={args.tilt_offset:+d}')
    elif args.no_config:
        print('(--no-config) calib 미로드, default (1,0) 사용')
    else:
        print(f'(calib 파일 없음: {args.config}) default (1,0) 사용')

    print(f'opening {args.port} @ {args.baud}  (no_auto_reset={args.no_auto_reset})')
    s = _open_serial(args.port, args.baud, args.no_auto_reset)

    # Arduino reset 후 setup() 가 'B' 보낼 때까지 대기
    time.sleep(2.5)

    # boot byte 들 다 비움 (B + 초기 S0,0 garbage 포함)
    pre = s.read_all().decode(errors='replace')
    print(f'pre-buffer: {pre!r}')
    if 'B' in pre:
        print('  ✓ boot "B" detected')
    else:
        print('  ⚠ boot "B" not detected — Arduino reset 안 됐거나 sketch 미동작')

    s.reset_input_buffer()           # clean slate
    print()

    def step(label: str, cmd: bytes):
        print(f'--- {label} → {cmd!r} ---')
        s.write(cmd)
        s.flush()                    # write buffer flush 강제
        time.sleep(args.hold)
        data = s.read_all().decode(errors='replace')
        if args.raw:
            print(f'  raw: {data!r}')
        # 마지막 S 라인 5개 출력 (간결)
        lines = [ln for ln in data.split('\n') if ln.strip()]
        tail = lines[-5:] if len(lines) > 5 else lines
        for ln in tail:
            print(f'  {ln.strip()}')
        return lines

    # center 도 영점 보정 적용 (사용자 desired 0 = 실제 0°)
    center_pan  = 0 * args.pan_sign  + args.pan_offset
    center_tilt = 0 * args.tilt_sign + args.tilt_offset
    step('center (desired 0,0)', f'P{center_pan},T{center_tilt}\n'.encode())

    # 사용자가 원하는 "실제 회전 방향" 의 명령. host 측에서 sign + offset 보정 후 sketch 로 송신.
    eff_pan  = args.pan  * args.pan_sign  + args.pan_offset
    eff_tilt = args.tilt * args.tilt_sign + args.tilt_offset
    if (args.pan_sign != 1 or args.tilt_sign != 1
            or args.pan_offset != 0 or args.tilt_offset != 0):
        print(f'  (보정: pan_sign={args.pan_sign}, pan_offset={args.pan_offset:+d}, '
              f'tilt_sign={args.tilt_sign}, tilt_offset={args.tilt_offset:+d} '
              f'→ effective P{eff_pan},T{eff_tilt})')
    lines_pan = step(f'pan {args.pan:+d} tilt {args.tilt:+d}',
                     f'P{eff_pan},T{eff_tilt}\n'.encode())
    step('reset (영점 = sketch 0,0)', b'R\n')

    # 자동 진단 (effective cmd 기준)
    print()
    s_lines = [ln for ln in lines_pan if ln.strip().startswith('S')]
    if s_lines:
        last_s = s_lines[-1].strip()      # 예: "S45,0"
        print(f'pan 단계 마지막 echo: {last_s}   (effective cmd: P{eff_pan},T{eff_tilt})')
        try:
            body = last_s[1:].split(',')
            p, t = int(body[0]), int(body[1])
            if p == eff_pan and t == eff_tilt:
                print(f'  ✓ 목표 effective ({eff_pan},{eff_tilt}) 도달 — 시리얼 프로토콜 정상')
                if (args.pan_sign != 1 or args.tilt_sign != 1
                        or args.pan_offset != 0 or args.tilt_offset != 0):
                    print(f'  → 보정 정상. YAML config 저장 권장:')
                    print(f'      pan : {{sign: {args.pan_sign}, offset: {args.pan_offset}}}')
                    print(f'      tilt: {{sign: {args.tilt_sign}, offset: {args.tilt_offset}}}')
            elif p == 0 and t == 0:
                print(f'  ✗ 0,0 그대로 — write 가 sketch 에 도달 안 했거나 매번 Arduino reset')
                print(f'    → --no-auto-reset 추가 후 재시도 권장. 또는 stty -F {args.port} -hupcl')
            else:
                print(f'  ⚠ 부분 ramp ({p},{t}) — hold 시간 부족할 수 있음. --hold 3.0 시도')
        except Exception as e:
            print(f'  ⚠ parse 실패: {e}')
    else:
        print('  ✗ S 라인이 하나도 안 옴 — sketch 의 echo loop 미동작. 업로드 다시 확인')

    s.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
