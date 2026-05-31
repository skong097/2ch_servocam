"""scout_servo calibration — YAML 로드 + effective_cmd 변환.

ROS 무의존 pure-python. scout_servo_node / call_detector_node / sanity 도구
모두 이걸 통해 영점 보정값을 일관되게 적용.

적용 식 (host 측, sketch 송신 직전):
    effective_cmd_deg = desired_deg * sign + offset

역변환 (sketch 의 servo_state echo → host 의 desired):
    desired_deg = (effective_deg - offset) / sign

YAML 형식 — config/scout_servo_calib.yaml 참조.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

try:
    import yaml  # pyyaml — 미설치 시 default 만 반환
except ImportError:
    yaml = None  # type: ignore


@dataclass(frozen=True)
class AxisCalib:
    """단축의 부호 + 영점 + 스케일 보정."""
    sign: int = 1       # +1 또는 -1
    offset: float = 0.0  # 영점에 해당하는 sketch 명령값 (deg)
    scale: float = 1.0   # 선형 fit slope — 1.0 = 미보정

    def desired_to_effective(self, desired_deg: float) -> float:
        """사용자 desired (deg) → sketch 송신 값 (deg)."""
        return desired_deg * self.sign + self.offset

    def effective_to_desired(self, effective_deg: float) -> float:
        """sketch 의 servo_state echo (deg) → 사용자 desired (deg)."""
        return (effective_deg - self.offset) / self.sign


@dataclass(frozen=True)
class ServoCalib:
    """scout_servo 의 pan/tilt 두 축 보정값 묶음."""
    pan: AxisCalib
    tilt: AxisCalib

    @classmethod
    def default(cls) -> 'ServoCalib':
        return cls(pan=AxisCalib(), tilt=AxisCalib())

    @classmethod
    def from_dict(cls, data: dict) -> 'ServoCalib':
        pan_d = data.get('pan', {}) or {}
        tilt_d = data.get('tilt', {}) or {}
        return cls(
            pan=AxisCalib(
                sign=int(pan_d.get('sign', 1)),
                offset=float(pan_d.get('offset', 0)),
                scale=float(pan_d.get('scale', 1.0)),
            ),
            tilt=AxisCalib(
                sign=int(tilt_d.get('sign', 1)),
                offset=float(tilt_d.get('offset', 0)),
                scale=float(tilt_d.get('scale', 1.0)),
            ),
        )


def load_calib_or_default(path: Path | str | None) -> ServoCalib:
    """YAML 로드. 파일 없거나 pyyaml 미설치 시 default 반환."""
    if path is None or yaml is None:
        return ServoCalib.default()
    p = Path(path)
    if not p.exists():
        return ServoCalib.default()
    try:
        with open(p) as f:
            data = yaml.safe_load(f) or {}
        return ServoCalib.from_dict(data)
    except Exception:
        return ServoCalib.default()
