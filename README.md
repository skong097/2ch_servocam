# Scout Reactor

**pan-tilt 카메라(scout_cam)로 주변의 손든 사용자를 능동 탐색·lock-on 하고, OpenManipulator-X 가 그 방향으로 회전 + 끄덕임(NOD)으로 반응**하는 데모. ROS 2 Jazzy 기반.

`omx_reactor`(얼굴 감정 V·A + 손 제스처 → 18 표현 모션)를 **fork** 하여(`omx_reactor@8dee682` 기준), 독립적인 **pan-tilt 서보 카메라**와 **호출 응답(call response) 파이프라인**을 추가한 워크스페이스다. omx_reactor 원본 코드는 **0 수정**으로 보존하고, 신규 기능은 전부 `src/scout_reactor/` 패키지에 캡슐화한다.

```
[PTZ 카메라] -> mediapipe (hand / gesture)
            -> call_perception FSM (SEARCH sweep → TRACK P-control → LOCK)
            -> 서보 (Arduino Uno 2채널 PWM, pan/tilt)
            -> lock-on 시 /call/event(bearing) 발행
            -> call_motion_dispatcher -> OMX joint1 회전 + NOD ×2 (FollowJointTrajectory)
```

## 한 줄 요약

> **scout_cam 이 능동 sweep 으로 손든 사용자를 찾아 화면 중앙에 정렬(lock-on)하고, 그 시점에 OMX 가 그 방향으로 base 회전 + NOD 로 반응한다. 그게 전부.**

(설계 spec: `docs/superpowers/specs/2026-05-27-scout-cam-call-response-design.md`)

---

## 무엇이 추가되었나 (omx_reactor 대비)

| 구분 | omx_reactor (base, 보존) | scout_reactor (신규) |
|---|---|---|
| 입력 카메라 | 노트북 내장/외장 웹캠 (얼굴 V·A + 손 제스처) | **USB 2.0 PTZ 카메라** (scout_cam, 능동 sweep) |
| 액추에이터 | OMX 팔 (18 표현 모션) | **Arduino Uno 2채널 서보** (pan/tilt) + OMX 호출 응답 1종 |
| 인지 목표 | 마주 본 사용자 감정/제스처 | **주변에서 손든 사용자 탐색·정렬·호출 감지** |
| 핵심 출력 | `/omx_reactor/state`, arm trajectory | **`/call/event`(bearing) → OMX joint1 회전 + NOD** |
| dashboard | port 7700 (그리퍼 카메라 V·A) | port 7701 (scout_cam annotated 영상) |

> 두 perception 파이프라인은 **병행** 가능하다. 노트북 카메라는 감정 분석(geva/rapport), scout_cam(`/dev/video4`)은 호출 감지로 별 채널 동작.

---

## 핵심 기술

### 1. 하드웨어

| 디바이스 | 모델 | 역할 | 식별 |
|---|---|---|---|
| **PTZ 카메라** | USB 2.0 UVC Camera | 능동 sweep + 손든 사용자 탐색·추적 | 기본 `/dev/video4` (YUYV 640×480) |
| **Arduino Uno** | Arduino Uno | 2채널 PWM 서보 컨트롤러 (pan=D9, tilt=D10) | `/dev/serial/by-id/usb-Arduino__www.arduino.cc__Arduino_Uno_*-if00` |
| **서보 모터 ×2** | 마이크로 서보 (±90° clamp) | pan(좌우) + tilt(상하) | 외부 서보 path (UVC 내부 PTZ 미사용) |
| **OpenManipulator-X** | ROBOTIS (실물 omx_f / 시뮬 4축) | 호출 응답 모션 (joint1 회전 + NOD) | `/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_*-if00` |

> **포트는 반드시 `by-id` 심볼릭 링크 사용** — `/dev/ttyACM*` 번호는 OpenRB-150·Arduino 가 부팅마다 swap 될 수 있다.

### 2. 호출 인지 FSM (`call_perception.py`)

ROS 무의존 pure-python(테스트 가능). 노드 wrapper(`call_detector_node`)가 영상/servo_state 를 받아 `tick()` 호출.

```
ENABLE=false → STOPPED (servo cmd 미발행)
ENABLE=true  → SEARCHING ──(손든 사람 감지)──▶ TRACKING ──(오차<tol × hold_frames)──▶ LOCKED
                  ▲                              │                                       │
                  └──(hand lost N frames)────────┘            /call/event 1회 발행 ──────┘
                  └──────────────────────── COOLDOWN ◀── (cooldown_sec 경과)
```

| State | 서보 cmd | 비고 |
|---|---|---|
| SEARCHING | 좌우 sweep `amplitude·sin(2π t/period)` | 손든 사람 능동 탐색 |
| TRACKING | wrist 중심 P-control | 정규화 오차 × FOV → 각도 변화량 |
| LOCKED | 위치 hold + `/call/event` 발행 | bearing = `pan_deg·sign → rad − yaw_offset` |
| COOLDOWN | 위치 hold | 같은 호출 재발행 차단 |
| STOPPED | 미발행 | enable=false |

- **손든 판정** (`classify_hand_raise`): `Open_Palm ∧ wrist_y_norm < up_threshold` **또는** wave(좌우 흔듦) 감지.
- **lock 판정** (`is_locked`): 최근 `lock_hold_frames` 개 오차가 모두 `lock_tolerance_deg` 이내.

### 3. 서보 시리얼 프로토콜 (`scout_serial.py`, 115200 8N1 ASCII)

| 방향 | 메시지 | 의미 |
|---|---|---|
| PC → Arduino | `P<int>,T<int>\n` | 목표 각도 (deg, −90..+90 sketch clamp) |
| PC → Arduino | `R\n` | 목표를 (0,0) 리셋 |
| Arduino → PC | `S<int>,<int>\n` | 현재 추정 각도 echo (50Hz) |
| Arduino → PC | `B\n` | boot/ready (setup 직후 1회 → 마지막 cmd 재전송) |

**영점 보정** (`config/scout_servo_calib.yaml`): `effective_deg = desired_deg · sign + offset`
- 현재값(2026-05-30 재측정): `pan sign=1 offset=+13`, `tilt sign=1 offset=−13` → desired 0,0 = 정면·수평.
- 측정 도구: `scripts/sanity_arduino_servo.py` (`--pan-sign/--pan-offset/--tilt-sign/--tilt-offset`, `--raw`).

### 4. 호출 응답 모션 (`trajectories_call.py`, ~4.3초)

`traj_call_response(bearing_rad)` — omx_reactor 의 trajectory helper(`_point/_traj/HOME`) 재사용.
```
HOME → LOOK_MID(joint1=bearing 회전) → NOD_DN/UP ×2 → LOOK_MID → HOME
```
안전: joint1 ∈ ±1.2 rad clamp, velocity peak ≈ 2.0 rad/s (≤ 2.5 안전 게이트), 시작/종료 HOME(경계 속도 0). real 모드(`OMX_ROBOT=real`) 시 joint5=0 auto-padding.

---

## ROS 2 노드 / 토픽

| 노드 (`scout_reactor`) | 역할 | 주요 토픽 |
|---|---|---|
| **scout_servo_node** | Arduino ↔ ROS 브리지 (calib 적용, 별 thread readline) | sub `/scout_cam/cmd_pan_tilt` · pub `/scout_cam/servo_state`(50Hz) |
| **call_detector_node** | mediapipe 인지 + `CallPerception` FSM + bearing 산출 | sub `/scout_cam/image_raw`,`/scout_cam/servo_state`,`/call/enable` · pub `/scout_cam/cmd_pan_tilt`,`/call/event`,`/scout_cam/image_annotated` |
| **call_motion_dispatcher** | `/call/event` → `traj_call_response` → OMX action 송신 | sub `/call/event` · action `/arm_controller/follow_joint_trajectory` |
| **palm_gesture_node** | (단순 모드) Open_Palm 감지 → `thumb_up` emit | sub `/scout_cam/image_raw` · pub `/gesture/event` |

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/scout_cam/image_raw` | sensor_msgs/Image | PTZ 카메라 원본 (v4l2_camera) |
| `/scout_cam/cmd_pan_tilt` | sensor_msgs/JointState | 목표 각도 (name=[pan,tilt], position rad) |
| `/scout_cam/servo_state` | sensor_msgs/JointState | 현재 각도 echo (50Hz) |
| `/call/event` | std_msgs/String (JSON) | `{event_type, bearing_rad, tilt_rad, confidence, lock_duration_ms}` |
| `/call/enable` | std_msgs/Bool | FSM enable (default true) |
| `/arm_controller/follow_joint_trajectory` | control_msgs/FollowJointTrajectory | OMX action server |

---

## 빌드 + 실행

### 의존성

| 종류 | 항목 | 비고 |
|---|---|---|
| OS / ROS | Ubuntu 24.04 / ROS 2 Jazzy | desktop 권장 |
| ROBOTIS | open_manipulator stack | `sudo apt install ros-jazzy-open-manipulator-description ros-jazzy-open-manipulator-bringup` |
| ROS | `ros-jazzy-v4l2-camera`, `cv_bridge` | scout_cam 영상 |
| Python | mediapipe 0.10.14, pyserial, pyyaml, fastapi/uvicorn/websockets | `requirements.txt` + pyserial |
| 시스템 | numpy 1.26.4, opencv 4.6.0 | mediapipe 가 user-site 에 numpy 2.x/opencv-* 끌어옴 — **cleanup 필수** |

```bash
# Python 의존성 (cleanup 필수)
pip install --user -r requirements.txt pyserial
pip uninstall --yes numpy opencv-python opencv-python-headless opencv-contrib-python
python3 -c "import numpy, cv2; print(numpy.__version__, cv2.__version__)"   # 1.26.4 / 4.6.0

# mediapipe 모델 부트스트랩(4파일, ~23MB) — src/vendored/README.md + omx_reactor README 참조

# 빌드
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 실행

```bash
# ── 완전 모드 (호출 응답 풀 파이프라인) ──
#   v4l2_camera + scout_servo + call_detector + call_motion_dispatcher + dashboard(7701)
ros2 launch scout_reactor scout.launch.py \
    scout_cam_device:=/dev/video4 \
    arduino_port:=/dev/serial/by-id/usb-Arduino__www.arduino.cc__Arduino_Uno_*-if00 \
    dispatcher:=on dashboard:=on
#   ※ OMX action server(omx_reactor) 가 함께 떠 있어야 dispatcher 가 동작

# ── 단순 모드 (손바닥 → OMX NOD, 서보 추적은 그대로) ──
bash scripts/run_palm.sh                       # = palm.launch.py, dispatcher 없이 palm_gesture_node 만
bash scripts/run_palm.sh --device=/dev/video4 --cooldown=3.0 --min-conf=0.5

# ── OMX 데모 (omx_reactor base — 얼굴감정+제스처 18모션) ──
bash scripts/run_demo.sh                        # sim (Gazebo)
bash scripts/run_demo.sh --robot=real --port=/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_*

# 종료
bash scripts/stop_demo.sh
```

**대시보드**: omx_reactor `http://localhost:7700/` · scout_cam `http://localhost:7701/`

### sanity (실하드웨어 검증)

```bash
python3 scripts/sanity_arduino_servo.py --raw --pan 30     # Arduino 서보 raw 명령 검증 + 영점 측정
python3 scripts/sanity_call_motion.py                       # fake /call/event → OMX 호출 응답 모션
OMX_ROBOT=real python3 scripts/sanity_real.py               # OMX 실하드웨어 IDLE→CONSOLE 단발 (풀데모 전 필수)
```

---

## 실 hardware 튜닝값 (`scout.launch.py` / `palm.launch.py`)

실 hardware 로그 기반으로 `call_detector_node` 파라미터를 기본값에서 조정:

| 파라미터 | 기본 | 적용값 | 이유 |
|---|---:|---:|---|
| `up_threshold` | 0.4 | **0.85** | 영상 아래쪽에 손이 잡혀도 raised 판정 |
| `lock_tolerance_deg` | 2.0 | **12.0** | P-control 수렴 여유 (FOV ~30%까지 OK) |
| `lock_hold_frames` | 5 | **2** | 2프레임 안정이면 lock (~200ms @10fps) |
| `hold_lost_frames` | 15 | **30** | mediapipe 가 가끔 놓치는 frame 여유 |
| `search_pan_amplitude_deg` | 60 | **30** | 사용자가 항상 frame 안에 보이게 |
| `search_period_sec` | 8 | **12** | 천천히 sweep (mediapipe lag 대응) |
| `kp_pan` / `kp_tilt` | 0.4 / 0.3 | **0.6 / 0.4** | 빠른 수렴 |
| `mirror_horizontal` | false | **true** | selfie mirror (좌우 반전) |

---

## 난제와 해결 (worklog 기록)

| 난제 | 원인 | 해결 |
|---|---|---|
| `/dev/ttyACM*` 포트 swap | OpenRB-150·Arduino ACM 번호가 부팅마다 뒤바뀜 | `/dev/serial/by-id/` 심볼릭 링크로 고정 (launch/calib/sanity 일괄) |
| Arduino 펌웨어 혼선 | 팀원이 다른 .ino 업로드 → 영점/부호 calib 무효화 | `scripts/arduino/scout_servo/scout_servo.ino` 재플래시(arduino-cli)로 복원, calib YAML 은 그 스케치 전제 |
| 서보 영점/부호 헷갈림 | offset 부호 = "보정량"이 아니라 "영점에 해당하는 sketch 명령값" | `sanity_arduino_servo.py --raw` 로 가용 방향 직접 확인 후 YAML 박기 |
| OMX 모션 preempt | omx_reactor IDLE(priority 0)이 호출 응답 NOD 를 덮어씀 | omx_reactor `disable_emotion_motions` 토글(HANDSHAKE/NOD 화이트리스트) |
| 서보 scale 미측정 | 1° cmd ↔ 실제 회전 1° 가정 | 종이 각도기 fit, horn 재마운트·펌웨어 변경 시 재측정 |

---

## 테스트

```bash
cd src/scout_reactor && python3 -m pytest test/ -v
```

| 모듈 | 테스트 수 | 검증 |
|---|---:|---|
| `test_scout_serial` | 9 | 시리얼 프로토콜 build/parse round-trip |
| `test_calib` | 10 | YAML 로드 + `desired↔effective` 변환 |
| `test_call_perception` | 31 | FSM 전이 / P-control / lock-on / sweep / bearing |
| `test_traj_call_response` | 6 | bearing parametric / ±1.2rad clamp / velocity 안전 |

(scout 신규 56개 + omx_reactor base 173개)

---

## Project Structure

```
scout_reactor/
├── README.md                       # 본 파일
├── config/scout_servo_calib.yaml   # 서보 영점/부호/스케일 보정값
├── scripts/
│   ├── run_demo.sh                 # omx_reactor 데모 (sim/real)
│   ├── run_palm.sh                 # scout 단순 모드 (손바닥 → NOD)
│   ├── run_real.sh / stop_demo.sh
│   ├── sanity_arduino_servo.py     # Arduino 서보 raw 검증 + 영점 측정
│   ├── sanity_call_motion.py       # fake /call/event → OMX 모션
│   ├── sanity_real.py              # OMX 실하드웨어 단발 sanity
│   ├── completion.bash             # bash 자동완성
│   └── arduino/scout_servo/        # scout_servo.ino 펌웨어
└── src/
    ├── scout_reactor/              # ★ 신규 패키지
    │   ├── scout_reactor/
    │   │   ├── call_perception.py      # FSM (pure-python, 테스트 가능)
    │   │   ├── call_detector_node.py   # mediapipe + FSM wrapper
    │   │   ├── call_motion_dispatcher.py # /call/event → OMX action
    │   │   ├── scout_serial.py          # 시리얼 프로토콜 (pure)
    │   │   ├── scout_servo_node.py      # Arduino 브리지
    │   │   ├── trajectories_call.py     # CALL_RESPONSE 모션
    │   │   ├── palm_gesture_node.py     # 단순 모드 Open_Palm → thumb_up
    │   │   └── calib.py                 # calib 로드/변환
    │   ├── launch/                  # scout.launch.py + palm.launch.py
    │   └── test/                    # 56 단위 테스트
    ├── omx_reactor/                # base (0 수정 보존) — 18 표현 모션 데모
    └── vendored/                   # doby_controller 발췌 (0 수정)
        ├── dobi_npc_msgs/          # EmotionState / RapportEvent / PersonTrack
        └── dobi_npc_emotion/       # geva_node + rapport_tracker + person_detector
```

---

## Roadmap

- **Stage 1 (현재)** — 노트북 직결, 책상 위 정자세 hardware 검증. scout_cam 능동 search → lock-on → OMX 회전+NOD.
- **Stage 2 (후속)** — vicpinky 최상위 tray 에 **거꾸로 마운트** + physical-ai-repo-3 patrol 모드 연동. 코드 변경 없이 ROS 파라미터(`mount_inverted`, `pan_sign`, `tilt_sign`, `yaw_offset_rad`)만 바꿔 끼울 수 있게 설계됨. follow_controller(손님 추종) 이식은 별도 합의 중.

**Non-goals (v1 제외)**: customer_id 식별/기록, 음성("요기요") 검출, 다인 동시 호출 disambiguation, vicpinky 주행/Nav2.

---

## Acknowledgments

- `omx_reactor` (PinkLAB internal) fork — base 코드 0 수정 보존, scout 기능만 `src/scout_reactor/` 에 추가.
- 감정 인지(`geva_node`, `rapport_tracker`) + 메시지(`dobi_npc_msgs`)는 cafe NPC funnel BT(`doby_controller`)에서 발췌 — `src/vendored/`, 0 수정 카피.
- OMX URDF + 컨트롤러 + Gazebo bringup 은 ROBOTIS 공식 [open_manipulator](https://github.com/ROBOTIS-GIT/open_manipulator).

## License

Apache-2.0
