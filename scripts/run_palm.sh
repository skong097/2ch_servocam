#!/bin/bash
# scout_reactor 단순 모드 — scout_cam 손바닥 인지 시 omx_reactor NOD 발동.
# servo / FSM / CALL_RESPONSE 우회. v4l2_camera + palm_gesture_node 2개만.
# 옵션:
#   --device=/dev/videoN      scout_cam V4L2 device (default /dev/video4)
#   --pixel-format=YUYV|MJPG  카메라 pixel format (default YUYV)
#   --size=WIDTH,HEIGHT       image size (default 640,480)
#   --cooldown=SEC            thumb_up 재발행 간격 (default 3.0)
#   --min-conf=N              Open_Palm 최소 confidence (default 0.5)
#   -h | --help               이 도움말
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$SCRIPT_DIR/.." && pwd)"

DEVICE=/dev/video4
PIXFMT=YUYV
SIZE="640,480"
COOLDOWN=3.0
MIN_CONF=0.5
for arg in "$@"; do
    case "$arg" in
        --device=*)        DEVICE="${arg#*=}" ;;
        --pixel-format=*)  PIXFMT="${arg#*=}" ;;
        --size=*)          SIZE="${arg#*=}" ;;
        --cooldown=*)      COOLDOWN="${arg#*=}" ;;
        --min-conf=*)      MIN_CONF="${arg#*=}" ;;
        -h|--help)         sed -n '2,/^$/p' "$0" | sed 's/^# *//' ; exit 0 ;;
        *) echo "알 수 없는 옵션: $arg" >&2; exit 1 ;;
    esac
done

if [ ! -f "$WS/install/setup.bash" ]; then
    echo "★ install/setup.bash 없음 — 먼저 'colcon build'" >&2; exit 1
fi
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

mkdir -p "$WS/logs"
LOG="$WS/logs/palm_$(date +%Y%m%d_%H%M%S).log"
echo "★ log: $LOG"

# image_size 는 ROS 2 array literal — [640,480]
IMG_SIZE="[$SIZE]"

# foreground — Ctrl+C 한 번에 자식 다 죽음
exec ros2 launch scout_reactor palm.launch.py \
    scout_cam_device:="$DEVICE" \
    scout_cam_pixel_format:="$PIXFMT" \
    scout_cam_size:="$IMG_SIZE" \
    cooldown_sec:="$COOLDOWN" \
    min_confidence:="$MIN_CONF" \
    2>&1 | tee "$LOG"
