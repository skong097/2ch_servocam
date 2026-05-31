#!/usr/bin/env python3
# PYTHON_ARGCOMPLETE_OK
"""sanity_call_motion — fake /call/event publish 해서 CALL_RESPONSE 모션 검증.

perception 없이 dispatcher + OMX 회로 검증용. 사용 전 다음 조건 필요:
  1. OMX sim 또는 real launch 떠있음 (omx_reactor 의 run_demo.sh / run_real.sh)
  2. scout_reactor 의 dispatcher 떠있음 (ros2 launch scout_reactor scout.launch.py dispatcher:=on)
     또는 ros2 run scout_reactor call_motion_dispatcher

사용 예:
  python3 scripts/sanity_call_motion.py                 # bearing 0
  python3 scripts/sanity_call_motion.py --bearing 0.7   # 우측 ~40°
  python3 scripts/sanity_call_motion.py --bearing -1.5  # clamp 발동 (사용자에게 "끝까지 못 봄")
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    sys.exit("rclpy 미설치 또는 ROS 환경 미활성. `source install/setup.bash` 후 재시도")

try:
    import argcomplete
except ImportError:
    argcomplete = None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--bearing', type=float, default=0.0,
                        help='bearing_rad (default 0). 양수=좌측 회전 방향 (joint1 +)')
    parser.add_argument('--confidence', type=float, default=0.9)
    parser.add_argument('--topic', default='/call/event')
    parser.add_argument('--source', default='sanity_call_motion')
    parser.add_argument('--repeat', type=int, default=1, help='count')
    parser.add_argument('--interval', type=float, default=6.0,
                        help='repeat 사이 간격(초). CALL_RESPONSE 4.3s 보다 길게')
    if argcomplete:
        argcomplete.autocomplete(parser)
    args = parser.parse_args()

    rclpy.init()
    node = Node('sanity_call_motion')
    pub = node.create_publisher(String, args.topic, 10)
    time.sleep(0.5)  # publisher discovery

    payload_tmpl = {
        'event_type': 'call',
        'source': args.source,
        'confidence': args.confidence,
        'bearing_rad': args.bearing,
        'tilt_rad': 0.0,
    }

    print(f'publishing {args.repeat}x to {args.topic}: bearing={args.bearing:+.3f} '
          f'rad ({math.degrees(args.bearing):+.1f}°)')

    for i in range(args.repeat):
        payload = dict(payload_tmpl, ts=time.time())
        msg = String()
        msg.data = json.dumps(payload)
        pub.publish(msg)
        print(f'  [{i+1}/{args.repeat}] sent')
        if i + 1 < args.repeat:
            time.sleep(args.interval)

    time.sleep(0.5)  # last publish drain
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
