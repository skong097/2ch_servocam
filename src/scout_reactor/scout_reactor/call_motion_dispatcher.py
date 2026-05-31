"""call_motion_dispatcher — /call/event 받아 OMX 에 CALL_RESPONSE 모션 송신.

omx_reactor 의 motion_scheduler / reactor_node 사이클을 거치지 않고 직접 OMX
action server 로 trajectory 송신. omx_reactor 의 코드 수정 없이 작동.

토픽/액션:
  subscribe  /call/event  (std_msgs/String, JSON payload — spec §6)
  send       /arm_controller/follow_joint_trajectory  (control_msgs/FollowJointTrajectory)

운영 가정:
  - OMX sim (Gazebo) 또는 real (omx_f) 가 같은 colcon workspace 에서 launch 됨
  - perception (call_detector) 측 cooldown 으로 같은 source 재발행 제어
  - last-writer-wins: 새 event 오면 진행 중인 trajectory 는 action server 가 cancel
"""
from __future__ import annotations

import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy,
)
from std_msgs.msg import Bool, String

# omx_reactor helper 재사용 — import 만, 코드 복사 없음
from omx_reactor.omx_trajectory_sender import OmxTrajectorySender

from scout_reactor.trajectories_call import traj_call_response


class CallMotionDispatcher(Node):

    def __init__(self):
        super().__init__('call_motion_dispatcher')
        self.declare_parameter('event_topic', '/call/event')
        self.declare_parameter('action_name', '/arm_controller/follow_joint_trajectory')
        self.declare_parameter('wait_action_sec', 5.0)

        event_topic = str(self.get_parameter('event_topic').value)
        action_name = str(self.get_parameter('action_name').value)
        wait_action = float(self.get_parameter('wait_action_sec').value)

        self._sender = OmxTrajectorySender(self, action_name=action_name)
        self.create_subscription(String, event_topic, self._on_event, 10)

        # scout_reactor priority — omx_reactor 의 reactor_node 가 latched 로 subscribe.
        # CALL_RESPONSE 송신 전 True, 완료 후 False. 동시 처리 절대 금지.
        latched_qos = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self._priority_pub = self.create_publisher(
            Bool, '/scout/priority_active', latched_qos)
        # 초기 False (다른 노드들이 latched 로 받음 — startup state 명시)
        m = Bool(); m.data = False
        self._priority_pub.publish(m)

        self.get_logger().info(
            f'dispatcher ready — subscribe {event_topic} → action {action_name}'
        )
        if not self._sender.wait_ready(timeout_sec=wait_action):
            self.get_logger().warn(
                f'OMX action server {action_name} not ready ({wait_action:g}s timeout) — '
                f'events 발행되어도 송신 fail. OMX sim/real 띄어 있는지 확인'
            )
        else:
            self.get_logger().info(f'action server {action_name} ready')

    def _on_event(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError as e:
            self.get_logger().warn(f'/call/event JSON parse fail: {e}')
            return
        if payload.get('event_type') != 'call':
            return

        try:
            bearing = float(payload.get('bearing_rad', 0.0))
        except (TypeError, ValueError):
            self.get_logger().warn(f'/call/event bearing_rad 누락 또는 invalid: {payload}')
            return

        confidence = float(payload.get('confidence', 0.0)) if 'confidence' in payload else 0.0
        source = str(payload.get('source', '?'))
        self.get_logger().info(
            f'▶ CALL_RESPONSE (bearing 회전 + NOD ×2) '
            f'bearing={bearing:+.3f} rad ({math.degrees(bearing):+.1f}°), '
            f'conf={confidence:.2f}, source={source}'
        )

        # scout priority ON — omx_reactor 가 진행 중 motion 즉시 cancel + 신규 송신 skip
        active_msg = Bool(); active_msg.data = True
        self._priority_pub.publish(active_msg)

        traj = traj_call_response(bearing)
        self._sender.send(traj, on_finish=self._on_call_done)

    def _on_call_done(self):
        self.get_logger().info('CALL_RESPONSE done')
        # scout priority OFF — reactor 가 다시 자기 motion 진행 가능
        inactive_msg = Bool(); inactive_msg.data = False
        self._priority_pub.publish(inactive_msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CallMotionDispatcher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
