"""reactor_node — V·A 신호 + 세션 이벤트 -> motion_mapper -> scheduler -> OMX action."""
from __future__ import annotations

import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy,
)
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool, String

from dobi_npc_msgs.msg import EmotionState, RapportEvent

from omx_reactor.context import Context, GestureSignal, make_emotion_signal
from omx_reactor.motions import ALLOWED_WHEN_EMOTION_DISABLED, MOTIONS
from omx_reactor.motion_mapper import select_motion
from omx_reactor.motion_scheduler import MotionScheduler, SchedulerAction
from omx_reactor.session_tracker import SessionTracker
from omx_reactor.omx_trajectory_sender import OmxTrajectorySender


class ReactorNode(Node):

    def __init__(self):
        super().__init__('omx_reactor_node')
        self.declare_parameter('cooldown_default_sec', 5.0)
        self.declare_parameter('bye_grace_sec', 3.0)
        self.declare_parameter('deadband', 0.10)
        self.declare_parameter('tick_period_sec', 0.1)
        # quadrant motion (DANCE/FREEZE/CONSOLE) 비활성 — 감정 분석에 따른 OMX 움직임 차단
        self.declare_parameter('disable_quadrant_motions', False)
        # 화이트리스트 모드 — HANDSHAKE/NOD 만 통과, IDLE 포함 그 외 전부 차단.
        # scout_reactor 의 단순 모드 (palm → NOD) 에서 IDLE 의 매-tick dispatch 가
        # gesture motion 을 preempt 하는 문제 회피.
        self.declare_parameter('disable_emotion_motions', False)

        cd = float(self.get_parameter('cooldown_default_sec').value)
        self._bye_grace = float(self.get_parameter('bye_grace_sec').value)
        self._deadband = float(self.get_parameter('deadband').value)
        tick = float(self.get_parameter('tick_period_sec').value)
        self._disable_quadrant = bool(self.get_parameter('disable_quadrant_motions').value)
        self._disable_emotion = bool(self.get_parameter('disable_emotion_motions').value)
        # IDLE 은 home 자세라 유지. DANCE/FREEZE/CONSOLE 만 disable
        self._disabled_motion_ids = {'DANCE', 'FREEZE', 'CONSOLE'} if self._disable_quadrant else set()

        # disable_emotion_motions 용 화이트리스트 motion 리스트 사전 계산
        self._motions_full = MOTIONS
        self._motions_restricted = [m for m in MOTIONS if m.id in ALLOWED_WHEN_EMOTION_DISABLED]

        self.add_on_set_parameters_callback(self._on_set_parameters)

        self._session = SessionTracker(bye_grace_sec=self._bye_grace)
        self._scheduler = MotionScheduler(cooldown_default_sec=cd)
        # 두 sender — trajectory.joint_names[0] 으로 dispatch 분기
        self._arm_sender = OmxTrajectorySender(
            self, action_name='/arm_controller/follow_joint_trajectory')
        self._gripper_sender = OmxTrajectorySender(
            self, action_name='/gripper_controller/follow_joint_trajectory')

        self._latest_v: float = 0.0
        self._latest_a: float = 0.0
        self._latest_conf: float = 0.0
        self._latest_source: str = 'face'
        self._latest_track: int = -1
        self._pending_gesture: dict | None = None   # 1 tick 만 살아있는 gesture event

        self.create_subscription(EmotionState, '/emotion/state', self._on_emotion, 10)
        self.create_subscription(RapportEvent, '/rapport/event', self._on_rapport, 10)
        self.create_subscription(String, '/gesture/event', self._on_gesture, 10)

        # scout_reactor priority — true 면 reactor 의 motion 송신 skip + 진행 중 즉시 cancel
        # (scout_cam 의 CALL_RESPONSE 가 항상 우선, 동시 처리 금지)
        self._scout_priority_active = False
        _latched_qos = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(
            Bool, '/scout/priority_active', self._on_scout_priority, _latched_qos)

        self._state_pub = self.create_publisher(String, '/omx_reactor/state', 10)
        self.create_timer(tick, self._tick)

        self.get_logger().info(
            f'omx_reactor_node ready — deadband={self._deadband}, '
            f'bye_grace={self._bye_grace}, cooldown_default={cd}, '
            f'tick={tick}, motions={len(MOTIONS)}, '
            f'disable_quadrant={self._disable_quadrant}, '
            f'disable_emotion={self._disable_emotion}')

    # ── 파라미터 runtime 토글 ─────────────────────────────
    def _on_set_parameters(self, params):
        for p in params:
            if p.name == 'disable_emotion_motions':
                self._disable_emotion = bool(p.value)
                self.get_logger().info(
                    f'disable_emotion_motions → {self._disable_emotion}')
            elif p.name == 'disable_quadrant_motions':
                self._disable_quadrant = bool(p.value)
                self._disabled_motion_ids = (
                    {'DANCE', 'FREEZE', 'CONSOLE'} if self._disable_quadrant else set())
                self.get_logger().info(
                    f'disable_quadrant_motions → {self._disable_quadrant}')
        return SetParametersResult(successful=True)

    # ── 구독 ──────────────────────────────────────────────
    def _on_emotion(self, msg: EmotionState):
        # rapport 가 smoothed 값을 발행하므로 본 콜백은 track_id 만 사용
        self._latest_track = int(msg.track_id)
        self._latest_source = str(msg.source) or 'face'

    def _on_rapport(self, msg: RapportEvent):
        # rapport_tracker 가 EMA-smoothed V·A 를 emotion.valence/arousal 에 채움 (spec)
        self._latest_v = float(msg.emotion.valence)
        self._latest_a = float(msg.emotion.arousal)
        self._latest_conf = float(msg.emotion.confidence)
        if msg.emotion.track_id != -1:
            self._latest_track = int(msg.emotion.track_id)

    def _on_gesture(self, msg: String):
        """gesture_detector_node JSON event — 다음 tick 만 살아있도록 큐잉."""
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self._pending_gesture = {
            'event': str(payload.get('event_type', '')),
            'confidence': float(payload.get('confidence', 0.0)),
            'source': str(payload.get('source', '')),
        }

    def _on_scout_priority(self, msg: Bool):
        """scout_reactor 의 CALL_RESPONSE 가 우선 — 진행 중 motion 즉시 cancel."""
        new_active = bool(msg.data)
        if new_active != self._scout_priority_active:
            self.get_logger().info(
                f'scout_priority: {self._scout_priority_active} → {new_active}')
            if new_active:
                # 진행 중인 reactor 의 모든 motion cancel
                self._arm_sender.cancel_current()
                self._gripper_sender.cancel_current()
        self._scout_priority_active = new_active

    # ── tick ──────────────────────────────────────────────
    def _tick(self):
        t_now = self._now_sec()

        # 세션 이벤트 산출 (한 tick 만 살아있음)
        session_event = self._session.update(self._latest_track, t_now)

        emo = make_emotion_signal(
            v=self._latest_v, a=self._latest_a,
            confidence=self._latest_conf, source=self._latest_source,
            deadband=self._deadband,
        )
        # gesture: 받은 이벤트는 본 tick 만 살아있음 — 사용 후 None reset
        gesture: GestureSignal | None = None
        if self._pending_gesture is not None:
            gesture = GestureSignal(
                event=self._pending_gesture['event'],
                confidence=self._pending_gesture['confidence'],
                source=self._pending_gesture['source'],
            )
            self._pending_gesture = None
        ctx = Context(emotion=emo, gesture=gesture,
                      session_event=session_event, t_now=t_now)

        # scout_reactor priority active 동안에는 motion 송신 skip (동시 처리 금지)
        if not self._scout_priority_active:
            motions = self._motions_restricted if self._disable_emotion else self._motions_full
            chosen = select_motion(ctx, motions)
            # quadrant motion 비활성 시 그 항목 skip
            if chosen is not None and chosen.id in self._disabled_motion_ids:
                chosen = None
            if chosen is not None:
                action = self._scheduler.submit(chosen, t_now=t_now)
                if action == SchedulerAction.START:
                    self._dispatch(chosen)
                elif action == SchedulerAction.INTERRUPT:
                    # 두 sender 둘 다 cancel — 어느 게 활성인지 무관
                    self._arm_sender.cancel_current()
                    self._gripper_sender.cancel_current()
                    self._dispatch(chosen)
                # QUEUE / IGNORE 는 아무 것도 안 함

        self._publish_state(ctx, t_now)

    def _dispatch(self, motion):
        self.get_logger().info(f'▶ Motion {motion.id} (priority={motion.priority})')
        traj = motion.trajectory()
        # trajectory.joint_names[0] 으로 sender 결정 — gripper_* 시작 시 gripper sender
        sender = (self._gripper_sender
                  if traj.joint_names and traj.joint_names[0].startswith('gripper')
                  else self._arm_sender)
        sender.send(traj, on_finish=lambda: self._on_motion_finish())

    def _on_motion_finish(self):
        t_now = self._now_sec()
        nxt = self._scheduler.on_finish(t_now=t_now)
        if nxt is not None:
            self._dispatch(nxt)

    def _publish_state(self, ctx: Context, t_now: float):
        cur = self._scheduler.current
        nxt = self._scheduler.queued
        payload = {
            't': t_now,
            'v': ctx.emotion.v if ctx.emotion else None,
            'a': ctx.emotion.a if ctx.emotion else None,
            'quadrant': ctx.emotion.quadrant if ctx.emotion else None,
            'in_deadband': ctx.emotion.in_deadband if ctx.emotion else False,
            'confidence': ctx.emotion.confidence if ctx.emotion else 0.0,
            'source': ctx.emotion.source if ctx.emotion else '',
            'track_id': self._latest_track,
            'current_motion': cur.id if cur else None,
            'queued_motion': nxt.id if nxt else None,
            'session_event': ctx.session_event,
        }
        m = String()
        m.data = json.dumps(payload)
        self._state_pub.publish(m)

    def _now_sec(self) -> float:
        t = self.get_clock().now().nanoseconds * 1e-9
        return t


def main(args=None):
    rclpy.init(args=args)
    node = ReactorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
