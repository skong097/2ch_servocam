"""call_detector_node — scout_cam 영상 + servo_state → /call/event + cmd_pan_tilt.

mediapipe GestureRecognizer + omx_reactor.gesture_detection.WaveDetector +
scout_reactor.call_perception.CallPerception (FSM).

토픽:
  subscribe /scout_cam/image_raw    (sensor_msgs/Image)
  subscribe /scout_cam/servo_state  (sensor_msgs/JointState, name=[pan, tilt], rad)
  subscribe /call/enable            (std_msgs/Bool, latched — default true on Stage 1)
  publish   /scout_cam/cmd_pan_tilt (sensor_msgs/JointState, rad)
  publish   /call/event             (std_msgs/String JSON — spec §6)
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String

# omx_reactor helper — 같은 colcon workspace 라 import 가능
from omx_reactor.gesture_detection import WaveDetector

from scout_reactor.call_perception import (
    CallPerception,
    HandDetection,
    PerceptionParams,
    ServoCmdDeg,
    State,
    preprocess_image,
)


class CallDetectorNode(Node):

    def __init__(self):
        super().__init__('call_detector_node')

        # ── 토픽 / 입력 ───────────────────────────────────
        self.declare_parameter('image_topic', '/scout_cam/image_raw')
        self.declare_parameter('servo_state_topic', '/scout_cam/servo_state')
        self.declare_parameter('cmd_pan_tilt_topic', '/scout_cam/cmd_pan_tilt')
        self.declare_parameter('enable_topic', '/call/enable')
        self.declare_parameter('event_topic', '/call/event')
        self.declare_parameter('enable_default', True)

        # ── mediapipe ────────────────────────────────────
        self.declare_parameter('model_path', '')
        self.declare_parameter('face_model_path', '')
        self.declare_parameter('object_model_path', '')
        self.declare_parameter('enable_face_detector', True)
        self.declare_parameter('enable_object_detector', True)
        self.declare_parameter('min_hand_detection_confidence', 0.5)
        self.declare_parameter('min_face_detection_confidence', 0.5)
        self.declare_parameter('object_score_threshold', 0.4)
        self.declare_parameter('wave_window_size', 10)
        self.declare_parameter('wave_oscillation_threshold', 0.15)
        # 표시할 object 종류 (COCO 클래스명, 콤마 구분)
        self.declare_parameter(
            'object_categories',
            'dining table,chair,couch,bench,person,laptop,cup,bottle')

        # ── perception 파라미터 ───────────────────────────
        self.declare_parameter('mount_inverted', False)
        self.declare_parameter('mirror_horizontal', False)
        self.declare_parameter('pan_sign', 1)
        self.declare_parameter('tilt_sign', 1)
        self.declare_parameter('yaw_offset_rad', 0.0)
        self.declare_parameter('fov_h_deg', 60.0)
        self.declare_parameter('fov_v_deg', 45.0)
        self.declare_parameter('kp_pan', 0.4)
        self.declare_parameter('kp_tilt', 0.3)
        self.declare_parameter('lock_tolerance_deg', 2.0)
        self.declare_parameter('lock_hold_frames', 5)
        self.declare_parameter('hold_lost_frames', 15)
        self.declare_parameter('up_threshold', 0.4)
        self.declare_parameter('search_pan_amplitude_deg', 60.0)
        self.declare_parameter('search_period_sec', 8.0)
        self.declare_parameter('search_tilt_center_deg', 0.0)
        self.declare_parameter('cooldown_sec', 5.0)

        image_topic = str(self.get_parameter('image_topic').value)
        servo_state_topic = str(self.get_parameter('servo_state_topic').value)
        cmd_topic = str(self.get_parameter('cmd_pan_tilt_topic').value)
        enable_topic = str(self.get_parameter('enable_topic').value)
        event_topic = str(self.get_parameter('event_topic').value)
        enable_default = bool(self.get_parameter('enable_default').value)

        model_path = str(self.get_parameter('model_path').value)
        face_model_path = str(self.get_parameter('face_model_path').value)
        obj_model_path = str(self.get_parameter('object_model_path').value)
        self._enable_face = bool(self.get_parameter('enable_face_detector').value)
        self._enable_object = bool(self.get_parameter('enable_object_detector').value)
        min_hand_conf = float(self.get_parameter('min_hand_detection_confidence').value)
        min_face_conf = float(self.get_parameter('min_face_detection_confidence').value)
        obj_score_thresh = float(self.get_parameter('object_score_threshold').value)
        wave_window = int(self.get_parameter('wave_window_size').value)
        wave_osc = float(self.get_parameter('wave_oscillation_threshold').value)
        obj_cats_csv = str(self.get_parameter('object_categories').value)
        self._object_categories = {c.strip().lower() for c in obj_cats_csv.split(',') if c.strip()}

        params = PerceptionParams(
            mount_inverted=bool(self.get_parameter('mount_inverted').value),
            mirror_horizontal=bool(self.get_parameter('mirror_horizontal').value),
            pan_sign=int(self.get_parameter('pan_sign').value),
            tilt_sign=int(self.get_parameter('tilt_sign').value),
            yaw_offset_rad=float(self.get_parameter('yaw_offset_rad').value),
            fov_h_deg=float(self.get_parameter('fov_h_deg').value),
            fov_v_deg=float(self.get_parameter('fov_v_deg').value),
            kp_pan=float(self.get_parameter('kp_pan').value),
            kp_tilt=float(self.get_parameter('kp_tilt').value),
            lock_tolerance_deg=float(self.get_parameter('lock_tolerance_deg').value),
            lock_hold_frames=int(self.get_parameter('lock_hold_frames').value),
            hold_lost_frames=int(self.get_parameter('hold_lost_frames').value),
            up_threshold=float(self.get_parameter('up_threshold').value),
            search_pan_amplitude_deg=float(self.get_parameter('search_pan_amplitude_deg').value),
            search_period_sec=float(self.get_parameter('search_period_sec').value),
            search_tilt_center_deg=float(self.get_parameter('search_tilt_center_deg').value),
            cooldown_sec=float(self.get_parameter('cooldown_sec').value),
        )

        # ── mediapipe init ────────────────────────────────
        if not model_path:
            # default = omx_reactor 패키지 share 의 모델 재사용
            try:
                model_path = str(
                    Path(get_package_share_directory('omx_reactor'))
                    / 'models' / 'gesture' / 'gesture_recognizer.task'
                )
            except Exception as e:
                self.get_logger().error(f'omx_reactor share dir 찾기 실패: {e}')
                raise

        import mediapipe as mp
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision

        base_opts = mp_python.BaseOptions(model_asset_path=model_path)
        options = vision.GestureRecognizerOptions(
            base_options=base_opts,
            num_hands=1,
            min_hand_detection_confidence=min_hand_conf,
        )
        self._recognizer = vision.GestureRecognizer.create_from_options(options)
        self._mp_image_cls = mp.Image
        self._mp_image_fmt = mp.ImageFormat.SRGB

        # FaceDetector (BlazeFace) — bbox 만
        self._face_detector = None
        if self._enable_face:
            if not face_model_path:
                face_model_path = str(
                    Path(get_package_share_directory('scout_reactor'))
                    / 'models' / 'blaze_face_short_range.tflite'
                )
            face_options = vision.FaceDetectorOptions(
                base_options=mp_python.BaseOptions(model_asset_path=face_model_path),
                min_detection_confidence=min_face_conf,
            )
            self._face_detector = vision.FaceDetector.create_from_options(face_options)
            self.get_logger().info(f'face model: {face_model_path}')

        # ObjectDetector (EfficientDet Lite0, COCO 80 class)
        self._obj_detector = None
        if self._enable_object:
            if not obj_model_path:
                obj_model_path = str(
                    Path(get_package_share_directory('scout_reactor'))
                    / 'models' / 'efficientdet_lite0.tflite'
                )
            obj_options = vision.ObjectDetectorOptions(
                base_options=mp_python.BaseOptions(model_asset_path=obj_model_path),
                score_threshold=obj_score_thresh,
                max_results=10,
            )
            self._obj_detector = vision.ObjectDetector.create_from_options(obj_options)
            self.get_logger().info(f'object model: {obj_model_path}, categories={self._object_categories}')

        # ── perception + wave ────────────────────────────
        self._perception = CallPerception(params)
        self._wave = WaveDetector(window_size=wave_window, oscillation_threshold=wave_osc)
        self._params = params
        self._bridge = CvBridge()

        # ── state ────────────────────────────────────────
        self._servo_pan_rad: float = 0.0
        self._servo_tilt_rad: float = 0.0
        self._enable: bool = enable_default

        # ── pubs / subs ──────────────────────────────────
        latched_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )

        self._cmd_pub = self.create_publisher(JointState, cmd_topic, 10)
        self._event_pub = self.create_publisher(String, event_topic, 10)
        # 손 인식 + state overlay 영상 — dashboard 가 이걸 보면 mediapipe 검출이 보임
        self._annotated_pub = self.create_publisher(
            Image, '/scout_cam/image_annotated', 10)
        self._state_pub = self.create_publisher(String, '/call/state', 10)
        self.create_subscription(Image, image_topic, self._on_image, 1)
        self.create_subscription(JointState, servo_state_topic, self._on_servo_state, 10)
        self.create_subscription(Bool, enable_topic, self._on_enable, latched_qos)

        self.get_logger().info(
            f'call_detector_node ready — model={model_path}, '
            f'enable_default={enable_default}, mount_inverted={params.mount_inverted}'
        )

    # ── 콜백 ──────────────────────────────────────────
    def _on_servo_state(self, msg: JointState):
        try:
            pan_idx = msg.name.index('pan')
            tilt_idx = msg.name.index('tilt')
            self._servo_pan_rad = float(msg.position[pan_idx])
            self._servo_tilt_rad = float(msg.position[tilt_idx])
        except (ValueError, IndexError):
            return

    def _on_enable(self, msg: Bool):
        new_state = bool(msg.data)
        if new_state != self._enable:
            self.get_logger().info(f'enable: {self._enable} → {new_state}')
        self._enable = new_state

    def _on_image(self, msg: Image):
        # 1. bridge → ndarray (BGR)
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().warning(
                f'cv_bridge 변환 실패: {e}', throttle_duration_sec=5.0)
            return

        # 2. mount/mirror 보정
        if self._params.mount_inverted or self._params.mirror_horizontal:
            bgr = preprocess_image(
                bgr,
                mount_inverted=self._params.mount_inverted,
                mirror_horizontal=self._params.mirror_horizontal,
            )

        # 3. mediapipe — gesture(hand), face, object 3개 detector
        rgb = bgr[:, :, ::-1].copy()
        try:
            mp_img = self._mp_image_cls(image_format=self._mp_image_fmt, data=rgb)
            result = self._recognizer.recognize(mp_img)
        except Exception as e:
            self.get_logger().warning(
                f'GestureRecognizer recognize 실패: {e}', throttle_duration_sec=5.0)
            return

        face_result = None
        if self._face_detector is not None:
            try:
                mp_img2 = self._mp_image_cls(image_format=self._mp_image_fmt, data=rgb)
                face_result = self._face_detector.detect(mp_img2)
            except Exception as e:
                self.get_logger().warning(
                    f'FaceDetector 실패: {e}', throttle_duration_sec=5.0)

        obj_result = None
        if self._obj_detector is not None:
            try:
                mp_img3 = self._mp_image_cls(image_format=self._mp_image_fmt, data=rgb)
                obj_result = self._obj_detector.detect(mp_img3)
            except Exception as e:
                self.get_logger().warning(
                    f'ObjectDetector 실패: {e}', throttle_duration_sec=5.0)

        hand_det = self._extract_hand_detection(result)

        # 손 + 얼굴 + 객체 overlay 그리기 + state 텍스트
        annotated = self._draw_overlay(bgr, result, hand_det, face_result, obj_result)

        # 디버그 log (1Hz throttle) — perception 입력/state 가시화
        if hand_det is None:
            self.get_logger().info('hand: NONE — mediapipe 미감지',
                                   throttle_duration_sec=1.0)
        else:
            self.get_logger().info(
                f'hand: gesture={hand_det.gesture_name}, '
                f'wrist=({hand_det.wrist_x_norm:.2f}, {hand_det.wrist_y_norm:.2f}), '
                f'wave={hand_det.wave_active}, conf={hand_det.confidence:.2f}',
                throttle_duration_sec=1.0)

        # 4. perception tick
        servo_state_deg = ServoCmdDeg(
            pan_deg=math.degrees(self._servo_pan_rad),
            tilt_deg=math.degrees(self._servo_tilt_rad),
        )
        t_now = time.time()
        outcome = self._perception.tick(
            hand_detection=hand_det,
            servo_state_deg=servo_state_deg,
            t_now=t_now,
            enable=self._enable,
        )

        self._state_pub.publish(String(data=outcome.state.value))

        # state log (2Hz)
        self.get_logger().info(
            f'state={outcome.state.value}, '
            f'cmd=({outcome.cmd.pan_deg:+.1f}, {outcome.cmd.tilt_deg:+.1f})'
            if outcome.cmd else f'state={outcome.state.value}, cmd=None',
            throttle_duration_sec=2.0)

        # 5. cmd publish
        if outcome.cmd is not None:
            cmd_msg = JointState()
            cmd_msg.header.stamp = self.get_clock().now().to_msg()
            cmd_msg.name = ['pan', 'tilt']
            cmd_msg.position = [
                math.radians(outcome.cmd.pan_deg),
                math.radians(outcome.cmd.tilt_deg),
            ]
            self._cmd_pub.publish(cmd_msg)

        # 6. annotated image publish (every frame)
        try:
            ann_msg = self._bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            ann_msg.header.stamp = msg.header.stamp
            ann_msg.header.frame_id = msg.header.frame_id
            self._annotated_pub.publish(ann_msg)
        except Exception as e:
            self.get_logger().warning(
                f'annotated publish 실패: {e}', throttle_duration_sec=5.0)

        # 7. event publish (LOCKED 진입 첫 tick 만)
        if outcome.event is not None:
            payload = {
                'ts': t_now,
                'event_type': 'call',
                'source': 'scout_cam.call_detector',
                'confidence': outcome.event.confidence,
                'bearing_rad': outcome.event.bearing_rad,
                'tilt_rad': outcome.event.tilt_rad,
                'lock_duration_ms': outcome.event.lock_duration_ms,
            }
            ev_msg = String()
            ev_msg.data = json.dumps(payload)
            self._event_pub.publish(ev_msg)
            self.get_logger().info(
                f'▶ /call/event bearing={outcome.event.bearing_rad:+.3f} rad '
                f'({math.degrees(outcome.event.bearing_rad):+.1f}°), '
                f'conf={outcome.event.confidence:.2f}'
            )

    # ── 21 hand landmark + classify 결과 overlay ───────
    _HAND_CONN = (
        (0, 1), (1, 2), (2, 3), (3, 4),         # thumb
        (0, 5), (5, 6), (6, 7), (7, 8),         # index
        (5, 9), (9, 10), (10, 11), (11, 12),    # middle
        (9, 13), (13, 14), (14, 15), (15, 16),  # ring
        (13, 17), (17, 18), (18, 19), (19, 20), # pinky
        (0, 17),                                # palm
    )

    def _draw_overlay(self, bgr, mp_result, hand_det, face_result=None, obj_result=None):
        import cv2
        out = bgr.copy()
        h, w = out.shape[:2]
        # face (cyan)
        n_faces = 0
        if face_result is not None and face_result.detections:
            n_faces = len(face_result.detections)
            for det in face_result.detections:
                bb = det.bounding_box
                x0, y0 = bb.origin_x, bb.origin_y
                x1, y1 = x0 + bb.width, y0 + bb.height
                cv2.rectangle(out, (x0, y0), (x1, y1), (255, 200, 0), 2)
                score = det.categories[0].score if det.categories else 0.0
                cv2.putText(out, f'face {score:.2f}', (x0, max(15, y0 - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 200, 0), 2, cv2.LINE_AA)
        # objects (filter by category_allowlist)
        n_objs_shown = 0
        if obj_result is not None and obj_result.detections:
            for det in obj_result.detections:
                if not det.categories:
                    continue
                cat = det.categories[0]
                name = cat.category_name.lower()
                if name not in self._object_categories:
                    continue
                bb = det.bounding_box
                x0, y0 = bb.origin_x, bb.origin_y
                x1, y1 = x0 + bb.width, y0 + bb.height
                # color: dining table = 빨강, person = 노랑, 기타 = 마젠타
                if 'table' in name:
                    color = (0, 0, 220)
                elif name == 'person':
                    color = (0, 220, 220)
                else:
                    color = (220, 0, 220)
                cv2.rectangle(out, (x0, y0), (x1, y1), color, 2)
                cv2.putText(out, f'{name} {cat.score:.2f}',
                            (x0, max(15, y0 - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2, cv2.LINE_AA)
                n_objs_shown += 1
        # hand (green)
        if mp_result.hand_landmarks:
            lms = mp_result.hand_landmarks[0]
            xs = [int(p.x * w) for p in lms]
            ys = [int(p.y * h) for p in lms]
            # bbox
            x0, x1 = max(0, min(xs) - 10), min(w, max(xs) + 10)
            y0, y1 = max(0, min(ys) - 10), min(h, max(ys) + 10)
            cv2.rectangle(out, (x0, y0), (x1, y1), (0, 255, 0), 2)
            # connections
            for a, b in self._HAND_CONN:
                cv2.line(out, (xs[a], ys[a]), (xs[b], ys[b]), (0, 255, 0), 2)
            # points
            for x, y in zip(xs, ys):
                cv2.circle(out, (x, y), 3, (0, 200, 255), -1)
            # wrist 강조
            cv2.circle(out, (xs[0], ys[0]), 6, (0, 0, 255), 2)
        # state 텍스트
        state_str = self._perception.state.value
        raised = '?'
        if hand_det is not None:
            from scout_reactor.call_perception import classify_hand_raise
            r = classify_hand_raise(
                gesture_name=hand_det.gesture_name,
                wrist_y_norm=hand_det.wrist_y_norm,
                wave_active=hand_det.wave_active,
                up_threshold=self._params.up_threshold,
            )
            raised = 'YES' if r else 'no'
        lines = [
            f'state: {state_str}',
            f'raised: {raised}',
            f'faces: {n_faces}  objs: {n_objs_shown}',
        ]
        if hand_det is not None:
            lines.append(
                f'g={hand_det.gesture_name} '
                f'wy={hand_det.wrist_y_norm:.2f} '
                f'wave={hand_det.wave_active} '
                f'c={hand_det.confidence:.2f}'
            )
        else:
            lines.append('hand: NONE')
        y = 22
        for ln in lines:
            cv2.putText(out, ln, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(out, ln, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (255, 255, 255), 1, cv2.LINE_AA)
            y += 22
        return out

    # ── mediapipe 결과 → HandDetection ─────────────────
    def _extract_hand_detection(self, result) -> HandDetection | None:
        if not result.hand_landmarks:
            return None

        gesture_name: str | None = None
        confidence = 0.0
        if result.gestures and result.gestures[0]:
            cat = result.gestures[0][0]
            gesture_name = str(cat.category_name)
            confidence = float(cat.score)

        wrist = result.hand_landmarks[0][0]  # idx 0 = WRIST
        wrist_x = float(wrist.x)
        wrist_y = float(wrist.y)

        self._wave.update(wrist_x)
        wave_active = self._wave.is_waving()

        return HandDetection(
            wrist_x_norm=wrist_x, wrist_y_norm=wrist_y,
            gesture_name=gesture_name, confidence=confidence,
            wave_active=wave_active,
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CallDetectorNode()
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
