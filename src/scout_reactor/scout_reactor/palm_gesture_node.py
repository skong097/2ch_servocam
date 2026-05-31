"""palm_gesture_node — /scout_cam/image_raw 에서 손바닥 (Open_Palm) 인식 시
omx_reactor 의 NOD 트리거 (event_type='thumb_up') 를 /gesture/event 로 publish.

scout_reactor 의 단순화 모드 — servo/FSM/CALL_RESPONSE 우회. 손바닥 보이면 NOD.
mediapipe GestureRecognizer 모델은 omx_reactor 패키지 share 의 것 재사용.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class PalmGestureNode(Node):

    def __init__(self):
        super().__init__('palm_gesture_node')
        self.declare_parameter('image_topic', '/scout_cam/image_raw')
        self.declare_parameter('event_topic', '/gesture/event')
        self.declare_parameter('emit_event_type', 'thumb_up')
        self.declare_parameter('cooldown_sec', 3.0)
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('model_path', '')

        img_topic = str(self.get_parameter('image_topic').value)
        event_topic = str(self.get_parameter('event_topic').value)
        self._emit_type = str(self.get_parameter('emit_event_type').value)
        self._cooldown = float(self.get_parameter('cooldown_sec').value)
        self._min_conf = float(self.get_parameter('min_confidence').value)
        model_path = str(self.get_parameter('model_path').value)

        if not model_path:
            model_path = str(
                Path(get_package_share_directory('omx_reactor'))
                / 'models' / 'gesture' / 'gesture_recognizer.task'
            )

        import mediapipe as mp
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision

        base_options = mp_python.BaseOptions(model_asset_path=model_path)
        options = vision.GestureRecognizerOptions(
            base_options=base_options,
            num_hands=1,
            min_hand_detection_confidence=self._min_conf,
        )
        self._recognizer = vision.GestureRecognizer.create_from_options(options)
        self._mp_image_cls = mp.Image
        self._mp_image_fmt = mp.ImageFormat.SRGB

        self._last_emit_t: float = 0.0

        self._bridge = CvBridge()
        self.create_subscription(Image, img_topic, self._on_image, 1)
        self._pub = self.create_publisher(String, event_topic, 10)

        self.get_logger().info(
            f'palm_gesture_node ready — {img_topic} → {event_topic} '
            f'(emit "{self._emit_type}" on Open_Palm, cooldown={self._cooldown}s, '
            f'min_conf={self._min_conf}, model={model_path})'
        )

    def _on_image(self, msg: Image):
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            rgb = bgr[:, :, ::-1].copy()
            mp_img = self._mp_image_cls(image_format=self._mp_image_fmt, data=rgb)
            result = self._recognizer.recognize(mp_img)
        except Exception as e:
            self.get_logger().warning(
                f'GestureRecognizer recognize 실패: {e}',
                throttle_duration_sec=5.0,
            )
            return

        if not result.hand_landmarks or not result.gestures or not result.gestures[0]:
            return

        cat = result.gestures[0][0]
        gesture_name = str(cat.category_name)
        confidence = float(cat.score)

        if gesture_name != 'Open_Palm' or confidence < self._min_conf:
            return

        t_now = time.time()
        if (t_now - self._last_emit_t) < self._cooldown:
            return
        self._last_emit_t = t_now

        payload = {
            'ts': t_now,
            'event_type': self._emit_type,
            'confidence': confidence,
            'source': 'scout_cam.palm_gesture',
            'gesture': gesture_name,
        }
        out = String()
        out.data = json.dumps(payload)
        self._pub.publish(out)
        self.get_logger().info(
            f'▶ {self._emit_type} (Open_Palm conf={confidence:.2f}) → {self._pub.topic_name}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PalmGestureNode()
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
