"""palm.launch.py — 원본 scout.launch.py 의 perception/tracking/dashboard 그대로 +
손바닥 감지 시 omx_reactor NOD 발동용 bridge (palm_gesture_node) 추가.
call_motion_dispatcher (CALL_RESPONSE 회전+NOD×2 송신) 만 제외 — NOD 만 원하므로.

ros2 launch scout_reactor palm.launch.py \\
    [scout_cam_device:=/dev/video4] \\
    [scout_cam_pixel_format:=YUYV] \\
    [scout_cam_size:='[640,480]'] \\
    [arduino_port:=/dev/serial/by-id/usb-Arduino__www.arduino.cc__Arduino_Uno_*-if00] \\
    [calib_path:=$HOME/scout_reactor/config/scout_servo_calib.yaml] \\
    [dashboard:=on|off]   (default on, port 7701)
    [cooldown_sec:=3.0]
    [min_confidence:=0.5]

토픽:
  /scout_cam/image_raw           — sensor_msgs/Image
  /scout_cam/image_annotated     — sensor_msgs/Image (hand/face/state overlay)
  /scout_cam/cmd_pan_tilt        — sensor_msgs/JointState (call_detector 의 SEARCH/lock-on)
  /scout_cam/servo_state         — sensor_msgs/JointState 50Hz
  /call/event                    — std_msgs/String JSON (LOCKED 시. 본 launch 는 사용 X)
  /gesture/event                 — std_msgs/String JSON (palm_gesture_node 가 'thumb_up')
"""
from __future__ import annotations

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    default_calib = os.path.expanduser('~/scout_reactor/config/scout_servo_calib.yaml')

    cam_device_arg = DeclareLaunchArgument(
        'scout_cam_device', default_value='/dev/video4',
        description='scout_cam V4L2 device (USB 2.0 PTZ camera)')
    cam_format_arg = DeclareLaunchArgument(
        'scout_cam_pixel_format', default_value='YUYV',
        description='scout_cam pixel format (YUYV|MJPG)')
    cam_size_arg = DeclareLaunchArgument(
        'scout_cam_size', default_value='[640,480]',
        description='scout_cam image size as ROS 2 array literal')
    arduino_arg = DeclareLaunchArgument(
        'arduino_port',
        default_value='/dev/serial/by-id/usb-Arduino__www.arduino.cc__Arduino_Uno_12724551266420810881-if00',
        description='Arduino Uno (scout_servo) serial port (by-id symlink — USB enumeration swap 무관)')
    calib_arg = DeclareLaunchArgument(
        'calib_path', default_value=default_calib,
        description='Path to scout_servo_calib.yaml')
    dashboard_arg = DeclareLaunchArgument(
        'dashboard', default_value='on',
        description='on|off — scout_cam 전용 dashboard 인스턴스 (port 7701)')
    dashboard_port_arg = DeclareLaunchArgument(
        'dashboard_port', default_value='7701',
        description='scout dashboard HTTP port (default 7701)')
    cooldown_arg = DeclareLaunchArgument(
        'cooldown_sec', default_value='3.0',
        description='palm_gesture_node thumb_up 재발행 cooldown (초)')
    minconf_arg = DeclareLaunchArgument(
        'min_confidence', default_value='0.5',
        description='Open_Palm gesture 최소 confidence')

    v4l2_camera = Node(
        package='v4l2_camera', executable='v4l2_camera_node',
        name='scout_cam', output='both',
        remappings=[
            ('image_raw', '/scout_cam/image_raw'),
            ('image_raw/compressed', '/scout_cam/image_raw/compressed'),
        ],
        parameters=[{
            'video_device': LaunchConfiguration('scout_cam_device'),
            'pixel_format': LaunchConfiguration('scout_cam_pixel_format'),
            'image_size': LaunchConfiguration('scout_cam_size'),
            'camera_frame_id': 'scout_cam',
        }],
    )

    scout_servo = Node(
        package='scout_reactor', executable='scout_servo_node',
        name='scout_servo_node', output='both',
        parameters=[{
            'serial_port': LaunchConfiguration('arduino_port'),
            'baud': 115200,
            'calib_path': LaunchConfiguration('calib_path'),
            'cmd_topic': '/scout_cam/cmd_pan_tilt',
            'state_topic': '/scout_cam/servo_state',
            'state_publish_rate_hz': 50.0,
            'cmd_rate_limit_hz': 20.0,
        }],
    )

    # 원본 scout.launch.py 의 call_detector_node — face/hand/object 검출 + 추적 +
    # lock-on FSM. /call/event 도 발행 (LOCKED 시) 하지만 본 launch 는 dispatcher 없음 —
    # /call/event 는 dashboard 모니터링용 정도. NOD 발동은 palm_gesture_node 가 담당.
    call_detector = Node(
        package='scout_reactor', executable='call_detector_node',
        name='call_detector_node', output='both',
        parameters=[{
            'image_topic': '/scout_cam/image_raw',
            'servo_state_topic': '/scout_cam/servo_state',
            'cmd_pan_tilt_topic': '/scout_cam/cmd_pan_tilt',
            'enable_topic': '/call/enable',
            'event_topic': '/call/event',
            'enable_default': True,
            'mount_inverted': False,
            'mirror_horizontal': True,
            'pan_sign': 1,
            'tilt_sign': 1,
            'yaw_offset_rad': 0.0,
            'up_threshold': 0.85,
            'hold_lost_frames': 30,
            'lock_tolerance_deg': 12.0,
            'lock_hold_frames': 2,
            'search_pan_amplitude_deg': 30.0,
            'search_period_sec': 12.0,
            'kp_pan': 0.6,
            'kp_tilt': 0.4,
        }],
    )

    palm_gesture = Node(
        package='scout_reactor', executable='palm_gesture_node',
        name='palm_gesture_node', output='both',
        parameters=[{
            'image_topic': '/scout_cam/image_raw',
            'event_topic': '/gesture/event',
            'emit_event_type': 'thumb_up',
            'cooldown_sec': LaunchConfiguration('cooldown_sec'),
            'min_confidence': LaunchConfiguration('min_confidence'),
        }],
    )

    # scout_cam 전용 dashboard (별 인스턴스, omx_reactor dashboard_node 재사용).
    # annotated 영상 (hand landmark + state overlay) 표시 — 7700 (omx) 와 분리.
    scout_dashboard = Node(
        package='omx_reactor', executable='dashboard_node',
        name='scout_dashboard_node', output='both',
        parameters=[{
            'http_port': LaunchConfiguration('dashboard_port'),
            'mjpeg_input_topic': '/scout_cam/image_annotated',
        }],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('dashboard'), "' == 'on'"
        ])),
    )

    return LaunchDescription([
        cam_device_arg, cam_format_arg, cam_size_arg,
        arduino_arg, calib_arg,
        dashboard_arg, dashboard_port_arg,
        cooldown_arg, minconf_arg,
        v4l2_camera, scout_servo, call_detector, palm_gesture, scout_dashboard,
    ])
