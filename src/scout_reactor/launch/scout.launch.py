"""scout.launch.py — scout_cam + scout_servo + call_motion_dispatcher 통합.

ros2 launch scout_reactor scout.launch.py \\
    [scout_cam_device:=/dev/video4] \\
    [scout_cam_pixel_format:=YUYV] \\
    [scout_cam_size:='[640,480]'] \\
    [arduino_port:=/dev/serial/by-id/usb-Arduino__www.arduino.cc__Arduino_Uno_*-if00] \\
    [calib_path:=$HOME/scout_reactor/config/scout_servo_calib.yaml] \\
    [dispatcher:=on|off]   (default on — OMX 안 떠있으면 wait warn 후 noop)

토픽/액션:
  /scout_cam/image_raw          (sensor_msgs/Image)
  /scout_cam/image_raw/compressed
  /scout_cam/cmd_pan_tilt       (sensor_msgs/JointState, name=[pan, tilt], rad)
  /scout_cam/servo_state        (sensor_msgs/JointState, 50Hz)
  /call/event                   (std_msgs/String JSON — perception 측이 발행)
  /arm_controller/follow_joint_trajectory  (action — OMX action server)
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
    dispatch_arg = DeclareLaunchArgument(
        'dispatcher', default_value='on',
        description='on|off — call_motion_dispatcher 함께 띄울지 (OMX action server 필요)')
    dashboard_arg = DeclareLaunchArgument(
        'dashboard', default_value='on',
        description='on|off — scout_cam 전용 dashboard 인스턴스 (port 7701)')
    dashboard_port_arg = DeclareLaunchArgument(
        'dashboard_port', default_value='7701',
        description='scout dashboard HTTP port (default 7701, omx_reactor 의 7700 회피)')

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

    call_dispatcher = Node(
        package='scout_reactor', executable='call_motion_dispatcher',
        name='call_motion_dispatcher', output='both',
        parameters=[{
            'event_topic': '/call/event',
            'action_name': '/arm_controller/follow_joint_trajectory',
            'wait_action_sec': 5.0,
        }],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('dispatcher'), "' == 'on'"
        ])),
    )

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
            'mirror_horizontal': True,    # 좌우 반전 (selfie mirror)
            'pan_sign': 1,
            'tilt_sign': 1,
            'yaw_offset_rad': 0.0,
            # ── perception 튜닝 (실 hardware 로그 기반) ──
            'up_threshold': 0.85,         # default 0.4 → wrist_y < 0.85 면 raised (영상 아래쪽 잡혀도 OK)
            'hold_lost_frames': 30,       # default 15 → mediapipe 가끔 놓치는 frame 더 여유
            'lock_tolerance_deg': 12.0,   # default 2 → P-control 수렴 여유 (FOV ~30% 까지 OK)
            'lock_hold_frames': 2,        # default 5 → 2 frame 만 안정하면 lock (~200ms @ 10fps)
            # SEARCH 진폭 줄임 — 사용자가 항상 frame 안에 보이도록
            'search_pan_amplitude_deg': 30.0,   # default 60
            'search_period_sec': 12.0,           # default 8 → 천천히 (mediapipe lag 대응)
            # P-control gain 증가 — 빠른 수렴
            'kp_pan': 0.6,                # default 0.4
            'kp_tilt': 0.4,               # default 0.3
        }],
    )

    # scout_cam 전용 dashboard (별 인스턴스, omx_reactor dashboard_node 재사용).
    # omx_reactor 의 기존 dashboard (port 7700, 그립퍼 카메라) 는 그대로,
    # 이건 별 port 7701 로 scout_cam 영상 + 같은 ROS 상태 시각화.
    scout_dashboard = Node(
        package='omx_reactor', executable='dashboard_node',
        name='scout_dashboard_node', output='both',
        parameters=[{
            'http_port': LaunchConfiguration('dashboard_port'),
            # raw 영상 대신 annotated (hand landmark + state overlay) 영상 표시
            'mjpeg_input_topic': '/scout_cam/image_annotated',
        }],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('dashboard'), "' == 'on'"
        ])),
    )

    return LaunchDescription([
        cam_device_arg, cam_format_arg, cam_size_arg,
        arduino_arg, calib_arg, dispatch_arg,
        dashboard_arg, dashboard_port_arg,
        v4l2_camera, scout_servo, call_dispatcher, call_detector,
        scout_dashboard,
    ])
