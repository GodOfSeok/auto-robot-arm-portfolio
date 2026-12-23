"""자율주행 + 팔 관문을 한 번에 켠다 (계획 A, 대회 · 합동 시험용).

    ros2 launch arm_gate self_driving_with_arm.launch.py
    ros2 launch arm_gate self_driving_with_arm.launch.py model:=traffic_sign_custom   # 자율주행 인자도 그대로

하는 일
  1) self_driving.launch.py 를 그대로 켜되, 자율주행의 속도 명령만 /arm_gate/cmd_vel_in 으로 돌린다
     (cmd_vel_out 인자. 다른 노드 — 바퀴 컨트롤러 등 — 는 그대로)
  2) 관문(arm_gate)이 그 명령을 받아 팔의 신호대로 통과 · 감속 · 정지시켜 /controller/cmd_vel 로 보낸다

팔 없이 자율주행만 할 때는 예전처럼: ros2 launch self_driving self_driving.launch.py  (관문 없이 바로 바퀴로)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

GATE_IN = "/arm_gate/cmd_vel_in"


def generate_launch_description():
    slow_speed = LaunchConfiguration("arm_slow_speed")
    safety_sec = LaunchConfiguration("arm_safety_sec")

    self_driving = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("self_driving"), "launch", "self_driving.launch.py")),
        launch_arguments={"cmd_vel_out": GATE_IN}.items(),
    )
    gate = Node(
        package="arm_gate",
        executable="arm_gate",
        output="screen",
        parameters=[{
            "in_topic": GATE_IN,
            "out_topic": "/controller/cmd_vel",
            "slow_speed": slow_speed,
            "safety_sec": safety_sec,
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("arm_slow_speed", default_value="0.1", description="slow 일 때 최고 속도 (m/s)"),
        DeclareLaunchArgument("arm_safety_sec", default_value="60.0", description="stop 후 안전장치 시간 (초)"),
        gate,
        self_driving,
    ])
