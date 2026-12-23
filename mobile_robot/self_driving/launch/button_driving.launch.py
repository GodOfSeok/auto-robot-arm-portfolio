"""웹 실행 버튼 없이 카메라·바퀴·인식을 준비하고 보드 시작 버튼을 기다린다."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('self_driving'), 'launch', 'self_driving.launch.py')),
            launch_arguments={
                'button_start': 'true',
                'model': 'traffic_sign_custom',
                'speed': '0.25',  # 버튼 출발 모드의 기본 주행 속도: 초당 25cm
            }.items()),
    ])
