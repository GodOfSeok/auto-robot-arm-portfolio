"""보드 버튼 출발. LED는 공통 self_driving.launch.py에서 한 번만 켠다."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('self_driving'), 'launch/self_driving.launch.py')),
        launch_arguments={'start_controller': 'false', 'button_start': 'false',
                          'start_light_check': 'true', 'model': 'traffic_sign_custom',
                          'speed': '0.6'}.items())])
