"""카메라 없이 보드 버튼과 바퀴 제어 통신만 유지한다. 이동 명령은 보내지 않는다."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    path = (get_package_share_directory('controller') if os.environ.get('need_compile') == 'True'
            else '/home/ubuntu/ros2_ws/src/driver/controller')
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(path, 'launch/controller.launch.py')))])
