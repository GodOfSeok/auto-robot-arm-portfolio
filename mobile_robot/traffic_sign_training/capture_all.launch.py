"""표지판 촬영용: 카메라 + 모터 + 조종 + 브라우저 영상 중계를 한 번에 켜기

사용법 (🐳 컨테이너):
    ros2 launch ~/ros2_ws/capture_all.launch.py
    ros2 launch ~/ros2_ws/capture_all.launch.py max_linear:=0.1 max_angular:=0.4   # 속도 바꾸기

조이스틱 속도 (강사님 기본값 max_linear 0.5, max_angular 2.0 → 촬영용으로 느리게):
    max_linear  : 앞뒤·좌우 최고 속도 (m/s)   기본 0.05 (강사님 값의 1/10)
    max_angular : 제자리 회전 최고 속도 (rad/s) 기본 0.2 (강사님 값의 1/10)

노트북 크롬에서 미리보기:
    http://<파이IP>:8080/stream?topic=/ascamera/camera_publisher/rgb0/image

끄기: 이 터미널에서 Ctrl + C (모두 함께 꺼짐)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    # 강사님 self_driving.launch.py 와 같은 방식으로 패키지 위치 찾기
    if os.environ.get('need_compile') == 'True':
        peripherals_path = get_package_share_directory('peripherals')
        controller_path = get_package_share_directory('controller')
    else:
        peripherals_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_path = '/home/ubuntu/ros2_ws/src/driver/controller'

    def include(path, args=None, condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments=(args or {}).items(), **({'condition': condition} if condition else {}))

    return LaunchDescription([
        DeclareLaunchArgument('max_linear', default_value='0.05'),
        DeclareLaunchArgument('max_angular', default_value='0.2'),
        DeclareLaunchArgument('start_controller', default_value='true'),

        # ① 카메라
        include(os.path.join(peripherals_path, 'launch/depth_camera.launch.py')),
        # ② 모터 (cmd_vel → 바퀴)
        include(os.path.join(controller_path, 'launch/controller.launch.py'),
                condition=IfCondition(LaunchConfiguration('start_controller'))),
        # ③ 게임패드 조종 (스틱 → cmd_vel), 촬영용으로 느리게
        include(os.path.join(peripherals_path, 'launch/joystick_control.launch.py'), {
            'max_linear': LaunchConfiguration('max_linear'),
            'max_angular': LaunchConfiguration('max_angular'),
        }),
        # ④ 노트북 브라우저로 영상 보내기 (포트 8080)
        Node(package='web_video_server', executable='web_video_server', output='screen'),
    ])
