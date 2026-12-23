import os
from glob import glob

from setuptools import setup

package_name = 'arm_gate'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # "ros2 launch arm_gate self_driving_with_arm.launch.py"
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='차 ↔ 팔 관문 (팔 신호대로 속도 명령 통과 · 감속 · 정지)',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            # ros2 run arm_gate arm_gate
            'arm_gate = arm_gate.gate:main',
            # ros2 run arm_gate selftest  (관문 자동 점검)
            'selftest = arm_gate.selftest:main',
        ],
    },
)
