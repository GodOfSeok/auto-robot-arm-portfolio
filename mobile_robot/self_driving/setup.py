import os
from glob import glob
from setuptools import setup

package_name = 'self_driving'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # launch 폴더의 파일을 설치 → "ros2 launch self_driving self_driving.launch.py"
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='자율주행 기준본',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            # ros2 run self_driving self_driving
            'self_driving = self_driving.self_driving:main',
        ],
    },
)
