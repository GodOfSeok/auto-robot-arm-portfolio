"""웹·버튼·팔과 함께 주행이 모두 사용하는 LED 실행 설정."""
import os

from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration


DEFAULT_LIGHTS_DIR = '/home/ubuntu/ros2_ws/car_lights/lights'
LIGHT_PROGRAMS = (
    ('lights', 'true', 'breadboard_node.py', 'breadboard_lights'),
    ('car_lights', 'true', 'car_light_node.py', 'car_board_lights'),
)


def light_arguments():
    return [
        *[DeclareLaunchArgument(arg, default_value=default)
          for arg, default, *_ in LIGHT_PROGRAMS],
        DeclareLaunchArgument('lights_dir', default_value=DEFAULT_LIGHTS_DIR),
    ]


def light_plan(options, lights_dir, exists=os.path.isfile):
    """공통 설정으로 불빛 실행 목록을 만든다. 누락은 경고하고 주행을 유지한다."""
    run, notes = [], []
    for arg, default, script, name in LIGHT_PROGRAMS:
        value = str(options.get(arg, default)).strip().lower()
        if value in ('false', '0', 'no', 'off'):
            continue
        if value not in ('true', '1', 'yes', 'on'):
            notes.append(f'[불빛] {arg}={value}: 알 수 없는 값이라 건너뜀')
            continue
        path = os.path.join(lights_dir, script)
        if exists(path):
            run.append((name, path))
        else:
            notes.append(f'[불빛] {path} 없음 → 해당 LED 없이 주행')
    return run, notes


def start_lights(context):
    try:
        options = {arg: LaunchConfiguration(arg).perform(context) for arg, *_ in LIGHT_PROGRAMS}
        run, notes = light_plan(options, LaunchConfiguration('lights_dir').perform(context))
        actions = [LogInfo(msg=note) for note in notes]
        for name, path in run:
            try:
                actions.append(ExecuteProcess(
                    cmd=['python3', '-u', path, '--exit-with-driver'],
                    name=name, output='screen'))
            except Exception as exc:
                actions.append(LogInfo(msg=f'[불빛] {name} 준비 실패: {exc}'))
        return actions
    except Exception as exc:
        return [LogInfo(msg=f'[불빛] 준비 실패 → 불빛 없이 주행: {exc}')]
