"""실물 없이 불빛 시작/종료 및 주차 완료 예외를 검증한다."""
import ast
import errno
import pathlib
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'common/car_lights/lights'))
from driver_lifetime import DriverLifetime
from drive_state import DriveState, PARKED, STOPPED, OFF, DRIVING, RIGHT_TURN, PARKING
from patterns import breadboard_color, car_light_colors, CAR_TURN, GREEN, RED
from light_instance import acquire_instance


def test_completion_blinks_all_outputs_and_resets_on_new_run():
    state = DriveState()
    state.on_running(True)
    state.on_act('주차 이동 완료 (시간 기준)')
    assert state.state() == PARKED
    assert car_light_colors(state.state(), 0.1) == ((1, 1, 1), (1, 1, 1))
    assert breadboard_color(state.state(), 0.1) == (1, 1, 1)
    assert car_light_colors(state.state(), 0.5) == ((0, 0, 0), (0, 0, 0))
    assert breadboard_color(state.state(), 0.5) == (0, 0, 0)
    state.on_running(False)
    assert state.state() == OFF
    state.on_running(True)
    assert state.state() == STOPPED


def test_existing_moving_and_parking_patterns_remain_unchanged():
    assert car_light_colors(DRIVING, 0.1) == (GREEN, GREEN)
    assert car_light_colors(STOPPED, 0.1) == (RED, RED)
    assert CAR_TURN == (1, 0.35, 0)
    assert car_light_colors(RIGHT_TURN, 0.1) == ((0, 0, 0), CAR_TURN)
    assert car_light_colors(PARKING, 0.1) == (CAR_TURN, CAR_TURN)


def test_manually_started_lights_do_not_exit_without_driver():
    now = [0.0]
    life = DriverLifetime(clock=lambda: now[0])
    now[0] = 100
    assert not life.should_exit(False)


def test_automatic_lights_wait_for_start_then_exit_after_driver_stops():
    now = [0.0]
    life = DriverLifetime(enabled=True, clock=lambda: now[0])
    now[0] = 20
    assert not life.should_exit(False)
    assert not life.should_exit(True)
    now[0] = 22
    assert not life.should_exit(False)
    assert not life.should_exit(True)  # 일시적으로 목록에서 빠졌다가 복구
    now[0] = 25.1
    assert life.should_exit(False)


def test_failed_drive_start_does_not_leave_lights_alive_forever():
    now = [0.0]
    life = DriverLifetime(enabled=True, clock=lambda: now[0])
    now[0] = 45
    assert life.should_exit(False)


def test_duplicate_light_process_is_rejected_without_touching_existing_lock():
    fake = SimpleNamespace(LOCK_EX=2, LOCK_NB=4, flock=Mock(side_effect=BlockingIOError(errno.EAGAIN, 'busy')))
    handle = Mock()
    with patch.dict(sys.modules, {'fcntl': fake}), patch.object(pathlib.Path, 'open', return_value=handle):
        assert acquire_instance('test-lights') is None
    handle.close.assert_called_once()


def launch_functions():
    path = ROOT / 'mobile_robot/self_driving/self_driving/light_launch.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    keep = [n for n in tree.body if isinstance(n, (ast.Assign, ast.FunctionDef))]
    import os
    ns = {'os': os}
    exec(compile(ast.Module(body=keep, type_ignores=[]), str(path), 'exec'), ns)
    return ns


def test_default_common_launch_enables_both_lights():
    ns = launch_functions()
    run, notes = ns['light_plan']({}, '/lights', exists=lambda _: True)
    assert [name for name, _ in run] == ['breadboard_lights', 'car_board_lights']
    assert not notes


def test_explicit_disable_and_missing_files_are_handled():
    ns = launch_functions()
    run, _ = ns['light_plan']({'car_lights': 'true'}, '/lights', exists=lambda _: True)
    assert len(run) == 2
    run, _ = ns['light_plan']({'car_lights': 'false'}, '/lights', exists=lambda _: True)
    assert len(run) == 1 and run[0][0] == 'breadboard_lights'
    run, _ = ns['light_plan']({'lights': 'false', 'car_lights': 'false'}, '/lights')
    assert run == []
    run, notes = ns['light_plan']({'car_lights': 'true'}, '/missing', exists=lambda _: False)
    assert not run and len(notes) == 2
    run, notes = ns['light_plan']({'lights': 'typo', 'car_lights': 'false'}, '/lights')
    assert not run and notes


def test_launch_process_failure_is_contained_and_children_follow_driver():
    ns = launch_functions()
    ns['LaunchConfiguration'] = lambda arg: SimpleNamespace(perform=lambda ctx: ctx[arg])
    ns['LogInfo'] = lambda **kw: ('log', kw)
    # light_plan의 exists 기본값은 원래 파일 확인 함수이므로 별도 덮어쓴다.
    original = ns['light_plan']
    ns['light_plan'] = lambda options, folder: original(options, folder, exists=lambda _: True)
    calls = []
    def process(**kw):
        calls.append(kw)
        if len(calls) == 1:
            raise RuntimeError('process creation failed')
        return ('process', kw)
    ns['ExecuteProcess'] = process
    actions = ns['start_lights']({'lights': 'true', 'car_lights': 'true', 'lights_dir': '/lights'})
    assert any(kind == 'log' for kind, _ in actions)
    assert any(kind == 'process' for kind, _ in actions)
    assert all('--exit-with-driver' in call['cmd'] for call in calls)


def load_generate(path, namespace):
    tree = ast.parse(path.read_text(encoding='utf-8-sig'))
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
              and n.name == 'generate_launch_description')
    exec(compile(ast.Module(body=[fn], type_ignores=[]), str(path), 'exec'), namespace)
    return namespace['generate_launch_description']


def test_common_web_entry_starts_led_once_and_declares_options():
    setup, lights = object(), object()
    ns = {'LaunchDescription': lambda actions: actions,
          'light_arguments': lambda: ['lights-options'],
          'OpaqueFunction': lambda **kw: kw['function'],
          'launch_setup': setup, 'start_lights': lights}
    actions = load_generate(ROOT / 'mobile_robot/self_driving/launch/self_driving.launch.py', ns)()
    assert actions == ['lights-options', setup, lights]
    options = launch_functions()
    options['DeclareLaunchArgument'] = lambda name, **kw: (name, kw['default_value'])
    assert options['light_arguments']()[:2] == [('lights', 'true'), ('car_lights', 'true')]


def test_button_wrappers_delegate_to_common_entry_without_duplicate_led():
    import os
    for filename in ('board_pressed_driving.launch.py', 'button_driving.launch.py'):
        calls = []
        def include(source, **kw):
            calls.append((source, dict(kw['launch_arguments'])))
            return ('include', source)
        ns = {'os': os, 'get_package_share_directory': lambda _: '/share/self_driving',
              'LaunchDescription': lambda actions: actions,
              'PythonLaunchDescriptionSource': lambda path: path,
              'IncludeLaunchDescription': include}
        actions = load_generate(ROOT / 'mobile_robot/self_driving/launch' / filename, ns)()
        assert len(actions) == len(calls) == 1
        assert calls[0][0].endswith('self_driving.launch.py')
