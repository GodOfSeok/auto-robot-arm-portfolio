"""ROS/카메라/모터 없이 실제 Runner와 main의 자동 준비 경로를 검사한다."""
import ast
import collections
import os
from pathlib import Path
import re
import signal
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, PropertyMock


SOURCE = Path(__file__).resolve().parents[1] / 'web_ui.py'


def load_definition(name, namespace):
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    definition = next(item for item in tree.body if getattr(item, 'name', None) == name)
    # 외부 장치/영상 라이브러리 초기화 없이 실제 정의만 불러온다.
    exec(compile(ast.Module(body=[definition], type_ignores=[]), str(SOURCE), 'exec'), namespace)
    return namespace[name]


class AutostartTests(unittest.TestCase):
    def test_button_mode_launches_only_dedicated_waiting_program(self):
        with tempfile.TemporaryDirectory() as folder:
            popen = Mock()
            popen.return_value.poll.return_value = None
            ns = dict(collections=collections, threading=SimpleNamespace(
                Lock=threading.Lock, Thread=Mock()), re=re, os=os, sys=sys, time=time,
                subprocess=SimpleNamespace(Popen=popen, PIPE=-1, STDOUT=-2), FAKE=False, standby=None,
                DRIVE_MODES=('drive', 'arm'), MODELS={'custom': 'traffic_sign_custom'},
                ANSI=re.compile(r'\x1b\[[0-9;]*m'), LOG_PATH=str(Path(folder) / 'log.txt'),
                runlog=Mock(), park=Mock())
            runner = load_definition('Runner', ns)()
            runner.start('custom', False, speed=0.25, button_start=True)
            self.assertEqual(popen.call_args.args[0], [
                'ros2', 'launch', 'self_driving', 'button_driving.launch.py'])
            runner.start('custom', False, button_start=True)
            self.assertEqual(popen.call_count, 1)
            runner.proc.poll.return_value = 0
            runner.reader.is_alive.return_value = False
            ns['standby'] = Mock()
            ns['standby'].wait_ready.return_value = None  # 준비됨 (이유 없음)
            runner.start('custom', False, speed=0.25, board_pressed=True)
            self.assertEqual(popen.call_args.args[0], [
                'ros2', 'launch', 'self_driving', 'board_pressed_driving.launch.py'])
            runner.start('custom', False)
            self.assertEqual(popen.call_args.args[0][-1], 'start_controller:=false')
            capture = Path(folder) / 'capture.launch.py'
            capture.write_text('# capture', encoding='utf-8')
            ns['CAPTURE_LAUNCH'] = [str(capture)]
            runner.start('custom', False, mode='capture')
            self.assertEqual(popen.call_args.args[0], [
                'ros2', 'launch', str(capture), 'start_controller:=false'])
            # 버튼 출발 + 팔 관문: 관문 launch 에 버튼용 설정을 그대로 붙인다 (start_controller 중복 없음)
            ns['ARM_LAUNCH'] = ['arm_gate', 'self_driving_with_arm.launch.py']
            ns['BOARD_PRESSED_ARGS'] = ['start_controller:=false', 'speed:=0.25']
            runner.start('custom', False, mode='arm', speed=0.25, board_pressed=True)
            self.assertEqual(popen.call_args.args[0], [
                'ros2', 'launch', 'arm_gate', 'self_driving_with_arm.launch.py',
                'start_controller:=false', 'speed:=0.25'])
            self.assertEqual(runner.mode, 'arm')
            count = popen.call_count
            ns['standby'].wait_ready.return_value = '보드 제어기 꺼짐'
            msg = runner.start('custom', False, board_pressed=True)
            self.assertEqual(popen.call_count, count)
            self.assertIn('보드 제어기 꺼짐', msg)  # 거절 이유가 문장에 보인다

    def run_main(self, argv, bind_failure=False):
        runner, ros, server = Mock(), Mock(), Mock()
        server.serve_forever.side_effect = KeyboardInterrupt
        server_factory = Mock(return_value=server)
        if bind_failure:
            server_factory.side_effect = OSError('port busy')
        board = Mock()
        ns = dict(Ros=Mock(return_value=ros), FakeRos=Mock(), FAKE=False, standby=None,
                  BoardStandby=Mock(return_value=board),
                  ThreadingHTTPServer=server_factory, PORT=5000, Handler=Mock(),
                  signal=Mock(SIGTERM=signal.SIGTERM), sys=SimpleNamespace(argv=argv),
                  runner=runner, recorder=Mock(), photos=SimpleNamespace(auto=False))
        main = load_definition('main', ns)
        if bind_failure:
            with self.assertRaises(OSError):
                main()
        else:
            main()
        return runner, ros, board

    def test_service_prepares_button_mode_and_cleanup_stops_child(self):
        runner, ros, board = self.run_main(['web_ui.py', '--button-start'])
        runner.start.assert_not_called()
        board.start.assert_called_once()
        board.close.assert_called_once()
        ros.send_zero.assert_called_once()
        runner.stop.assert_called_once()

    def test_normal_web_ui_does_not_prepare_automatically(self):
        runner, _, board = self.run_main(['web_ui.py'])
        runner.start.assert_not_called()
        board.start.assert_not_called()

    def test_existing_web_server_prevents_second_launch(self):
        runner, _, board = self.run_main(['web_ui.py', '--button-start'], bind_failure=True)
        runner.start.assert_not_called()
        board.start.assert_not_called()


class FakeRunner:
    """시험용 주행 프로그램: 켜기(대기) · 출발 · 끄기만 흉내 (진짜 Runner 와 같은 이름)"""
    PREPARED_ACT = "준비 완료 → 출발 신호 대기"

    def __init__(self):
        self.on, self.wait, self.prepared, self.went = False, False, False, True
        self.settings, self.mode, self.stopping = None, 'drive', False
        self.press_t, self.phase, self.last_start, self.reader = None, '', '', None
        self.logs, self.starts, self.stops, self.gos = [], [], 0, 0
        self.prepare_instantly = True

    def running(self):
        return self.on

    def waiting(self):
        return self.on and self.wait and not self.went

    def start(self, **kw):
        wait, settings = kw.pop('wait', False), kw.pop('settings', None)
        self.starts.append(dict(kw, wait=wait))
        self.on, self.wait, self.went, self.stopping = True, wait, not wait, False
        self.prepared, self.settings, self.mode = self.prepare_instantly, settings, kw.get('mode', 'drive')
        return '실행 시작'

    def go(self):
        if not self.waiting():
            return False, '출발 대기 중인 주행이 없음'
        if not self.prepared:
            return False, '아직 준비 중'
        self.went, self.gos = True, self.gos + 1
        return True, '출발 신호 보냄'

    def stop(self):
        self.stops += 1
        self.stopping, self.on = True, False
        return '정지 완료'

    def add_log(self, line):
        self.logs.append(line)


class FakeOdomRos:
    """시험용 ROS: 서 있는 동안 방향이 drift °/초 로 돈다고 흉내"""
    def __init__(self, clock, drift=0.0):
        self.clock, self.drift, self.zeros = clock, drift, 0
        self.names = ['ros_robot_controller', 'odom_publisher', 'web_ui']

    @property
    def last_odom(self):
        return {'x': 0.0, 'y': 0.0, 'yaw_deg': (self.drift * self.clock[0]) % 360, 't': self.clock[0]}

    def send_zero(self):
        self.zeros += 1

    def node_names(self):
        return list(self.names)


class BoardStandbyTests(unittest.TestCase):
    """버튼 · 웹 시작: 미리 켜 두고 출발 대기 → 누르면 자이로 1초 확인 → 출발 (2026-11-16: 10초 안 출발)"""
    B1, B2 = SimpleNamespace(id=1, state=1), SimpleNamespace(id=2, state=1)
    WEB = dict(model='custom', line_only=False, mode='drive', version='', extra='', speed='0.4')

    def make_board(self, queued=False, gate=False, drift=0.0):
        sys.path.insert(0, str(SOURCE.parents[1] / 'self_driving'))
        runner, worker = FakeRunner(), Mock()
        worker.running.return_value = True
        clock, jobs = [1.0], []
        ros = FakeOdomRos(clock, drift)

        def thread(target, args=(), **kwargs):
            def run():
                target(*args)
            return SimpleNamespace(start=lambda: jobs.append(run) if queued else run())

        def sleep(sec):
            clock[0] += sec

        self.runlog = Mock()
        ns = dict(Runner=Mock(return_value=worker), runner=runner, ros=ros, runlog=self.runlog, re=re,
                  threading=SimpleNamespace(RLock=threading.RLock, Thread=thread, Event=threading.Event),
                  time=SimpleNamespace(monotonic=lambda: clock[0], sleep=sleep, time=lambda: 1000 + clock[0],
                                       strftime=lambda f: '12:00:00'),
                  arm_gate_installed=lambda: gate, DRIVE_MODES=('drive', 'arm'))
        board = load_definition('BoardStandby', ns)()
        board.recalibrate = Mock(return_value=(True, '자이로 보정 완료 (z=-0.004)'))  # 재보정 자체는 RecalibrateTests
        return board, runner, worker, ros, clock, jobs

    def test_button_with_nothing_prepared_prepares_then_goes(self):
        board, runner, *_ = self.make_board()
        board.on_button(self.B1)
        self.assertEqual(runner.starts, [dict(model='custom', line_only=False, mode='drive', version='board-button',
                                              speed=0.6, board_pressed=True, wait=True)])
        self.assertEqual(runner.gos, 1)
        board.recalibrate.assert_not_called()             # 자이로 정상 → 보정 건너뜀
        self.assertIn('Button1 결과', runner.last_start)
        self.assertTrue(any(line.startswith('[시간] 누름 → 출발 신호') for line in runner.logs))

    def test_prepared_waiting_run_goes_within_ten_seconds(self):
        board, runner, _, _, clock, _ = self.make_board()
        board.request(board.board_kwargs(), go=False, source='자동 준비')   # 미리 켜 둠
        self.assertTrue(runner.waiting())
        t0 = clock[0]
        board.on_button(self.B1)
        self.assertEqual(len(runner.starts), 1)            # 다시 켜지 않음
        self.assertEqual(runner.gos, 1)
        self.assertLess(clock[0] - t0, 10)                 # 누름 → 출발 신호 10초 안 (자이로 확인 1초)

    def test_gyro_drift_triggers_recalibration_before_go(self):
        board, runner, *_ = self.make_board(drift=18.0)    # 11-16 오전처럼 초당 18° 돎
        board.on_button(self.B1)
        board.recalibrate.assert_called_once()
        self.assertEqual(runner.gos, 1)
        self.assertIn('틀어짐', runner.last_start)

    def test_failed_recalibration_does_not_go(self):
        board, runner, *_ = self.make_board(drift=18.0)
        board.recalibrate.return_value = (False, '자이로 보정 이상 (z=+0.300) → 차를 가만히 두고 다시 시작')
        board.on_button(self.B1)
        self.assertEqual(runner.gos, 0)
        self.assertIn('실행 안 함', runner.last_start)
        self.assertIn('가만히', runner.last_start)
        self.assertFalse(board.pending)

    def test_button1_while_driving_is_ignored(self):
        board, runner, *_ = self.make_board()
        board.on_button(self.B1)                            # 출발함
        board.on_button(self.B1)                            # 달리는 중 다시 누름
        self.assertEqual((len(runner.starts), runner.gos), (1, 1))

    def test_button2_while_queued_cancels_go(self):
        board, runner, _, _, _, jobs = self.make_board(queued=True)
        board.on_button(self.B1)
        self.assertTrue(board.pending)
        board.on_button(self.B2)                            # 막 누른 Button1 취소
        jobs.pop(0)()
        self.assertEqual(runner.gos, 0)
        self.assertFalse(board.pending)

    def test_button2_stops_run_then_button1_starts_again(self):
        board, runner, _, ros, clock, _ = self.make_board()
        board.on_button(self.B1)
        board.on_button(self.B2)
        self.assertEqual(runner.stops, 1)
        self.assertGreaterEqual(ros.zeros, 2)               # 끄기 전 · 끈 뒤 바퀴 0
        self.runlog.set_reason.assert_called_once_with('보드 Button2 정지')
        clock[0] += 5
        board.on_button(self.B1)
        self.assertEqual((len(runner.starts), runner.gos), (2, 2))

    def test_button2_long_press_and_idle(self):
        board, runner, _, ros, _, _ = self.make_board()
        board.on_button(SimpleNamespace(id=2, state=2))     # 대기 중 길게 → 바퀴 0 만
        self.assertEqual(runner.stops, 0)
        self.assertEqual(ros.zeros, 1)
        board.on_button(self.B1)
        board.on_button(SimpleNamespace(id=2, state=2))     # 달리는 중 길게 → 정지
        self.assertEqual(runner.stops, 1)

    def test_button2_stops_even_when_board_not_ready(self):
        board, runner, worker, _, _, _ = self.make_board()
        board.on_button(self.B1)
        worker.running.return_value = False                 # 버튼 수신기 이상이어도 멈추는 건 받는다
        self.assertFalse(board.ready())
        board.on_button(self.B2)
        self.assertEqual(runner.stops, 1)

    def test_wrong_buttons_and_duplicate_nodes_do_not_start(self):
        board, runner, _, ros, _, _ = self.make_board()
        board.on_button(SimpleNamespace(id=1, state=2))
        ros.names.append('ros_robot_controller')
        board.on_button(self.B1)
        self.assertEqual(runner.starts, [])

    def test_button_uses_arm_gate_when_installed(self):
        board, runner, *_ = self.make_board(gate=True)
        board.on_button(self.B1)
        self.assertEqual(runner.starts[0]['mode'], 'arm')

    def test_button_without_arm_gate_warns_and_drives_alone(self):
        board, runner, *_ = self.make_board(gate=False)
        board.on_button(self.B1)
        self.assertEqual(runner.starts[0]['mode'], 'drive')
        self.assertTrue(any('관문(arm_gate) 없음' in line for line in runner.logs))

    def test_web_start_with_other_settings_reprepares(self):
        board, runner, *_ = self.make_board()
        board.request(board.board_kwargs(), go=False, source='자동 준비')
        ok, _ = board.request(dict(self.WEB), go=True, source='▶ 실행')
        self.assertTrue(ok)
        self.assertEqual(runner.stops, 1)                   # 버튼 설정으로 켠 것을 끄고
        self.assertEqual(runner.starts[-1]['speed'], '0.4')  # 웹 설정으로 다시 준비
        self.assertEqual(runner.gos, 1)

    def test_web_prepare_then_start_goes_without_restarting(self):
        board, runner, *_ = self.make_board()
        board.request(dict(self.WEB), go=False, source='⏳ 준비')
        self.assertTrue(runner.waiting())
        self.assertEqual(runner.gos, 0)
        board.request(dict(self.WEB), go=True, source='▶ 실행')   # 같은 설정 → 바로 출발
        self.assertEqual((len(runner.starts), runner.gos), (1, 1))

    def test_go_waits_until_camera_and_yolo_are_ready(self):
        board, runner, _, _, clock, _ = self.make_board()
        runner.prepare_instantly = False
        real_sleep = board.sequence.__globals__['time'].sleep
        def sleep_and_get_ready(sec):                       # 2초 뒤 카메라 · YOLO 준비 끝
            real_sleep(sec)
            if clock[0] > 3.0 and runner.on:
                runner.prepared = True
        board.sequence.__globals__['time'].sleep = sleep_and_get_ready
        board.on_button(self.B1)
        self.assertEqual(runner.gos, 1)

    def test_prepare_timeout_is_reported(self):
        board, runner, *_ = self.make_board()
        runner.prepare_instantly = False                    # 끝내 준비가 안 됨
        board.on_button(self.B1)
        self.assertEqual(runner.gos, 0)
        self.assertIn('준비가 안 끝남', runner.last_start)

    def test_auto_prepare_after_run_ends_and_stops_after_failures(self):
        board, runner, _, _, clock, _ = self.make_board()
        board.on_button(self.B1)                            # 출발
        board.monitor()                                     # 달리는 중
        runner.on = False                                   # 주차 끝 · Button2 등으로 끝남
        board.monitor()
        self.assertEqual(len(runner.starts), 1)             # 바로는 안 켬
        clock[0] += board.AUTO_GAP + 0.1
        board.monitor()
        self.assertEqual(len(runner.starts), 2)             # 같은 설정으로 미리 켬
        self.assertTrue(runner.waiting())
        for _ in range(board.AUTO_FAIL_MAX):                # 출발도 못 하고 계속 꺼지면
            board.monitor()                                 # (0.2초마다 도는 감시가 '켜짐' 을 봄)
            runner.on = False
            board.monitor()
            clock[0] += board.AUTO_GAP + 0.1
            board.monitor()
        n = len(runner.starts)
        board.monitor()
        runner.on = False
        board.monitor()
        clock[0] += 10
        board.monitor()
        self.assertEqual(len(runner.starts), n)             # 자동 준비 멈춤
        self.assertTrue(any('자동 준비' in line and '멈춤' in line for line in runner.logs))

    def test_auto_switch_off_stops_waiting_and_stays_off(self):
        board, runner, _, _, clock, _ = self.make_board()
        board.request(board.board_kwargs(), go=False, source='자동 준비')
        board.monitor()
        self.assertTrue(runner.waiting())
        board.set_auto(False)                               # 웹에서 미리 켜기 끔
        self.assertEqual(runner.stops, 1)                   # 서서 기다리던 카메라 · 인식 끔
        self.runlog.set_reason.assert_called_with('미리 켜기 끔')
        board.monitor()
        clock[0] += 60
        board.monitor()
        self.assertEqual(len(runner.starts), 1)             # 다시 미리 켜지 않음
        board.on_button(self.B1)                            # 버튼은 그대로 됨 (켜기부터)
        self.assertEqual((len(runner.starts), runner.gos), (2, 1))

    def test_auto_switch_off_does_not_touch_driving_run(self):
        board, runner, *_ = self.make_board()
        board.on_button(self.B1)                            # 달리는 중
        board.set_auto(False)
        self.assertEqual(runner.stops, 0)

    def test_auto_switch_on_prepares_soon(self):
        board, runner, _, _, clock, _ = self.make_board()
        board.set_auto(False)
        board.set_auto(True)
        board.monitor()
        self.assertEqual(len(runner.starts), 1)
        self.assertTrue(runner.waiting())

    def test_idle_keeps_driver_and_publishes_zero(self):
        board, runner, worker, ros, _, _ = self.make_board()
        board.monitor()
        self.assertEqual(ros.zeros, 1)
        worker.stop.assert_not_called()

    def test_driver_failure_stops_drive_and_blocks_new_button(self):
        board, runner, worker, ros, _, _ = self.make_board()
        board.on_button(self.B1)
        worker.running.return_value = False
        board.monitor()
        self.assertEqual(runner.stops, 1)
        board.on_button(self.B1)
        self.assertEqual(len(runner.starts), 1)


class BoardPressedArgsTests(unittest.TestCase):
    def test_web_ui_args_match_board_pressed_launch(self):
        """관문으로 켤 때 쓰는 설정이 board_pressed_driving.launch.py 와 어긋나지 않게"""
        launch = SOURCE.parents[1] / 'self_driving' / 'launch' / 'board_pressed_driving.launch.py'
        tree = ast.parse(launch.read_text(encoding='utf-8'))
        found = next(n for n in ast.walk(tree) if isinstance(n, ast.Dict))
        expected = {ast.literal_eval(k): ast.literal_eval(v) for k, v in zip(found.keys, found.values)}
        ns = {}
        exec(compile(ast.Module(body=[n for n in ast.parse(SOURCE.read_text(encoding='utf-8')).body
                                      if isinstance(n, ast.Assign)
                                      and getattr(n.targets[0], 'id', '') == 'BOARD_PRESSED_ARGS'],
                                type_ignores=[]), str(SOURCE), 'exec'), ns)
        actual = dict(a.split(':=', 1) for a in ns['BOARD_PRESSED_ARGS'])
        self.assertEqual(actual, expected)


class RecalibrateTests(unittest.TestCase):
    """주행 시작마다 보드 제어기를 다시 켜서 자이로를 새로 보정 (버튼 · 웹 공통)"""
    LINE = '[apply_calib-11] [INFO] [1.0] [imu_calib]: Gyro calibration complete! (bias = [-0.111, 0.106, {z}])'

    def make(self, z='-0.004', calib=True, nodes=None, drift=0.0, odom=True):
        sys.path.insert(0, str(SOURCE.parents[1] / 'self_driving'))
        runner, worker, ros = Mock(), Mock(), Mock()
        clock = [1.0]
        # 보정 뒤 서 있는 동안 방향이 drift °/초 로 도는 odom (odom=False 면 새 값이 안 옴)
        type(ros).last_odom = PropertyMock(side_effect=lambda: {
            'x': 0.0, 'y': 0.0, 'yaw_deg': (drift * clock[0]) % 360, 't': clock[0] if odom else 0.0})
        runner.running.return_value = False
        runner.start.return_value = '실행 시작'
        worker.running.return_value = True
        runner.waiting.return_value = False
        runner.went, runner.stopping, runner.mode = True, False, 'drive'
        ros.node_names.return_value = nodes or ['ros_robot_controller', 'odom_publisher']
        def sleep(sec):
            clock[0] += sec
        ns = dict(Runner=Mock(return_value=worker), runner=runner, ros=ros, runlog=Mock(), re=re,
                  threading=SimpleNamespace(RLock=threading.RLock, Event=threading.Event,
                                            Thread=lambda target, **kw: SimpleNamespace(start=target)),
                  time=SimpleNamespace(monotonic=lambda: clock[0], sleep=sleep, strftime=lambda f: '12:00:00'),
                  arm_gate_installed=lambda: False, DRIVE_MODES=('drive', 'arm'))
        board = load_definition('BoardStandby', ns)()
        def fake_driver():  # 새 제어기가 켜지며 보정 줄을 찍는 흉내
            if calib:
                m = re.search(board.CALIB_PATTERN, self.LINE.format(z=z))
                board.bias = tuple(float(v) for v in m.groups())
                board.calib_done.set()
        board.start_driver = Mock(side_effect=fake_driver)
        return board, runner, worker, ros, clock

    def test_good_bias_restarts_driver_and_succeeds(self):
        board, runner, worker, ros, _ = self.make()
        ok, why = board.recalibrate(timeout=1)
        self.assertTrue(ok, why)
        self.assertIn('-0.004', why)
        worker.stop.assert_called_once()        # 옛 제어기 끄고
        board.start_driver.assert_called_once()  # 새로 켜서 보정
        ros.send_zero.assert_called()            # 그 전에 바퀴 0
        self.assertFalse(board.restarting)

    def test_still_spinning_after_calibration_refuses_to_start(self):
        board, *_ = self.make(drift=18.0)        # 보정 중 움직여서 보정 뒤에도 초당 18° 돎 (11-16 오전)
        ok, why = board.recalibrate(timeout=30)
        self.assertFalse(ok)
        self.assertIn('가만히', why)
        self.assertIn('18.0', why)
        self.assertFalse(board.restarting)

    def test_large_bias_but_not_spinning_is_ok(self):
        board, *_ = self.make(z='-0.075', drift=0.2)   # 11-16 01:44 웹 실행이 거절된 값 → 이제 합격
        ok, why = board.recalibrate(timeout=30)
        self.assertTrue(ok, why)
        self.assertIn('-0.075', why)

    def test_no_odom_after_calibration_refuses(self):
        board, *_ = self.make(odom=False)
        ok, why = board.recalibrate(timeout=30)
        self.assertFalse(ok)
        self.assertIn('안 옴', why)

    def test_no_calibration_line_times_out(self):
        board, *_ = self.make(calib=False)
        ok, why = board.recalibrate(timeout=0.05)
        self.assertFalse(ok)
        self.assertIn('못 받음', why)

    def test_never_restarts_driver_while_driving(self):
        board, runner, worker, *_ = self.make()
        runner.running.return_value = True
        ok, _ = board.recalibrate(timeout=1)
        self.assertFalse(ok)
        worker.stop.assert_not_called()

    def test_monitor_ignores_driver_restart(self):
        board, runner, worker, ros, _ = self.make()
        board.restarting = True
        worker.running.return_value = False
        board.monitor()
        self.assertFalse(board.driver_failed)
        runner.stop.assert_not_called()

    def test_calibration_line_regex_matches_real_log(self):
        board, *_ = self.make()
        real = ('[apply_calib-11] [INFO] [1794378121.727132337] [imu_calib]: '
                'Gyro calibration complete! (bias = [-0.111, 0.106, -0.004])')
        self.assertEqual(re.search(board.CALIB_PATTERN, real).groups(), ('-0.111', '0.106', '-0.004'))


class ReadyRaceAndReviveTests(unittest.TestCase):
    """2026-11-16 제보: 재보정 뒤 '보드 통신 준비 안 됨' 으로 시작이 막힘 → 거절 이유 · 재확인 · 자동 복구"""

    def make(self):
        board, runner, worker, ros, clock = RecalibrateTests.make(self)
        def driver_comes_back():  # 새 제어기가 켜지고 보정 줄을 찍음
            worker.running.return_value = True
            m = re.search(board.CALIB_PATTERN, RecalibrateTests.LINE.format(z='-0.004'))
            board.bias = tuple(float(v) for v in m.groups())
            board.calib_done.set()
        board.start_driver = Mock(side_effect=driver_comes_back)
        return board, runner, worker, ros, clock

    def test_reason_names_node_counts(self):
        board, _, _, ros, _ = self.make()
        ros.node_names.return_value = ['ros_robot_controller', 'ros_robot_controller', 'odom_publisher']
        self.assertIn('ros_robot_controller 2개', board.not_ready_reason())
        self.assertFalse(board.ready())

    def test_just_verified_board_is_not_refused_by_stale_node_list(self):
        board, _, _, ros, clock = self.make()
        ok, _ = board.recalibrate(timeout=1)
        self.assertTrue(ok)
        ros.node_names.return_value = ['ros_robot_controller', 'ros_robot_controller', 'odom_publisher']
        self.assertTrue(board.ready())           # 방금 확인했으니 늦게 남은 옛 이름은 무시
        clock[0] += board.VERIFIED_SEC + 1
        self.assertFalse(board.ready())          # 시간이 지나면 다시 센다

    def test_wait_ready_returns_reason_after_timeout(self):
        board, _, worker, _, clock = self.make()
        worker.running.return_value = False
        ticks = iter(range(100))
        board_time = SimpleNamespace(monotonic=lambda: clock[0] + next(ticks) * 0.5, sleep=lambda s: None,
                                     strftime=lambda f: '12:00:00')
        board.wait_ready.__globals__['time'] = board_time
        self.assertIn('꺼짐', board.wait_ready(2))
        worker.running.return_value = True
        self.assertIsNone(board.wait_ready(2))

    def test_failed_driver_is_healed_by_next_start(self):
        board, _, worker, _, _ = self.make()
        board.driver_failed = True
        worker.running.return_value = False
        ok, why = board.recalibrate(timeout=1)    # 웹 실행 · 복구가 부르는 길
        self.assertTrue(ok, why)
        self.assertFalse(board.driver_failed)
        self.assertTrue(board.ready())

    def test_monitor_marks_failure_then_revives_driver_automatically(self):
        board, runner, worker, ros, clock = self.make()
        worker.running.return_value = False      # 제어기가 혼자 죽음
        board.monitor()
        self.assertTrue(board.driver_failed)
        runner.stop.assert_called_once()
        board.monitor()                          # 아직 기다리는 중
        board.start_driver.assert_not_called()
        clock[0] += board.REVIVE_GAP + 0.1
        board.monitor()                          # 다시 켬 = 재보정
        board.start_driver.assert_called_once()
        self.assertFalse(board.driver_failed)
        self.assertTrue(board.ready())           # Button1 다시 사용 가능
        self.assertTrue(any('[복구] 성공' in c.args[0] for c in runner.add_log.call_args_list))

    def test_revive_failure_keeps_blocking_and_retries_later(self):
        board, runner, worker, ros, clock = self.make()
        worker.running.return_value = False
        board.monitor()
        board.start_driver = Mock()              # 다시 켜도 보정 줄이 안 옴
        board.calib_done = None
        clock[0] += board.REVIVE_GAP + 0.1
        board.recalibrate = Mock(return_value=(False, '자이로 보정 메시지를 못 받음'))
        board.monitor()
        self.assertTrue(board.driver_failed)
        self.assertGreater(board.revive_at, clock[0])
        clock[0] = board.revive_at + 0.1
        board.monitor()
        self.assertEqual(board.recalibrate.call_count, 2)

    def test_no_revive_while_run_is_still_stopping(self):
        board, runner, worker, _, clock = self.make()
        worker.running.return_value = False
        board.monitor()
        runner.running.return_value = True      # 주행 프로그램이 아직 꺼지는 중
        clock[0] += board.REVIVE_GAP + 0.1
        board.monitor()
        board.start_driver.assert_not_called()

    def test_monitor_checks_under_lock(self):
        """재보정 시작과 감시 확인이 끼어들지 못하게 monitor 는 잠금 안에서 확인한다"""
        board, _, worker, _, _ = self.make()
        seen = []
        class SpyLock:
            def __enter__(s): seen.append('in'); return s
            def __exit__(s, *a): seen.append('out')
        board.lock = SpyLock()
        worker.running.return_value = False
        board.monitor()
        self.assertEqual(seen[:1], ['in'])
        self.assertTrue(board.driver_failed)


class FastStartContractTests(unittest.TestCase):
    """web_ui 와 self_driving 이 같은 약속(글자 · 인자)을 쓰는지"""

    def test_prepared_act_text_is_the_same_in_both_programs(self):
        web = SOURCE.read_text(encoding='utf-8')
        drive = (SOURCE.parents[1] / 'self_driving' / 'self_driving' / 'self_driving.py').read_text(encoding='utf-8')
        text = re.search(r'PREPARED_ACT = "([^"]+)"', web).group(1)
        self.assertIn(f"self.act_event('{text}')", drive)   # 이 글자를 보고 '준비 끝' 으로 앎
        self.assertIn("wait_start:=true", web)
        self.assertIn("self.flag('wait_start', False)", drive)
        launch = (SOURCE.parents[1] / 'self_driving' / 'launch' / 'self_driving.launch.py').read_text(encoding='utf-8')
        self.assertIn("'wait_start': 'false'", launch)


class RunnerWaitTests(unittest.TestCase):
    def test_prepared_run_records_only_from_go(self):
        """미리 켜기만 한 것은 주행 기록을 안 남기고, 출발 신호부터 기록 (빈 기록이 쌓이지 않게)"""
        with tempfile.TemporaryDirectory() as folder:
            popen = Mock()
            popen.return_value.poll.return_value = None
            rl, ros = Mock(), Mock()
            rl.start.return_value = 'RID'
            ros.send_go.return_value = (True, '출발 신호 보냄')
            ns = dict(collections=collections, threading=SimpleNamespace(Lock=threading.Lock, Thread=Mock()),
                      re=re, os=os, sys=sys, time=time, ros=ros, park=Mock(),
                      subprocess=SimpleNamespace(Popen=popen, PIPE=-1, STDOUT=-2), FAKE=False, standby=None,
                      DRIVE_MODES=('drive', 'arm'), MODELS={'custom': 'traffic_sign_custom'},
                      ANSI=re.compile(r'\x1b\[[0-9;]*m'), LOG_PATH=str(Path(folder) / 'log.txt'), runlog=rl)
            runner = load_definition('Runner', ns)()
            runner.start('custom', False, mode='drive', speed=0.4, wait=True, settings=('k',))
            self.assertEqual(popen.call_args.args[0][-1], 'wait_start:=true')
            rl.start.assert_not_called()
            self.assertTrue(runner.waiting())
            self.assertEqual(runner.go()[0], False)          # 준비 전엔 출발 신호 안 보냄
            runner.add_log('[INFO] [self_driving]: [ACT] 준비 완료 → 출발 신호 대기')
            ok, why = runner.go()
            self.assertTrue(ok)
            rl.start.assert_called_once()
            self.assertIn('RID', why)
            self.assertFalse(runner.waiting())


class WebStartRecalibrates(unittest.TestCase):
    def test_web_start_handler_calls_recalibrate_for_drive_modes(self):
        text = SOURCE.read_text(encoding='utf-8')
        block = text[text.index('if path == "/api/start":'):text.index('elif path == "/api/photo/label":')]
        self.assertIn('standby.request(', block)   # 버튼과 같은 길 (미리 켜기 · 자이로 확인 · 출발)
        self.assertIn('prepare', block)
        self.assertIn('DRIVE_MODES', block)
        self.assertIn('실행 안 함', block)
        self.assertIn('runner.last_start', block)  # 결과를 화면 칸에 남김

    def test_page_shows_calibrating_and_keeps_start_result(self):
        """2026-11-16: 보정하는 몇 초 동안 화면이 그대로라 '웹 실행이 안 된다' 고 느낌 → 바로 표시"""
        html = (SOURCE.parent / 'index.html').read_text(encoding='utf-8')
        self.assertIn('id="startNote"', html)          # 결과가 계속 남는 칸
        self.assertIn('id="btnPrepare"', html)          # 미리 켜서 출발 대기 (10초 안 출발)
        self.assertIn('s.waiting', html)                # 출발 대기 표시
        self.assertIn('s.phase', html)                  # 준비 · 자이로 확인 단계 표시
        self.assertIn('id="btnAutoPrep"', html)        # 미리 켜기 켜기/끄기 스위치
        self.assertIn('/api/auto', html)
        self.assertIn('board.restarting', html)        # 버튼 출발 보정 중에도 표시
        self.assertIn('▶ 실행(웹) 또는 Button1', html)  # 웹 실행도 된다는 안내
        text = SOURCE.read_text(encoding='utf-8')
        self.assertIn("'restarting': standby.restarting", text)
        self.assertIn('"last_start"', text)


if __name__ == '__main__':
    unittest.main()
