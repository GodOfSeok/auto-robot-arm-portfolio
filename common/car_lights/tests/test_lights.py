"""빵판 LED 의 상태 판단 · 색 무늬 시험 (PC 에서: python -m pytest common/car_lights/tests -q)"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'lights'))

from drive_state import (DriveState, act_from_log,  # noqa: E402
                         OFF, DRIVING, STOPPED, RIGHT_TURN, PARKING, PARKED)
from patterns import breadboard_color, RED, BLUE, OFF as LED_OFF, orange  # noqa: E402
from rgb_led import RgbLed  # noqa: E402


def running_state(act, moving):
    s = DriveState()
    s.on_running(True)
    s.on_act(act)
    s.on_cmd_vel(0.1 if moving else 0.0, 0.0, 0.0)
    return s.state()


def test_act_from_log_strips_color_codes():
    assert act_from_log('\x1b[1;34m[ACT] 차선 따라 주행\x1b[0m') == '차선 따라 주행'
    assert act_from_log('[YOLO판단] 아무것도 안 보임') is None


def test_off_when_self_driving_not_running():
    s = DriveState()
    s.on_act('차선 따라 주행')
    s.on_cmd_vel(0.1, 0, 0)
    assert s.state() == OFF


def test_driving_and_stopped():
    assert running_state('차선 따라 주행', moving=True) == DRIVING
    assert running_state('신호등 정지 → 초록불 대기', moving=False) == STOPPED


def test_arm_gate_stop_counts_as_stopped():
    # 관문이 바퀴에 0 을 보내면 로그가 '주행'이어도 멈춤
    assert running_state('차선 따라 주행', moving=False) == STOPPED


def test_right_turn():
    assert running_state('④ → ⑤ 우회전 중', moving=True) == RIGHT_TURN
    assert running_state('모서리 우회전', moving=True) == RIGHT_TURN


def test_parking_even_when_paused():
    assert running_state('주차 중 (P)', moving=False) == PARKING
    assert running_state('P 접근 위치·방향 확인 → 주차 시작', moving=True) == PARKING


def test_parking_done_blinks_but_failed_is_stopped():
    assert running_state('주차 이동 완료 (바퀴 위치 기준)', moving=False) == PARKED
    assert running_state('주차 실패 → 정지', moving=False) == STOPPED


def test_restart_clears_old_act():
    s = DriveState()
    s.on_running(True)
    s.on_act('주차 중 (P)')
    s.on_running(False)
    s.on_running(True)
    assert s.state() == STOPPED


def test_siren_alternates_red_blue():
    assert breadboard_color(DRIVING, 0.1) == RED
    assert breadboard_color(DRIVING, 0.4) == BLUE
    assert breadboard_color(RIGHT_TURN, 0.7) == RED


def test_parking_blinks_orange():
    assert breadboard_color(PARKING, 0.1) == orange()
    assert breadboard_color(PARKING, 0.5) == LED_OFF


def test_off_when_stopped():
    assert breadboard_color(STOPPED, 0.1) == LED_OFF
    assert breadboard_color(OFF, 0.1) == LED_OFF


def test_dry_run_led_never_touches_gpio():
    led = RgbLed(dry_run=True)
    assert not led.real
    led.set((1, 0, 0))
    led.close()


# ---- 차 불빛 ----
from patterns import car_light_colors, GREEN, CAR_TURN  # noqa: E402
from car_light import to_255  # noqa: E402


def test_car_light_driving_green_stopped_red():
    assert car_light_colors(DRIVING, 0.1) == (GREEN, GREEN)
    assert car_light_colors(STOPPED, 0.1) == (RED, RED)


def test_car_light_right_turn_blinks_right_only():
    assert car_light_colors(RIGHT_TURN, 0.1) == (LED_OFF, CAR_TURN)
    assert car_light_colors(RIGHT_TURN, 0.5) == (LED_OFF, LED_OFF)


def test_car_light_parking_blinks_both():
    assert car_light_colors(PARKING, 0.1) == (CAR_TURN, CAR_TURN)
    assert car_light_colors(PARKING, 0.5) == (LED_OFF, LED_OFF)


def test_car_light_off_when_not_running():
    assert car_light_colors(OFF, 0.1) == (LED_OFF, LED_OFF)


def test_to_255():
    assert to_255((1.0, 0.35, 0.0)) == (255, 89, 0)
    assert to_255((2.0, -1.0, 0.5)) == (255, 0, 128)


# ---- 손으로 보낸 상태 (state_keys.py) ----
from drive_state import ManualState  # noqa: E402


def test_manual_state_used_then_expires():
    m = ManualState(hold=1.0)
    assert m.get(0.0) is None
    m.on_msg('parking', 10.0)
    assert m.get(10.5) == PARKING
    assert m.get(11.5) is None        # 1초 넘게 안 오면 원래대로


def test_manual_state_ignores_unknown_text():
    m = ManualState()
    m.on_msg('fly', 1.0)
    assert m.get(1.0) is None


# ---- 컨테이너 → Pi 본체 UDP ----
import socket  # noqa: E402
from udp_led import UdpLed, encode, decode  # noqa: E402


def test_encode_decode_roundtrip():
    assert decode(encode((1.0, 0.15, 0.0))) == (1.0, 0.15, 0.0)
    assert decode(b'nonsense') is None
    assert decode(b'1 2') is None


def test_udp_led_sends_on_change_and_keepalive():
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(('127.0.0.1', 0))
    server.settimeout(1.0)
    now = [0.0]
    led = UdpLed(port=server.getsockname()[1], clock=lambda: now[0])
    led.set((1, 0, 0))
    assert decode(server.recv(64)) == (1.0, 0.0, 0.0)
    led.set((1, 0, 0))                    # 같은 색, 0.5초 안 → 안 보냄
    now[0] = 0.6
    led.set((1, 0, 0))                    # 0.5초 지남 → 다시 보냄 (살아 있음 알림)
    assert decode(server.recv(64)) == (1.0, 0.0, 0.0)
    led.close()                           # 끝낼 때 끔
    assert decode(server.recv(64)) == (0.0, 0.0, 0.0)
    server.close()


# ---- 차 불빛: 보드로 너무 자주 안 보내기 ----
from car_light import CarLight, MIN_GAP  # noqa: E402


def make_light():
    now = [0.0]
    light = CarLight(node=None, dry_run=True, clock=lambda: now[0])
    return light, now


def test_car_light_sends_only_on_change():
    light, now = make_light()
    assert light.set(RED, RED) is True
    for i in range(1, 50):              # 같은 색을 5초 동안 계속 → 더 안 보냄
        now[0] = i * 0.1
        assert light.set(RED, RED) is False
    assert light.sent_count == 1


def test_car_light_waits_min_gap_then_sends():
    light, now = make_light()
    light.set(RED, RED)
    now[0] = 0.1
    assert light.set(GREEN, GREEN) is False   # 0.1초 만에 바뀜 → 아직 안 보냄
    now[0] = MIN_GAP + 0.01
    assert light.set(GREEN, GREEN) is True    # 간격 지나면 보냄
    assert light.sent_count == 2


def test_parking_blink_rate_is_limited():
    # 주차 깜빡임 10초 동안 보낸 횟수: 0.4초마다 한 번 → 약 25번, 1초에 3번 이하
    light, now = make_light()
    for i in range(200):
        now[0] = i * 0.05
        light.set(*car_light_colors(PARKING, now[0]))
    assert light.sent_count <= 10 / MIN_GAP + 1
    assert light.sent_count >= 20


def test_off_is_sent_immediately():
    light, now = make_light()
    light.set(RED, RED)
    now[0] = 0.01
    light.off()
    assert light.last == ((0, 0, 0), (0, 0, 0))


def test_parking_stop_phrases_are_stopped():
    # 2026-11-13 main 의 문장: 주차 중 멈추거나 카메라가 끊기면 '… → 정지' → 깜빡이지 않고 멈춤
    assert running_state('주차 중 멈춤 → 정지', moving=False) == STOPPED
    assert running_state('주차 중 카메라 끊김 → 정지', moving=False) == STOPPED
    assert running_state('주차 이동 완료 (시간 기준)', moving=False) == PARKED


def test_new_parking_progress_phrases_are_parking():
    assert running_state('⑤ 주차 자리까지 35cm (횡단보도 기준)', moving=True) == PARKING
    assert running_state('주차 자리 도착 (⑤ 1.20m, 횡단보도 0.80m) → 옆걸음 주차', moving=True) == PARKING
    assert running_state('⑤ 가운데 길 진입 완료 → P 표지판 주차 허용', moving=True) == DRIVING
