"""상태 → 빵판 LED 색 (시간에 따라 바뀌는 무늬). ROS · GPIO 없이 계산만.

색은 (빨강, 초록, 파랑) 세 숫자, 각각 0.0(꺼짐) ~ 1.0(최대 밝기).
"""
from drive_state import DRIVING, STOPPED, RIGHT_TURN, PARKING, PARKED

OFF = (0.0, 0.0, 0.0)
RED = (1.0, 0.0, 0.0)
BLUE = (0.0, 0.0, 1.0)
# 주황 = 빨강 최대 + 초록 조금. 초록 LED 가 훨씬 밝아서 조금만 섞어야 노랑이 아니라 주황이 됨.
# 노랗게 보이면 0.15 를 더 낮추고, 빨갛게 보이면 올리기 (led_test.py --orange-green 으로 시험)
ORANGE_GREEN = 0.15

SIREN_PERIOD = 0.6   # 빨강 0.3초 → 파랑 0.3초 → 반복
BLINK_PERIOD = 0.8   # 주황 0.4초 켜짐 → 0.4초 꺼짐 → 반복


def orange(green=ORANGE_GREEN):
    return (1.0, green, 0.0)


def siren(t, period=SIREN_PERIOD):
    """t 초일 때 사이렌 색: 앞 절반은 빨강, 뒤 절반은 파랑"""
    return RED if (t % period) < period / 2 else BLUE


def blink(t, color, period=BLINK_PERIOD):
    """t 초일 때 깜빡임: 앞 절반은 color, 뒤 절반은 꺼짐"""
    return color if (t % period) < period / 2 else OFF


def breadboard_color(state, t, orange_green=ORANGE_GREEN):
    """빵판: 주행(우회전 포함) → 빨강·파랑 사이렌, 주차 → 주황 깜빡임, 나머지 → 꺼짐"""
    if state in (DRIVING, RIGHT_TURN):
        return siren(t)
    if state == PARKING:
        return blink(t, orange(orange_green))
    if state == PARKED:
        return blink(t, (1.0, 1.0, 1.0))
    return OFF


# ---- 차 불빛 (확장 보드 MCU 의 RGB 불빛 2개: 왼쪽 · 오른쪽) ----
GREEN = (0.0, 1.0, 0.0)
CAR_TURN = (1.0, 0.35, 0.0)   # 깜빡이 색 (주황). 보드 LED 는 빵판과 밝기가 달라서 따로 둠


def car_light_colors(state, t):
    """차 불빛 (왼쪽 색, 오른쪽 색)

    주행 중   → 둘 다 초록
    멈춤      → 둘 다 빨강
    우회전 중 → 왼쪽 꺼짐, 오른쪽 주황 깜빡이
    주차 중   → 둘 다 주황 깜빡임 (비상등)
    꺼짐      → 둘 다 끔
    """
    if state == DRIVING:
        return GREEN, GREEN
    if state == STOPPED:
        return RED, RED
    if state == RIGHT_TURN:
        return OFF, blink(t, CAR_TURN)   # 왼쪽은 꺼 둠 (2026-11-11 실물 확인 후 요청)
    if state == PARKING:
        c = blink(t, CAR_TURN)
        return c, c
    if state == PARKED:
        c = blink(t, (1.0, 1.0, 1.0))
        return c, c
    return OFF, OFF
