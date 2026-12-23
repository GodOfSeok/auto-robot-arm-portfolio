"""팔 안전 도우미 — 움직이기 전에 토크가 정말 켜졌는지 확인 · 프로그램을 끝낼 때 토크 풀기.

    from soarm.safety import ensure_locked, release
    ensure_locked(bot, [6])      # 그리퍼 토크가 꺼져 있으면 다시 켠다. 안 켜지면 원인과 함께 RobotError
    ...
    release(bot)                 # 3초 세고 토크를 푼다 (팔이 처지니 받치라고 알려 준다)

왜 필요한가: STS3215 서보는 과부하 · 과열이면 스스로 토크를 끈다. 통신이 한 번 끊겨 토크 상태를
못 읽을 때도 있다. 그러면 SDK 가 '토크가 꺼진 관절이 있습니다' 로 멈춘다.
"""
from __future__ import annotations

import time

from .driver_sdk import JOINT_IDS, JOINT_NAMES
from .robot import RobotError


def ensure_locked(bot, joints=None, tries: int = 3) -> list:
    """joints(기본 6개 모두) 의 토크가 켜져 있게 한다. 꺼진 관절만 다시 켠다 (지금 자리 그대로).
    돌려주는 값: 꺼져 있었던 관절 번호 목록 (모두 켜져 있었으면 빈 목록)"""
    ids = list(joints or JOINT_IDS)
    first = [s for s in ids if not bot.driver.get_torque(s)]
    if first:                                                   # 켜 두었는데 꺼져 있었다 → 이유를 짐작할 수 있게 알린다
        volts = [v for v in (bot.driver.get_voltage(s) for s in first) if v]
        how = "모든 관절이 한꺼번에 → 팔 12V 전원이 순간 모자랐을 가능성 (빠른 · 큰 움직임)" if len(first) >= 4 else               "한 관절만 → 그 관절이 걸렸거나 과부하"
        print(f"⚠ 토크가 꺼져 있던 관절을 다시 켭니다: {[JOINT_NAMES[s - 1] for s in first]}"
              f"  (전압 {min(volts) if volts else '?'}V) — {how}", flush=True)
    off = ids
    for _ in range(tries):
        off = [s for s in ids if not bot.driver.get_torque(s)]   # None(못 읽음) 도 꺼진 것으로 보고 다시 켠다
        if not off:
            return first
        for s in off:
            bot.torque(True, s)                                 # SDK 가 목표 = 지금 위치로 먼저 써서 튀지 않는다
        time.sleep(0.05)
    off = [s for s in ids if not bot.driver.get_torque(s)]
    if not off:
        return first
    silent = [s for s in off if not bot.driver.ping(s)]
    if silent:                                                  # 아예 대답이 없음 → 과열이 아니라 연결 문제
        names = ", ".join(JOINT_NAMES[s - 1] for s in silent)
        raise RobotError(f"{names} 서보가 응답하지 않습니다 (통신 끊김). 확인: ① 이 팔을 쓰는 다른 프로그램이 "
                         "켜져 있지 않은지 (다른 터미널의 cam_view · jog · run) ② 그 서보로 가는 3핀 케이블이 "
                         "헐겁지 않은지 ③ 팔 12V 전원")
    info = ", ".join(f"{JOINT_NAMES[s - 1]}(온도 {bot.driver.get_temperature(s)}°C, "
                     f"전압 {bot.driver.get_voltage(s)}V)" for s in off)
    raise RobotError(f"토크가 켜지지 않습니다: {info}. 서보가 과부하 · 과열로 스스로 꺼졌을 수 있습니다 → "
                     "팔 12V 전원을 껐다 켜고, 그리퍼가 물체를 너무 세게 누르지 않는지 확인하세요")


def release(bot, seconds: float = 3) -> None:
    """끝낼 때 토크 풀기. 이미 다 풀려 있으면 아무것도 안 한다. 어떤 오류가 나도 프로그램 끝내기를 막지 않는다."""
    if bot is None:
        return
    try:
        if not any(bot.driver.get_torque(s) for s in JOINT_IDS):
            return
        print(f"\n{seconds:.0f}초 뒤 토크를 풉니다. 팔이 처지니 손으로 받치세요...", flush=True)
        try:
            time.sleep(seconds)
        except KeyboardInterrupt:                               # 기다리는 중에 Ctrl+C → 바로 푼다
            pass
        bot.torque(False)
        print("토크 꺼짐", flush=True)
    except Exception as e:                                      # 선이 빠졌어도 끝내기는 계속
        print(f"토크 끄기 실패: {e}", flush=True)
