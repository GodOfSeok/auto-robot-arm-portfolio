"""그리퍼: 공을 잡았는지 판정하는 기준 재기 (data/mission.json 의 hold_min).

    python3 mission/grip_test.py                          손으로 닫아서 잰다 (기본, 토크 꺼짐)
    python3 mission/grip_test.py /dev/ttyACM0 --motor     모터가 닫아서 잰다 (미션과 같은 방식)
    python3 mission/grip_test.py /dev/ttyACM0 --open 70   열기 값도 바꾸기

원리: 그리퍼를 끝까지 닫으면
    빈손   → 끝까지 닫힌다           (예: 2%)
    공 있음 → 공에 막혀 덜 닫힌다     (예: 35%)
그 중간을 기준(hold_min)으로 저장한다. 미션 중에는 닫은 뒤 이 값보다 열려 있으면 '잡았다' 로 본다.
"""
import statistics
import sys
import time

from common import grip, load_settings, save_settings, say

from soarm import Robot
from soarm.robot import port_from_argv
from soarm.safety import release


def main():
    st = load_settings()
    if "--open" in sys.argv:
        st["open"] = float(sys.argv[sys.argv.index("--open") + 1])
    bot = Robot(port_from_argv(sys.argv))      # 포트를 빼면 SOARM_PORT · 꽂힌 보드
    try:
        empty, ball = measure_motor(bot, st) if "--motor" in sys.argv else measure_hand(bot)
        decide(empty, ball, st)
    except KeyboardInterrupt:
        say("멈춤")
    finally:
        release(bot)                                            # 토크가 켜져 있으면 3초 세고 풀기
        bot.close()


def read_pct(bot, n=7):
    """그리퍼 % 를 여러 번 읽어 가운데값 (손이 살짝 흔들려도 괜찮게)"""
    vals = []
    for _ in range(n):
        p = bot.gripper_percent()
        if p is not None:
            vals.append(p)
        time.sleep(0.03)
    return round(statistics.median(vals), 1) if vals else None


def measure_hand(bot):
    """그리퍼 토크를 풀고, 손으로 닫은 자리의 % 를 읽는다"""
    bot.torque(False, 6)                                        # 그리퍼만 푼다 (팔은 건드리지 않음)
    say("그리퍼 토크를 풀었습니다. 손으로 움직이세요")
    empty, ball = [], []
    for k in range(2):                                          # 두 번씩 재서 흔들림을 본다
        input(f"\n[빈손 {k + 1}/2] 그리퍼를 손으로 '끝까지 닫고' 잡은 채 Enter...")
        empty.append(read_pct(bot))
        say(f"  빈손으로 닫음 → {empty[-1]}%")
        input(f"[공 {k + 1}/2] 공을 그리퍼 사이에 넣고 '공에 닿을 때까지' 닫은 채 Enter...")
        ball.append(read_pct(bot))
        say(f"  공 잡음 → {ball[-1]}%")
    return empty, ball


def measure_motor(bot, st):
    """모터가 '끝까지 닫아' 를 받고 멈춘 자리의 % (공에 막히면 덜 닫힌다)"""
    bot.torque(True)                                            # 팔은 지금 자세 그대로 잠근다
    empty, ball = [], []
    for k in range(2):
        grip(bot, st["open"])
        input(f"\n[빈손 {k + 1}/2] 그리퍼 사이를 비우고 Enter (모터가 닫습니다)...")
        empty.append(grip(bot, st["close"]))
        say(f"  빈손으로 닫음 → {empty[-1]}%")
        grip(bot, st["open"])
        input(f"[공 {k + 1}/2] 공을 그리퍼 사이에 손으로 대고 Enter (모터가 닫습니다. 공이 잡히면 손을 떼세요)...")
        ball.append(grip(bot, st["close"]))
        say(f"  공 잡음 → {ball[-1]}%   부하 {bot.driver.get_load(6)}")
    grip(bot, st["open"])
    return empty, ball


def decide(empty, ball, st):
    """빈손 최대와 공 최소의 중간을 기준으로 저장"""
    if None in empty or None in ball:
        sys.exit("그리퍼 값을 읽지 못했습니다 (calibration.json 의 6번 범위 확인)")
    hi_empty, lo_ball = max(empty), min(ball)
    if lo_ball - hi_empty < 5:
        sys.exit(f"빈손({hi_empty}%) 과 공({lo_ball}%) 차이가 5% 도 안 됩니다. 공이 너무 작거나 그리퍼에 안 걸렸습니다")
    hold_min = round((hi_empty + lo_ball) / 2, 1)
    path = save_settings(open=st["open"], close=st["close"], hold_min=hold_min)
    say(f"기준 저장: {hold_min}% 보다 열려 있으면 '잡음'  (빈손 최대 {hi_empty}%, 공 최소 {lo_ball}%) → {path}")


if __name__ == "__main__":
    main()
