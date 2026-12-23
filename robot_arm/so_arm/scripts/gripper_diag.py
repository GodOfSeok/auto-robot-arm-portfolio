"""그리퍼가 명령에 안 움직일 때 원인 찾기 — 서보 설정을 읽고, 30% · 70% 로 직접 움직여 본다.

    python3 scripts/gripper_diag.py

보는 것
  1. calibration.json 의 그리퍼 범위와 지금 위치
  2. 서보 안에 저장된 제한 (각도 제한 · 최대 힘 · 모드 · 오류 상태)
     — 각도 제한이 예전 범위로 남아 있으면 그 밖의 목표는 서보가 무시하거나 잘라 버린다
  3. 토크를 켜고 30% → 70% 로 보내면서 0.2초마다 위치 · 부하
끝나면 3초 세고 토크를 푼다.
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from soarm import Robot  # noqa: E402
from soarm.driver_sdk import JOINT_LIMITS  # noqa: E402
from soarm.robot import port_from_argv  # noqa: E402
from soarm.safety import release  # noqa: E402

G = 6
# STS3215 메모리 주소 (Feetech 표)
REGS = [
    ("최소 각도 제한 (EEPROM 9)", 9, 2),
    ("최대 각도 제한 (EEPROM 11)", 11, 2),
    ("최대 힘 (EEPROM 16, 1000=100%)", 16, 2),
    ("모드 (EEPROM 33, 0=위치)", 33, 1),
    ("힘 제한 (RAM 48, 1000=100%)", 48, 2),
    ("토크 (RAM 40)", 40, 1),
    ("목표 위치 (RAM 42)", 42, 2),
    ("목표 속도 (RAM 46)", 46, 2),
    ("오류 상태 (RAM 65, 0=정상)", 65, 1),
]


def read(drv, addr, n):
    d = drv._read(G, addr, n)
    if d is None:
        return None
    return d[0] if n == 1 else d[0] | (d[1] << 8)


def watch(bot, pct, seconds=2.0):
    print(f"\n→ {pct}% 로 보냄", flush=True)
    bot.gripper(pct, speed=300)
    goal = bot._goals.get(G)
    t0 = time.time()
    while time.time() - t0 < seconds:
        pos = bot.driver.get_position(G)
        print(f"   {time.time() - t0:4.1f}s  위치 {pos}  (목표 {goal})  {bot.gripper_percent()}%  "
              f"부하 {bot.driver.get_load(G)}", flush=True)
        time.sleep(0.2)


def main():
    bot = Robot(port_from_argv(sys.argv))
    try:
        lim = JOINT_LIMITS.get(G, {})
        print(f"calibration.json 그리퍼: min {lim.get('min')}  max {lim.get('max')}  flip {lim.get('flip', False)}")
        print(f"지금 위치 {bot.driver.get_position(G)}  ({bot.gripper_percent()}%)")
        print("\n서보 안의 설정")
        for name, addr, n in REGS:
            print(f"   {name:32s} {read(bot.driver, addr, n)}")

        input("\n토크를 켜고 그리퍼를 30% → 70% 로 움직여 봅니다. 그리퍼 사이를 비우고 Enter...")
        bot.torque(True, G)
        print(f"토크 켠 뒤: 토크 {bot.driver.get_torque(G)}, 오류 상태 {read(bot.driver, 65, 1)}")
        watch(bot, 30)
        watch(bot, 70)
        print(f"\n끝: 오류 상태 {read(bot.driver, 65, 1)}, 온도 {bot.driver.get_temperature(G)}°C")
    except KeyboardInterrupt:
        bot.stop()
    finally:
        release(bot)
        bot.close()


if __name__ == "__main__":
    main()
