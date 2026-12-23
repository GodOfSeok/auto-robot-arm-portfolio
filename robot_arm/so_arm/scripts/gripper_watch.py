"""그리퍼 % 를 0.5초마다 보여 주기 — 손으로 닫고 열어서 0% / 100% 방향이 맞는지 확인.

    python3 scripts/gripper_watch.py /dev/ttyACM0

토크는 켜지 않는다 (손으로 움직일 수 있게). 끝내기 Ctrl+C
"""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 설치 안 해도 soarm 을 찾게
from soarm import Robot  # noqa: E402
from soarm.robot import port_from_argv  # noqa: E402


def main():
    bot = Robot(port_from_argv(sys.argv))                       # 포트를 빼면 SOARM_PORT · 꽂힌 보드
    print("그리퍼를 손으로 끝까지 닫으면 0%, 끝까지 열면 100% 가 나와야 합니다. 끝내기 Ctrl+C")
    try:
        while True:
            print(f"\r그리퍼 {bot.gripper_percent():5.1f}%   ", end="", flush=True)
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n끝")
    finally:
        bot.close()


if __name__ == "__main__":
    main()
