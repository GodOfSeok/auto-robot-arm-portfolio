"""손끝을 cm 단위로 움직여 보기 — 그리퍼 기울기는 그대로 (2단계: 팔이 계산대로 가는지 확인).

    python3 scripts/jog.py /dev/ttyACM0 --check     먼저! 방향 확인 (토크를 풀고 읽기만)
    python3 scripts/jog.py /dev/ttyACM0
    python3 scripts/jog.py fake                     가상 팔로 연습

0. --check: 손으로 관절을 하나씩 움직이며 각도 부호가 아래 표와 맞는지 본다. 하나라도 반대면
   data/calibration.json 의 그 관절에 "invert": true 를 넣는다 (안 그러면 계산과 반대로 움직인다)
       base         + = 위에서 볼 때 시계 방향 (팔이 오른쪽으로)
       shoulder     + = 위팔이 앞으로 숙여짐
       elbow        + = 아래팔이 아래로 굽혀짐
       wrist_pitch  + = 그리퍼가 아래로 숙여짐
   그리고 손끝을 손으로 올리면 z 가 커지고, 앞으로 밀면 x 가 커지고, 왼쪽으로 옮기면 y 가 커져야 한다
1. 시작하면 토크가 꺼져 있는 팔은 손으로 '그리퍼가 아래를 보는 자세' 에 두고 Enter → 잠근다
   (그때 그리퍼 기울기를 기억하고, 앞으로 이 기울기를 지킨다)
2. 명령을 치면 계산한 관절 각도를 먼저 보여 주고, Enter 를 쳐야 움직인다

명령 (cm, 한 번에 3 cm 까지)
    x 1       앞으로 1 cm        x -1   뒤로
    y 1       왼쪽으로 1 cm      y -1   오른쪽
    z 1       위로 1 cm          z -1   아래로
    p         지금 손끝 위치
    free      토크 풀기 (손으로 옮긴 뒤 lock)
    lock      잠그고 지금 기울기를 새로 기억
    q         끝내기 (3초 세고 토크를 푼다 → 팔을 받치세요)

좌표: x 앞 · y 왼쪽 · z 위 (팔 받침 기준). 자로 실제 움직인 거리를 재서 계산과 비교해 보자.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 설치(pip install -e) 안 해도 soarm 을 찾게
import math  # noqa: E402
import time  # noqa: E402

from soarm import Robot  # noqa: E402
from soarm.robot import port_from_argv  # noqa: E402
from soarm.cartesian import JOINT_NAMES, MAX_STEP_M, Jogger, Unreachable, current_q, tip_and_pitch  # noqa: E402
from soarm.safety import release  # noqa: E402

SPEED = 100                     # 서보 속도 (틱/초). 100 ≈ 8.8°/s — 처음엔 천천히


def fmt(p):
    return f"x {p[0] * 1000:6.1f}  y {p[1] * 1000:6.1f}  z {p[2] * 1000:6.1f} mm"


def lock_here(bot) -> Jogger:
    bot.torque(True)                                            # 목표 = 지금 위치로 맞추고 켠다 → 튀지 않음
    jog = Jogger(bot)
    print(f"잠금. 손끝 {fmt(jog.tip())}, 그리퍼 기울기 {math.degrees(jog.pitch):.1f}° "
          "(바로 아래 = -90°) 를 지킵니다")
    return jog


def check(bot):
    """토크를 풀고 관절 각도(URDF) · 손끝 · 기울기를 계속 보여 준다 (Ctrl+C 로 끝)"""
    input("방향 확인: 토크를 풉니다. 팔을 손으로 받치고 Enter...")
    bot.torque(False)
    print("관절을 하나씩 손으로 움직여 보세요. 끝내기 Ctrl+C")
    try:
        while True:
            q = current_q(bot)
            p, pitch = tip_and_pitch(q)
            joints = "  ".join(f"{JOINT_NAMES[j]} {q[j]:6.1f}" for j in range(4))
            print(f"\r{joints}  | 손끝 {fmt(p)}  기울기 {math.degrees(pitch):6.1f}°   ", end="", flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n끝. 토크는 풀린 채입니다")


def main():
    bot = Robot(port_from_argv(sys.argv), speed=SPEED)          # 포트를 빼면 SOARM_PORT · 꽂힌 보드
    try:
        if "--check" in sys.argv:
            check(bot)
        else:
            repl(bot)
    finally:
        release(bot)                                            # 3초 세고 토크 풀기 (이미 풀려 있으면 그냥 끝)
        bot.close()


def repl(bot):
    """명령을 한 줄씩 받아 움직인다 (q · Ctrl+C 로 끝)"""
    if not bot.is_locked():
        input("토크가 꺼져 있습니다. 팔을 손으로 '그리퍼가 아래를 보는 자세' 에 두고 Enter (잠급니다)...")
    jog = lock_here(bot)
    print("명령: x/y/z <cm> · p · free · lock · q")

    while True:
        try:
            cmd = input("> ").strip().lower().split()
        except (EOFError, KeyboardInterrupt):
            break
        if not cmd:
            continue
        if cmd[0] == "q":
            break
        if cmd[0] == "p":
            print("손끝", fmt(jog.tip()))
            continue
        if cmd[0] == "free":
            input("토크를 풉니다. 팔을 손으로 받치고 Enter...")
            bot.torque(False)
            print("풀림. 손으로 옮긴 뒤 lock")
            continue
        if cmd[0] == "lock":
            jog = lock_here(bot)
            continue
        if cmd[0] not in ("x", "y", "z") or len(cmd) != 2:
            print("예: x 1 · y -0.5 · z 2 · p · free · lock · q")
            continue
        try:
            cm = float(cmd[1])
        except ValueError:
            print("숫자를 주세요 (cm)")
            continue
        if not bot.is_locked():
            print("토크가 꺼져 있습니다. lock 을 먼저")
            continue

        d = {"x": 0.0, "y": 0.0, "z": 0.0}
        d[cmd[0]] = cm / 100
        try:
            plan = jog.plan(d["x"], d["y"], d["z"])
        except Unreachable as e:
            print("못 갑니다:", e, f"(한 번에 최대 {MAX_STEP_M * 100:.0f} cm)")
            continue
        print(plan.describe())
        if input("Enter = 움직이기, n = 취소 > ").strip().lower() == "n":
            continue
        arrived = jog.execute(plan)
        err = (arrived - plan.tip_to) * 1000
        print(f"도착 {fmt(arrived)}   계산과 차이 x {err[0]:+.1f} y {err[1]:+.1f} z {err[2]:+.1f} mm "
              f"(서보가 읽은 각도로 계산)")
    print("끝")


if __name__ == "__main__":
    main()
