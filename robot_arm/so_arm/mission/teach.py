"""미션 자세 티칭 — 손으로 자세를 잡고 Enter 로 저장 (data/poses.json).

    python3 mission/teach.py wait above_red red above_blue blue    5개 모두 (이름을 꼭 적는다 — 빈 채로는 안 함)
    python3 mission/teach.py red above_red    고치고 싶은 자세만 다시
    python3 mission/teach.py --check          저장한 자세로 차례로 가 보기 (토크 켜고 천천히)
    python3 mission/teach.py --forget up above_basket   이제 안 쓰는 자세 지우기 (여러 개 가능)

자세 (mission/common.py 의 POSES)
    wait          대기 (가운데): 그리퍼 카메라가 차 바구니 자리를 위에서 내려다봄
    above_red     빨강 공 바구니 (왼쪽) 위 5 cm     red    빨강 공을 감싸는 높이 (그리퍼 벌린 채)
    above_blue    파랑 공 바구니 (오른쪽) 위 5 cm   blue   파랑 공을 감싸는 높이
    (차 바구니에 놓는 자세는 가르치지 않는다 — wait 카메라로 바구니를 보고 매번 계산: mission/basket.py)
    → 색을 읽으면 빨강은 red 자세(왼쪽), 파랑은 blue 자세(오른쪽)로 간다. 좌우가 바뀌면 티칭만 바꾸면 된다

wait 자세는 카메라 화면을 보면서 잡는 게 좋다:  python3 scripts/cam_view.py --arm --free --name wait
(창에서 s 로 저장. 그 자세는 여기서 다시 안 해도 된다:  teach.py above_red red ...)
포트를 빼면 SOARM_PORT, 그다음 꽂힌 보드 하나. 줘도 된다 (teach.py /dev/ttyACM1 red)
"""
import sys

from common import POSES, go_wait, grip, load_settings, say

from soarm import Robot
from soarm.robot import port_from_argv
from soarm.safety import release

SLOW = 200                      # --check 로 돌 때 속도 (틱/초 ≈ 18°/s)


def teach(bot, names):
    input("토크를 풉니다. 팔을 손으로 받치고 Enter...")
    bot.torque(False)
    for name in names:
        input(f"\n[{name}] {POSES[name]}\n  자세를 잡고 Enter: ")
        bot.save_pose(name)
        a = bot.poses()[name]["angles"]
        print(f"  저장 {name:13s}" + " ".join(f"{a[i]:7.1f}" for i in range(1, 6)))
    bot.torque(True)                                            # 마지막 자세에서 잠근다 (튀지 않게)
    missing = [n for n in POSES if n not in bot.poses()]
    say("잠갔습니다." + (f" 아직 없는 자세: {missing}" if missing else f" 자세 {len(POSES)}개가 모두 있습니다."))


def check(bot):
    """저장한 자세를 미션 순서대로 천천히 가 본다 (그리퍼는 열어 둔 채)"""
    have = bot.poses()
    missing = [n for n in POSES if n not in have]
    if missing:
        sys.exit(f"아직 없는 자세: {missing}")
    bot.torque(True)
    grip(bot, load_settings()["open"])
    route = ["wait", "above_red", "red", "above_red", "wait",
             "above_blue", "blue", "above_blue", "wait"]
    for name in route:
        input(f"→ {name} 로 갑니다 (Enter, 멈추려면 Ctrl+C) ")
        if name == "wait":
            go_wait(bot, SLOW)
        else:
            bot.go_pose(name, SLOW)
    say("끝")


def pose_names(args) -> list:
    """명령줄에서 가르칠 자세 이름들. 이름을 안 주거나 모르는 이름이 있으면 멈춘다
    (예전에는 모르는 이름이면 '전부' 를 가르쳐서, wait 까지 덮어쓸 수 있었다)"""
    words = [a for a in args if not a.startswith("-") and not a.startswith("/dev/")
             and not a.upper().startswith("COM") and a.lower() != "fake"]
    known = list(POSES)
    unknown = [w for w in words if w not in known]
    if unknown:
        sys.exit(f"모르는 자세 이름: {unknown}.  가르칠 수 있는 것: {known}")
    if not words:
        sys.exit("가르칠 자세 이름을 적어 주세요 (wait 는 바꾸면 바구니 예시가 다 틀려지니 조심):\n"
                 "  python3 mission/teach.py above_red red above_blue blue")
    return words


def backup_poses() -> None:
    """가르치기 전에 data/poses.json → data/poses.bak.json (잘못 덮어써도 되돌릴 수 있게)"""
    import shutil

    from soarm.robot import POSES_FILE
    if POSES_FILE.exists():
        shutil.copyfile(POSES_FILE, POSES_FILE.with_name("poses.bak.json"))


def main():
    bot = Robot(port_from_argv(sys.argv))                       # 포트를 빼면 SOARM_PORT · 꽂힌 보드
    if "--forget" in sys.argv:                                  # 자세 지우기 (팔은 안 움직임)
        names = [a for a in sys.argv[sys.argv.index("--forget") + 1:] if not a.startswith("-")]
        for n in names:
            say(f"{n}: " + ("지움" if bot.delete_pose(n) else "없음"))
        bot.close()
        return
    try:
        if "--check" in sys.argv:
            check(bot)
        else:
            names = pose_names(sys.argv[1:])
            backup_poses()
            teach(bot, names)
    except KeyboardInterrupt:
        bot.stop()
        say("멈춤")
    finally:
        release(bot)                                            # 3초 세고 토크 풀기
        bot.close()


if __name__ == "__main__":
    main()
