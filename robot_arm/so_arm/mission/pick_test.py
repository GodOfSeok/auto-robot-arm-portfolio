"""공 집기만 시험 — 카메라 · 차 없이. 가르친 자세로 집어 보고, 잡았는지 판정이 맞는지 본다.

    python3 mission/pick_test.py red            빨간 공 집기 (3번까지) → 다시 제자리에 내려놓기
    python3 mission/pick_test.py blue
    python3 mission/pick_test.py red --place    집어서 차 바구니에 넣기까지 (run.py 와 같게: wait 로 와서 카메라로
                                                바구니를 보고 그 자리에 떨어뜨림 — basket.py learn · teach 가 먼저 필요)
    python3 mission/pick_test.py red -n 5       5번 되풀이 (성공률 보기)

run.py 의 pick() 을 그대로 쓴다 → 여기서 잘 되면 미션에서도 같은 동작.
Ctrl+C: 그 자리에서 멈춘다. 끝낼 때는 3초 세고 토크를 푼다 (팔을 받치세요).
"""
import argparse
import sys

from common import go_wait, grip, load_settings, say
from run import FAST, SLOW, pick, place

from soarm import Robot, RobotError
from soarm.safety import release


def put_back(bot, color, st):
    """잡은 공을 원래 바구니에 내려놓는다 (그리퍼 사이에 공이 있던 높이에서 열기)"""
    say(f"  {color} 공을 제자리에 내려놓기")
    bot.go_pose(color, SLOW)
    grip(bot, st["open"])
    bot.go_pose(f"above_{color}", SLOW)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("color", choices=["red", "blue"])
    ap.add_argument("port", nargs="?", help="팔 포트. 빼면 SOARM_PORT · 꽂힌 보드")
    ap.add_argument("--place", action="store_true", help="집은 공을 차 바구니에 넣기까지")
    ap.add_argument("-n", type=int, default=1, help="몇 번 되풀이할지")
    ap.add_argument("--check-grip", action="store_true", help="그리퍼 %% 로 잡았는지 판정 (기본: 한 번 닫으면 잡았다고 봄)")
    args = ap.parse_args()

    st = load_settings()
    if args.check_grip:
        st["check_grip"] = True
        if st["hold_min"] is None:
            sys.exit("집기 판정 기준이 없습니다. 먼저:  python3 mission/grip_test.py --motor")
    need = ["wait", f"above_{args.color}", args.color]
    cap = samples = None
    if args.place:                                              # 바구니 자리는 카메라로 (run.py 와 같은 place)
        import basket
        samples = basket.samples_or_exit()
        problems = basket.check_samples(samples)
        if problems or not basket.ready():
            sys.exit("바구니에 넣으려면 먼저:  python3 mission/basket.py learn → teach  (" + " / ".join(problems) + ")")
        try:
            cap = basket.open_camera()
        except RuntimeError as e:
            sys.exit(str(e))
        basket.check_size(cap)

    bot = Robot(args.port)
    try:
        missing = [n for n in need if n not in bot.poses()]
        if missing:
            sys.exit(f"아직 없는 자세: {missing}.  python3 mission/teach.py {' '.join(missing)}")
        bot.torque(True)
        grip(bot, st["open"])
        go_wait(bot, FAST)
        results = []
        for k in range(1, args.n + 1):
            if args.n > 1:
                say(f"=== {k}/{args.n} ===")
            tries = pick(bot, args.color, st)                   # 성공하면 몇 번째에 잡았는지, 실패 0
            results.append(tries)
            if not tries:
                say("  3번 모두 실패")
            elif args.place:
                if not place(bot, st, samples, cap):            # wait → 바구니 보고 → 떨어뜨림 → wait
                    say("  바구니에 못 넣음 → 공을 제자리에")
                    put_back(bot, args.color, st)
                elif k < args.n:
                    input("공을 다시 원래 바구니에 넣고 Enter...")
                continue
            else:
                put_back(bot, args.color, st)
            go_wait(bot, FAST)
        ok = [t for t in results if t]
        say(f"결과: {len(ok)}/{len(results)} 성공  (시도 횟수 {results}; 1 = 한 번에, 0 = 실패)")
    except KeyboardInterrupt:
        bot.stop()
        say("멈춤")
    except RobotError as e:                                     # 그리퍼가 안 움직임 · 토크 안 켜짐 등: 이유만 보여 주고 끝
        bot.stop()
        say(f"오류: {e}")
    finally:
        if cap is not None:
            cap.release()
        release(bot)                                            # 3초 세고 토크 풀기
        bot.close()


if __name__ == "__main__":
    main()
