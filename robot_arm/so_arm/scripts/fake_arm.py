"""팔 없이 시험할 때 '팔 역할'. 신호만 보낸다 (팔 · 카메라는 안 씀, ROS2 필요).

  🦾 팔 Pi 에서 (fake_car.py 와 같이):
    python3 scripts/fake_arm.py              키를 눌러 신호 보내기: s=stop, l=slow, g=go, f=fail, q=끝
    python3 scripts/fake_arm.py --demo       slow → 2초 → stop → 5초 → go 를 자동으로 한 번

  🚗 차 팀이 진짜 차로 시험할 때 (차 Pi 의 컨테이너 안에서):
    cd ~/ros2_ws/src/auto-robot-arm/robot_arm/so_arm
    python3 scripts/fake_arm.py --demo

  계획 B (config/car_link.json 의 plan 이 B 이거나 --plan B):
    차가 '③ 도착' 을 보내면, --wait 초 뒤에 done 을 자동으로 보낸다 (공 넣는 시간 흉내)
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mission"))
from car_link import CarLink, load_config  # noqa: E402
from common import say  # noqa: E402

KEYS = {"s": "stop", "l": "slow", "g": "go", "f": "fail"}
DEMO = (("slow", 2.0), ("stop", 5.0), ("go", 0.0))     # (신호, 보낸 뒤 기다리는 초)


def send_key(link: CarLink, key: str) -> str | None:
    """키 하나 → 신호 보내기. 보낸 신호 이름, 모르는 키면 None"""
    word = KEYS.get(key.strip().lower())
    if word is None:
        return None
    answered = getattr(link, word)()
    if link.plan == "A" and word != "slow":
        say(f"   차 대답: {link.car_state or '없음'}" + ("" if answered else "  (대답 없음 — 차가 /car/state 를 보내나요?)"))
    return word


def run_demo(link: CarLink, wait=time.sleep) -> list[str]:
    """slow → stop → go 를 순서대로. 보낸 신호 목록"""
    done = []
    for word, pause in DEMO:
        say(f"[데모] {word}")
        getattr(link, word)()
        done.append(word)
        if pause:
            say(f"[데모] {pause:.0f}초 기다림")
            wait(pause)
    return done


def run_plan_b(link: CarLink, wait_s: float) -> None:
    say(f"계획 B: 차의 '③ 도착' 기다리는 중 → 오면 {wait_s:.0f}초 뒤 done (Ctrl+C 끝)")
    while True:
        if link.arrived():
            say("🚗 ③ 도착 받음 → 공 넣는 척")
            link.spin(wait_s)
            link.go()
        link.spin(0.05)


def main():
    ap = argparse.ArgumentParser(description="팔 없이 시험할 때 팔 역할 (신호만 보냄)")
    ap.add_argument("--plan", choices=["A", "B"], help="기본: config/car_link.json 의 plan")
    ap.add_argument("--demo", action="store_true", help="slow → stop → go 를 자동으로 (계획 A)")
    ap.add_argument("--wait", type=float, default=5.0, help="계획 B: 도착 후 done 까지 초")
    args = ap.parse_args()
    cfg = load_config()
    if args.plan:
        cfg["plan"] = args.plan
    link = CarLink(cfg)
    if link.node is None:
        sys.exit("ROS2 가 필요합니다: source /opt/ros/humble/setup.bash 후 다시 실행")
    try:
        if link.plan == "B":
            run_plan_b(link, args.wait)
        elif args.demo:
            run_demo(link, wait=link.spin)
        else:
            say("키 + Enter: s=stop, l=slow, g=go, f=fail, q=끝")
            for line in sys.stdin:
                if line.strip().lower() == "q":
                    break
                if send_key(link, line) is None:
                    say("s · l · g · f · q 중 하나")
    except KeyboardInterrupt:
        pass
    finally:
        say("끝")
        link.close()


if __name__ == "__main__":
    main()
