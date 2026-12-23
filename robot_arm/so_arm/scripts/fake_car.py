"""차 없이 팔을 시험할 때 '차 역할'. 팔 Pi 에서 터미널을 하나 더 열고 실행한다 (ROS2 필요).

    python3 scripts/fake_car.py                # 계획 A: /arm/command 를 받으면 찍고, /car/state 로 대답
    python3 scripts/fake_car.py --delay 0.5    # 0.5초 늦게 대답 (차가 실제로 멈추는 데 걸리는 시간 흉내)
    python3 scripts/fake_car.py --no-answer    # 대답 안 하는 차 (차 팀이 /car/state 를 아직 안 만든 상황)
    python3 scripts/fake_car.py --plan B       # 계획 B: Enter 를 누르면 '③ 도착' 을 보내고, 팔의 결과를 받는다

같이 쓰기 (팔 Pi, 터미널 2개)
    터미널 1:  python3 scripts/fake_car.py
    터미널 2:  python3 scripts/fake_arm.py      (또는 미션 코드)
두 터미널 모두 ROS_DOMAIN_ID 가 같아야 한다 (config/car_link.json 의 domain_id).
"""
from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mission"))
from car_link import load_config  # noqa: E402
from common import say  # noqa: E402

SAFETY_SECONDS = 60.0     # 약속: stop 후 이 시간 안에 go / fail 이 없으면 차가 그냥 출발
STATE_EVERY = 0.2         # 실제 차처럼 상태를 주기적으로 보낸다 (초)


class FakeCar:
    """차의 행동만 흉내 내는 부분 (ROS2 없이 시험할 수 있게 따로 둔다)"""

    def __init__(self, cfg: dict, delay: float = 0.0):
        words = cfg["A"]["words"]
        states = cfg["A"]["car_states"]
        self.word_of = {v: k for k, v in words.items()}      # 받은 글자 → stop · slow · go · fail
        self.STOPPED, self.MOVING = states["stopped"], states["moving"]
        self.delay = delay
        self.state = self.MOVING
        self.speed = "보통"
        self.held_since: float | None = None
        self._pending: tuple[float, str] | None = None        # (바뀔 시각, 바뀔 상태)
        self.count: dict[str, int] = {}

    def on_command(self, text: str, now: float) -> str:
        """팔이 보낸 글자 하나 → 화면에 찍을 한 줄"""
        word = self.word_of.get(text)
        self.count[text] = self.count.get(text, 0) + 1
        repeat = f" (같은 신호 {self.count[text]}번째)" if self.count[text] > 1 else ""
        if word is None:
            return f"⚠️ 모르는 신호 '{text}' — config/car_link.json 의 words 확인"
        if word == "slow":
            self.speed = "천천히"
            return f"🐢 slow 받음 → 속도 낮춤{repeat}"
        if word == "stop":
            if self.held_since is None:
                self.held_since = now
                self._pending = (now + self.delay, self.STOPPED)
            return f"🛑 stop 받음 → 정지{repeat}"
        # go · fail
        self.held_since = None
        self.speed = "보통"
        self._pending = (now + self.delay, self.MOVING)
        label = "✅ go 받음 → 출발 (공 넣기 성공)" if word == "go" else "❌ fail 받음 → 공 없이 출발"
        return label + repeat

    def tick(self, now: float) -> str | None:
        """시간이 지나서 바뀌는 것 (대답 지연 · 안전장치). 바뀌면 찍을 한 줄"""
        if self._pending and now >= self._pending[0]:
            self.state = self._pending[1]
            self._pending = None
            if self.state == self.MOVING:
                self.count.clear()
            return f"   차 상태 → {self.state}"
        if self.held_since is not None and now - self.held_since > SAFETY_SECONDS:
            self.held_since = None
            self.state = self.MOVING
            self.count.clear()
            return f"⏰ stop 후 {SAFETY_SECONDS:.0f}초 동안 go / fail 이 없음 → 안전장치로 출발"
        return None


def run_plan_a(rclpy, node, String, cfg, delay, answer):
    p = cfg["A"]
    car = FakeCar(cfg, delay)
    pub = node.create_publisher(String, p["state_topic"], 10) if answer else None

    def on_cmd(msg):
        say(car.on_command(msg.data, time.time()))

    node.create_subscription(String, p["command_topic"], on_cmd, 10)
    say(f"가짜 차 (계획 A): {p['command_topic']} 받는 중"
        + (f", {p['state_topic']} 로 대답 (지연 {delay}초)" if answer else ", 대답 안 함 (--no-answer)"))
    last = 0.0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        now = time.time()
        line = car.tick(now)
        if line:
            say(line)
        if pub is not None and now - last >= STATE_EVERY:
            pub.publish(String(data=car.state))
            last = now


def run_plan_b(rclpy, node, String, cfg):
    p = cfg["B"]
    pub = node.create_publisher(String, p["arrived_topic"], 10)
    node.create_subscription(String, p["result_topic"], lambda m: say(f"📨 팔의 결과: {m.data}"), 10)
    say(f"가짜 차 (계획 B): Enter → {p['arrived_topic']} 로 '③ 도착' / {p['result_topic']} 받는 중 (Ctrl+C 끝)")
    pressed = []
    threading.Thread(target=lambda: [pressed.append(1) for _ in iter(sys.stdin.readline, "")],
                     daemon=True).start()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if pressed:
            pressed.clear()
            for _ in range(cfg["repeat"]):
                pub.publish(String(data="arrived"))
            say("🚗 ③ 도착 보냄")


def main():
    ap = argparse.ArgumentParser(description="차 없이 팔 시험할 때 차 역할")
    ap.add_argument("--plan", choices=["A", "B"], help="기본: config/car_link.json 의 plan")
    ap.add_argument("--delay", type=float, default=0.0, help="대답을 늦추는 시간(초). 계획 A")
    ap.add_argument("--no-answer", action="store_true", help="/car/state 를 보내지 않음. 계획 A")
    args = ap.parse_args()
    cfg = load_config()
    plan = args.plan or cfg["plan"]
    try:
        import rclpy
        from std_msgs.msg import String
    except ImportError:
        sys.exit("ROS2 가 필요합니다: source /opt/ros/humble/setup.bash 후 다시 실행")
    rclpy.init()
    node = rclpy.create_node("fake_car")
    try:
        if plan == "A":
            run_plan_a(rclpy, node, String, cfg, args.delay, not args.no_answer)
        else:
            run_plan_b(rclpy, node, String, cfg)
    except KeyboardInterrupt:
        say("끝")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
