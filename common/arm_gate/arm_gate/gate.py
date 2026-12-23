"""차 ↔ 팔 관문 (계획 A). 차 Pi 의 컨테이너에서 자율주행과 같이 돈다.

    self_driving ──속도 명령──▶ /arm_gate/cmd_vel_in ──[관문]──▶ /controller/cmd_vel ──▶ 바퀴
                                                      ▲    │
                                팔: /arm/command ─────┘    └──▶ /car/state (stopped / moving) ──▶ 팔

- 평소(통과): 자율주행의 속도 명령을 그대로 바퀴에 보낸다
- slow : 속도를 slow_speed 이하로 줄여서 보낸다 (slow_timeout 초 안에 stop 이 없으면 다시 통과)
- stop : 자율주행 명령을 무시하고 0(정지)을 계속 보낸다
- go / fail : 다시 통과
- 안전장치: stop 후 safety_sec 초 안에 go / fail 이 없으면 그냥 통과

약속(토픽 · 글자)은 robot_arm/so_arm/config/car_link.json, docs/arm-car-interface.md 와 같아야 한다.
"""
from __future__ import annotations

PASS, SLOW, HOLD = "pass", "slow", "hold"
MODE_NAME = {PASS: "통과", SLOW: "감속", HOLD: "정지"}


class GateLogic:
    """관문의 판단만 (ROS2 없이 시험할 수 있게 따로 둔다). 시간은 밖에서 넣어 준다 (now, 초)"""

    def __init__(self, words=None, slow_speed=0.1, safety_sec=60.0, slow_timeout=15.0, settle_sec=0.3):
        words = words or {"stop": "stop", "slow": "slow", "go": "go", "fail": "fail"}
        self.word_of = {v: k for k, v in words.items()}      # 받은 글자 → stop · slow · go · fail
        self.slow_speed = slow_speed
        self.safety_sec = safety_sec
        self.slow_timeout = slow_timeout
        self.settle_sec = settle_sec                         # 정지 명령 후 실제로 멈출 때까지 (이 뒤에 'stopped')
        self.mode = PASS
        self.since = 0.0                                     # 지금 모드가 시작된 시각

    # ── 팔의 신호 ─────────────────────────────────────────────────────────
    def on_command(self, text: str, now: float) -> str | None:
        """팔의 글자 하나 → 모드 바꾸기. 모드가 바뀌면 기록할 한 줄 (같은 신호 반복이면 None)"""
        word = self.word_of.get(text)
        if word is None:
            return f"모르는 신호 '{text}' (무시)"
        new = {"stop": HOLD, "slow": SLOW, "go": PASS, "fail": PASS}[word]
        if new == self.mode:
            return None                                       # 같은 신호 여러 번 → 처음 시각 유지
        if new == SLOW and self.mode == HOLD:
            return None                                       # 이미 멈췄는데 늦게 온 slow 는 무시
        if word in ("go", "fail") and self.mode == PASS:
            return None
        old = self.mode
        self.mode, self.since = new, now
        return f"{word} → {MODE_NAME[old]} → {MODE_NAME[new]}"

    # ── 시간이 지나서 바뀌는 것 ───────────────────────────────────────────
    def tick(self, now: float) -> str | None:
        if self.mode == HOLD and now - self.since > self.safety_sec:
            self.mode, self.since = PASS, now
            return f"stop 후 {self.safety_sec:.0f}초 동안 go / fail 없음 → 안전장치로 통과"
        if self.mode == SLOW and now - self.since > self.slow_timeout:
            self.mode, self.since = PASS, now
            return f"slow 후 {self.slow_timeout:.0f}초 동안 stop 없음 → 다시 통과"
        return None

    # ── 속도 명령 ─────────────────────────────────────────────────────────
    def filter(self, lin_x: float, lin_y: float, ang_z: float) -> tuple[float, float, float] | None:
        """자율주행의 속도 명령 → 바퀴로 보낼 명령. None = 보내지 않음 (정지 중엔 관문이 따로 0을 보냄)"""
        if self.mode == HOLD:
            return None
        if self.mode == SLOW:
            fastest = max(abs(lin_x), abs(lin_y))
            if fastest > self.slow_speed:
                k = self.slow_speed / fastest                 # 앞뒤 · 옆 · 회전을 같은 비율로 → 가는 길 모양은 그대로
                return lin_x * k, lin_y * k, ang_z * k
        return lin_x, lin_y, ang_z

    def holding(self) -> bool:
        return self.mode == HOLD

    def car_state(self, now: float) -> str:
        """팔에게 알려 줄 상태. 정지 명령 후 settle_sec 가 지나야 'stopped' (실제로 멈춘 뒤)"""
        if self.mode == HOLD and now - self.since >= self.settle_sec:
            return "stopped"
        return "moving"

    def status(self, now: float) -> dict:
        """차 조종판(web_ui) 에 보여 줄 관문 상태 (보여 주기만). 남은 초는 안전장치 · 감속이 끝날 때까지"""
        left = None
        if self.mode == HOLD:
            left = self.safety_sec - (now - self.since)
        elif self.mode == SLOW:
            left = self.slow_timeout - (now - self.since)
        return {"mode": self.mode, "for": round(now - self.since, 1) if self.mode != PASS else None,
                "left": round(max(0.0, left), 1) if left is not None else None,
                "car_state": self.car_state(now), "slow_speed": self.slow_speed}


def status_json(logic: GateLogic, now: float, last_in=None, last_out=None) -> str:
    """/arm_gate/status 로 보낼 글자 (JSON). last_in · last_out = (x, y, z, 받은 시각) 또는 None.
    1초 넘게 안 온 속도는 None (자율주행이 꺼졌거나 바퀴로 안 보내는 중)"""
    import json

    def speed(v):
        if v is None or now - v[3] > 1.0:
            return None
        return [round(v[0], 3), round(v[1], 3), round(v[2], 3)]

    return json.dumps({**logic.status(now), "in": speed(last_in), "out": speed(last_out)})


def safe_publish(rclpy, pub, msg) -> bool:
    """끝낼 때 마지막 메시지 보내기. Ctrl+C 를 누르면 ROS2 가 통신을 먼저 닫아서
    그냥 publish 하면 'publisher's context is invalid' 오류가 난다 → 열려 있을 때만, 실패해도 조용히.
    보냈으면 True"""
    try:
        if rclpy.ok():
            pub.publish(msg)
            return True
    except Exception:
        pass
    return False


def init_keep_context(rclpy) -> bool:
    """ROS2 시작. Ctrl+C 를 눌러도 ROS2 가 통신을 '먼저' 닫지 않게 한다 → 끝날 때 바퀴에 정지(0)를 보낼 수 있음.
    (기본값이면 Ctrl+C 순간 통신이 닫혀서 마지막 정지를 못 보냄 → 바퀴가 마지막 속도를 유지할 수 있음)
    지원하는 rclpy(Humble 이상)면 True, 아니면 예전처럼 시작하고 False"""
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        return True
    except (ImportError, TypeError):
        rclpy.init()
        return False


# ── ROS2 노드 ──────────────────────────────────────────────────────────────
def main():
    import time

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from std_msgs.msg import String

    class ArmGate(Node):
        def __init__(self):
            super().__init__("arm_gate")
            p = {
                "in_topic": "/arm_gate/cmd_vel_in",
                "out_topic": "/controller/cmd_vel",
                "command_topic": "/arm/command",
                "state_topic": "/car/state",
                "status_topic": "/arm_gate/status",          # 조종판(web_ui) 용 관문 상태 (JSON, 보여 주기만)
                "slow_speed": 0.1,
                "safety_sec": 60.0,
                "slow_timeout": 15.0,
                "settle_sec": 0.3,
            }
            for k, v in p.items():
                self.declare_parameter(k, v)
            g = {k: self.get_parameter(k).value for k in p}
            self.logic = GateLogic(slow_speed=g["slow_speed"], safety_sec=g["safety_sec"],
                                   slow_timeout=g["slow_timeout"], settle_sec=g["settle_sec"])
            self.out = self.create_publisher(Twist, g["out_topic"], 1)
            self.state_pub = self.create_publisher(String, g["state_topic"], 10)
            self.status_pub = self.create_publisher(String, g["status_topic"], 10)
            self.last_in = self.last_out = None             # (x, y, z, 시각): 자율주행 → 관문, 관문 → 바퀴
            self.create_subscription(Twist, g["in_topic"], self.on_twist, 1)
            self.create_subscription(String, g["command_topic"], self.on_command, 10)
            self.create_timer(0.05, self.on_timer)          # 20 Hz: 정지 중 0 보내기 · 시간 판단
            self.create_timer(0.2, self.on_state_timer)     # 5 Hz: 팔에게 상태 알리기
            self.get_logger().info(f"관문 시작: {g['in_topic']} → {g['out_topic']}, 팔 신호 {g['command_topic']}")

        def log(self, line):
            if line:
                self.get_logger().info(f"[관문] {line}")

        def send(self, t):
            """바퀴로 보내고, 조종판에 보여 줄 마지막 값으로 기억"""
            self.out.publish(t)
            self.last_out = (t.linear.x, t.linear.y, t.angular.z, time.time())

        def on_command(self, msg):
            self.log(self.logic.on_command(msg.data, time.time()))
            if self.logic.holding():
                self.send(Twist())                          # 정지는 바로

        def on_twist(self, msg):
            self.last_in = (msg.linear.x, msg.linear.y, msg.angular.z, time.time())
            r = self.logic.filter(msg.linear.x, msg.linear.y, msg.angular.z)
            if r is None:
                return
            t = Twist()
            t.linear.x, t.linear.y, t.angular.z = r
            self.send(t)

        def on_timer(self):
            self.log(self.logic.tick(time.time()))
            if self.logic.holding():
                self.send(Twist())

        def on_state_timer(self):
            now = time.time()
            self.state_pub.publish(String(data=self.logic.car_state(now)))
            self.status_pub.publish(String(data=status_json(self.logic, now, self.last_in, self.last_out)))

    init_keep_context(rclpy)
    node = ArmGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        safe_publish(rclpy, node.out, Twist())             # 끝날 때 멈춤 (통신이 아직 열려 있으면)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
