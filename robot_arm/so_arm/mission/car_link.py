"""차와 주고받기 (ROS2). 미션 코드(run.py)는 이 파일의 CarLink 만 쓰면 된다.

    link = CarLink()
    link.slow()            # 차가 접근 구역에 들어옴 → 천천히
    link.stop()            # 차가 정지 구역에 들어옴 → 멈춰 (차가 'stopped' 라고 답할 때까지 최대 2초 다시 보냄.
                           #   차가 /car/state 를 안 보내는 중이면 기다리지 않고 3번만 보냄)
    link.go() / link.fail()  # 공 넣기 성공 / 실패 → 출발해
    link.close()

약속은 config/car_link.json 에 있다 (docs/arm-car-interface.md 와 같아야 함).
  - 계획 A (기본): 팔 → 차 /arm/command  stop · slow · go · fail,  차 → 팔 /car/state  stopped · moving (선택)
  - 계획 B: 차 → 팔 /delivery/arrived,  팔 → 차 /delivery/result  done · fail
    → plan 만 "B" 로 바꾸면 된다. 계획 B 에서는 stop · slow 를 보내지 않는다 (차가 스스로 멈추므로)

ROS2(rclpy) 가 없는 컴퓨터(윈도우 노트북 등)나 use_ros=False 면 '가짜 모드': 보낼 신호를 화면에만 찍는다.
→ 노트북에서도 run.py 흐름을 그대로 시험할 수 있다.
"""
from __future__ import annotations

import json
import os
import time

from common import ROOT, say

CONFIG_FILE = ROOT / "config" / "car_link.json"
WORDS = ("stop", "slow", "go", "fail")          # 미션 코드가 쓰는 말. 실제로 보내는 글자는 설정의 words


def load_config(path=CONFIG_FILE) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


class CarLink:
    def __init__(self, config: dict | None = None, use_ros: bool = True, node_name: str = "arm_car_link"):
        self.cfg = config or load_config()
        self.plan = self.cfg["plan"]
        if self.plan not in ("A", "B"):
            raise ValueError(f"car_link.json 의 plan 은 A 또는 B 여야 합니다 (지금: {self.plan})")
        self.p = self.cfg[self.plan]
        self.car_state = None           # 계획 A: 차가 마지막으로 알려 준 상태 (stopped / moving)
        self.car_seen = False           # 계획 A: 차의 /car/state 를 한 번이라도 받았는지
        self.arrived_flag = False       # 계획 B: 차가 '③ 도착' 을 알렸는지
        self.sent: list[str] = []       # 보낸 글자 기록 (시험 · 로그용)
        self.rclpy = None
        self.node = None
        self._pub = None
        self._view_pub = None           # 차 web_ui 에 팔 카메라 화면 보여 주기 (선택)
        self._phase_pub = None          # 차 web_ui 에 팔이 지금 하는 단계 보여 주기 (선택)
        self._view_t = 0.0
        self._phase_last = None
        if use_ros:
            self._start_ros(node_name)
        if self.node is None:
            say("[차 연결] 가짜 모드: ROS2 없이 화면에만 찍습니다")

    # ── ROS2 연결 ─────────────────────────────────────────────────────────
    def _start_ros(self, node_name):
        try:
            import rclpy
            from std_msgs.msg import String
        except ImportError:
            say("[차 연결] rclpy 를 찾을 수 없음 (ROS2 환경을 불러왔나요? source /opt/ros/humble/setup.bash)")
            return
        self._check_domain()
        self.rclpy, self._String = rclpy, String
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(node_name)
        if self.plan == "A":
            self._pub = self.node.create_publisher(String, self.p["command_topic"], 10)
            self.node.create_subscription(String, self.p["state_topic"], self._on_state, 10)
            say(f"[차 연결] 계획 A: 보냄 {self.p['command_topic']} · 받음 {self.p['state_topic']}")
        else:
            self._pub = self.node.create_publisher(String, self.p["result_topic"], 10)
            self.node.create_subscription(String, self.p["arrived_topic"], self._on_arrived, 10)
            say(f"[차 연결] 계획 B: 받음 {self.p['arrived_topic']} · 보냄 {self.p['result_topic']}")
        self._start_view()

    def _start_view(self):
        """차 web_ui 화면용: 팔 카메라(그림 그린 것)와 지금 단계. 없어도 미션은 그대로 돈다"""
        v = self.cfg.get("view") or {}
        if not v:
            return
        try:
            from sensor_msgs.msg import CompressedImage
        except ImportError:
            return
        self._CompressedImage = CompressedImage
        self._view_pub = self.node.create_publisher(CompressedImage, v["image_topic"], 1)
        self._phase_pub = self.node.create_publisher(self._String, v["phase_topic"], 10)

    def _check_domain(self):
        """ROS_DOMAIN_ID 가 차와 다르면 서로 안 보인다. 가장 흔한 실수라 시작할 때 알려 준다"""
        want = str(self.cfg.get("domain_id", ""))
        have = os.environ.get("ROS_DOMAIN_ID", "0")
        if want and have.lstrip("0") != want.lstrip("0"):
            say(f"[차 연결] ⚠️ ROS_DOMAIN_ID={have} 인데 약속은 {want} 입니다 → 차와 신호가 안 보일 수 있음."
                f"  export ROS_DOMAIN_ID={want}")

    def _on_state(self, msg):
        self.car_state = msg.data
        self.car_seen = True

    def _car_can_answer(self) -> bool:
        """차가 /car/state 로 대답할 수 있는지. 한 번이라도 받았거나, 그 토픽을 보내는 쪽이 지금 있으면 True.
        차 팀이 /car/state 를 아직 안 만들었으면 False → 대답을 기다리지 않고 repeat 번만 보낸다"""
        if self.node is None or self.plan != "A":
            return False
        if self.car_seen:
            return True
        try:
            return self.node.count_publishers(self.p["state_topic"]) > 0
        except AttributeError:          # count_publishers 가 없는 (가짜) 노드
            return True

    def _on_arrived(self, msg):
        self.arrived_flag = True

    def spin(self, seconds: float = 0.0) -> None:
        """seconds 동안 차의 메시지를 받는다 (time.sleep 대신 이걸 쓰면 그동안에도 받음)"""
        end = time.time() + seconds
        while True:
            if self.node is not None:
                self.rclpy.spin_once(self.node, timeout_sec=0.02)
            elif seconds > 0:
                time.sleep(min(0.02, seconds))
            if time.time() >= end:
                return

    # ── 보내기 ─────────────────────────────────────────────────────────────
    def _publish(self, text: str) -> None:
        self.sent.append(text)
        if self._pub is not None:
            self._pub.publish(self._String(data=text))

    def send(self, word: str, expect: str | None = None) -> bool:
        """word(stop · slow · go · fail) 를 차에 보낸다. 최소 repeat 번,
        expect 가 있으면 차가 그 상태라고 답할 때까지 (최대 ack_timeout 초) 계속 보낸다.
        차가 답하면 True, 답이 없거나 계획 B 라 보내지 않으면 False"""
        if word not in WORDS:
            raise ValueError(f"모르는 신호: {word} ({' · '.join(WORDS)} 중 하나)")
        text = self.p["words"].get(word)
        if text is None:
            say(f"[차 연결] 계획 {self.plan} 에서는 '{word}' 를 보내지 않음")
            return False
        expect_text = self.p.get("car_states", {}).get(expect) if expect else None
        if expect_text and not self._car_can_answer():
            expect_text = None          # 차가 /car/state 를 안 보내는 중이면 대답을 기다리지 않는다 (매번 2초 늦어짐 방지)
        self.car_state = None
        end = time.time() + self.cfg["ack_timeout"]
        n, answered = 0, False
        while True:
            self._publish(text)
            n += 1
            self.spin(self.cfg["interval"])
            answered = answered or bool(expect_text and self.car_state == expect_text)
            if n < self.cfg["repeat"]:          # 차가 벌써 답했어도 약속대로 최소 repeat 번은 보낸다
                continue
            if answered:
                say(f"[차 연결] → {text}  (차: {expect_text}, {n}번)")
                return True
            if not expect_text or self.node is None or time.time() >= end:
                tail = "  (차 대답 없음)" if expect_text and self.node is not None else ""
                say(f"[차 연결] → {text}  ({n}번){tail}")
                return False

    def slow(self) -> bool:
        return self.send("slow")

    def stop(self) -> bool:
        return self.send("stop", expect="stopped")

    def go(self) -> bool:
        return self.send("go", expect="moving")

    def fail(self) -> bool:
        return self.send("fail", expect="moving")

    # ── 차 web_ui 에 보여 주기 (팔 카메라 · 단계) ────────────────────────────
    def view(self, frame) -> None:
        """그림 그린 카메라 화면을 차 web_ui 로. 너무 자주 보내지 않게 view.fps 장/초로 줄이고 작게 줄여 보낸다"""
        if self._view_pub is None or frame is None:
            return
        v = self.cfg["view"]
        now = time.time()
        if now - self._view_t < 1.0 / v.get("fps", 5):
            return
        self._view_t = now
        try:
            import cv2
            h, w = frame.shape[:2]
            width = v.get("width", 480)
            small = cv2.resize(frame, (width, int(h * width / w))) if w > width else frame
            ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 60])
            if ok:
                msg = self._CompressedImage()
                msg.format = "jpeg"
                msg.data = buf.tobytes()
                self._view_pub.publish(msg)
        except Exception:               # 화면 보내기가 실패해도 미션은 계속
            pass

    def phase(self, text: str) -> None:
        """지금 단계 (watch · read · pick · place · report · leave) 를 차 web_ui 로. 같은 단계는 한 번만"""
        if self._phase_pub is None or text == self._phase_last:
            return
        self._phase_last = text
        self._phase_pub.publish(self._String(data=text))

    # ── 계획 B: 차가 왔는지 ─────────────────────────────────────────────────
    def arrived(self) -> bool:
        """계획 B 에서 차가 '③ 도착' 을 알렸으면 True (한 번 읽으면 다시 False)"""
        self.spin(0.0)
        hit, self.arrived_flag = self.arrived_flag, False
        return hit

    def close(self) -> None:
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
            if self.rclpy.ok():
                self.rclpy.shutdown()
