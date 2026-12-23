"""(A+B) 로봇팔 상태 머신 + 차와 ROS2 통신.

A0 대기 → A1 차 감지(정지 구역) → A2 stop 전송 → A3 색 읽기
→ A4 집기 → A5 넣기 → A6 확인 → A7 go/fail 전송 → 차가 떠날 때까지 기다림 → A0

실행 (팔 Pi, ROS2 환경):
    python3 arm_node.py
기록은 화면과 logs/arm_날짜.log 파일에 함께 남는다.
"""

import logging
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from arm_actions import Arm
from vision import Vision

HERE = os.path.dirname(os.path.abspath(__file__))
log = logging.getLogger("so_arm")

# ▼ 차와의 약속 (docs/arm-car-interface.md 와 같아야 함)
CMD_TOPIC = "/arm/command"      # 팔 → 차: stop / go / fail
STATE_TOPIC = "/car/state"      # 차 → 팔 (선택): moving / stopped

# ▼ 시간·횟수
MAX_TRIES = 3          # 공 넣기 시도 횟수 (규정: 3차까지)
STOP_SETTLE = 1.5      # stop 보낸 뒤 차가 완전히 멈출 때까지 기다리는 시간(초)
COLOR_TIMEOUT = 10.0   # 색 읽기 제한 시간(초)
CHECK_TIMEOUT = 5.0    # 공 확인 제한 시간(초)
LEAVE_TIMEOUT = 20.0   # 차가 떠나기를 기다리는 최대 시간(초)
SEND_REPEAT = 3        # 신호를 최소 몇 번 보낼지 (한 번은 빠질 수 있으니)
SEND_INTERVAL = 0.2    # 신호 사이 간격(초)
ACK_TIMEOUT = 2.0      # 차의 대답(/car/state)을 기다리는 최대 시간(초)
MAX_NO_FRAME = 50      # 카메라 사진을 연속 몇 번 못 읽으면 오류로 볼지
MAX_ERRORS = 5         # 오류가 연속 몇 번 나면 프로그램을 끝낼지


class ArmNode(Node):
    def __init__(self):
        super().__init__("arm_node")
        # 팔을 가장 먼저 연결해서 전원 켜자마자 대기 자세로 간다 (안 가면 -5)
        self.arm = Arm()
        self.arm.wait_pose()
        self.vision = Vision()
        self.pub = self.create_publisher(String, CMD_TOPIC, 10)
        self.create_subscription(String, STATE_TOPIC, self._on_car_state, 10)
        self.car_state = None
        self.car_held = False   # stop을 보냈고 아직 go/fail을 안 보낸 상태
        self._no_frame = 0

    # ---------- 통신 ----------
    def _on_car_state(self, msg):
        self.car_state = msg.data

    def wait(self, seconds):
        """기다리는 동안에도 차의 메시지를 계속 받는다 (time.sleep 대신)."""
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send(self, text, expect=None):
        """차에 text를 보낸다. 최소 SEND_REPEAT번 보내고, expect가 있으면
        차가 그 상태라고 답할 때까지(최대 ACK_TIMEOUT초) 계속 보낸다.
        차가 /car/state를 안 보내도 동작한다 (그때는 대답 없이 끝남)."""
        self.car_state = None
        end = time.time() + ACK_TIMEOUT
        sent = 0
        while True:
            self.pub.publish(String(data=text))
            sent += 1
            self.wait(SEND_INTERVAL)
            if expect and self.car_state == expect:
                log.info(f"→ 차: {text} (차 대답: {self.car_state}, {sent}번 보냄)")
                return True
            if sent >= SEND_REPEAT and (expect is None or time.time() > end):
                note = " (차 대답 없음)" if expect else ""
                log.info(f"→ 차: {text} ({sent}번 보냄){note}")
                return False

    def finish(self, text):
        """A7: 팔을 대기 자세로 올린 뒤 차에 go/fail. 팔이 바구니 위에 있는 채로
        차가 출발하면 부딪칠 수 있어서 순서가 중요하다."""
        self.arm.wait_pose()
        self.send(text, expect="moving")
        self.car_held = False

    # ---------- 카메라 ----------
    def frame(self):
        rclpy.spin_once(self, timeout_sec=0.0)   # 차 상태 메시지 받기
        f = self.vision.read()
        if f is None:
            self._no_frame += 1
            if self._no_frame >= MAX_NO_FRAME:
                self._no_frame = 0
                raise RuntimeError("카메라 사진을 계속 못 읽음 (USB 확인)")
        else:
            self._no_frame = 0
        return f

    def look_until(self, check, timeout=None):
        """사진마다 check(frame)를 불러 True면 True. timeout이 지나면 False."""
        end = None if timeout is None else time.time() + timeout
        while rclpy.ok() and (end is None or time.time() < end):
            f = self.frame()
            if f is not None and check(f):
                return True
        return False

    # ---------- 단계 ----------
    def wait_for_car(self):
        """A0~A1: 대기 자세에서 차가 정지 구역에 (여러 장 연속) 들어올 때까지."""
        self.vision.flush()
        self.vision.reset()
        log.info("차 기다리는 중")
        self.look_until(self.vision.car_arrived)

    def read_color(self):
        """A3: 바구니 포스트잇 색. 시간 안에 못 읽으면 None."""
        self.vision.flush()
        self.vision.reset()
        result = {}

        def got_color(f):
            result["color"] = self.vision.stable_marker_color(f)
            return result["color"] is not None

        if self.look_until(got_color, COLOR_TIMEOUT):
            return result["color"]
        return None

    def ball_confirmed(self, color, timeout=CHECK_TIMEOUT):
        """A6: check 자세에서 바구니 안에 공이 보이는지."""
        self.arm.check_pose()
        self.vision.flush()          # 팔이 움직이기 전 사진을 버린다
        self.vision.reset()
        return self.look_until(lambda f: self.vision.ball_in_basket(f, color), timeout)

    def wait_for_car_leave(self):
        """차가 정지 구역을 떠날 때까지. 안 그러면 같은 차에 또 반응한다."""
        self.vision.flush()
        self.vision.reset()
        if self.look_until(self.vision.car_left, LEAVE_TIMEOUT):
            log.info("차가 떠남")
        else:
            log.warning(f"{LEAVE_TIMEOUT:.0f}초 안에 차가 안 떠남 → 그냥 다시 대기")

    def run_once(self):
        self.wait_for_car()
        log.info("차 도착")
        self.car_held = True
        self.send("stop", expect="stopped")    # A2
        self.wait(STOP_SETTLE)

        color = self.read_color()              # A3
        if color is None:
            log.warning("색을 못 읽음 → fail")
            self.finish("fail")
            self.wait_for_car_leave()
            return
        log.info(f"포스트잇 색: {color}")

        for i in range(1, MAX_TRIES + 1):      # A4~A6
            log.info(f"{i}차 시도: {color}")
            if not self.arm.pick(color):
                continue
            self.arm.place()
            if self.ball_confirmed(color):
                log.info(f"{i}차 시도 성공")
                self.finish("go")              # A7 성공
                self.wait_for_car_leave()
                return
            # 공이 들어갔는데 못 본 것일 수 있다. 다시 넣으면 공이 두 개가 되니
            # 바구니에 다시 다가가서 한 번 더 본다.
            log.warning("공이 안 보임 → 다시 다가가서 한 번 더 확인")
            self.arm.go("above_basket")
            if self.ball_confirmed(color, timeout=CHECK_TIMEOUT * 1.5):
                log.info(f"{i}차 시도 성공 (두 번째 확인)")
                self.finish("go")
                self.wait_for_car_leave()
                return

        log.error(f"{MAX_TRIES}번 실패 → fail")
        self.finish("fail")                    # A7 3번 실패
        self.wait_for_car_leave()

    def recover(self):
        """run_once 중 오류: 팔을 대기 자세로 올리고, 차를 붙잡고 있었다면 fail로 보내 준다.
        (안 보내면 차는 안전장치 시간 60초를 그냥 기다린다)"""
        try:
            self.arm.wait_pose()
        except Exception:
            log.exception("대기 자세 복귀 실패")
        if self.car_held:
            self.send("fail")
            self.car_held = False


def setup_logging():
    os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
    path = os.path.join(HERE, "logs", time.strftime("arm_%Y%m%d.log"))
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
        handlers=[logging.StreamHandler(), logging.FileHandler(path, encoding="utf-8")],
    )


def main():
    setup_logging()
    rclpy.init()
    node = None
    try:
        node = ArmNode()
        errors = 0
        while rclpy.ok():
            try:
                node.run_once()
                errors = 0
            except Exception:
                errors += 1
                log.exception(f"오류 ({errors}/{MAX_ERRORS}) → 복구 후 다시 대기")
                node.recover()
                if errors >= MAX_ERRORS:
                    log.critical("오류가 계속됨 → 프로그램 끝냄")
                    break
                node.wait(2.0)
    except KeyboardInterrupt:
        log.info("Ctrl+C로 멈춤")
        if node:
            node.arm.stop()
    finally:
        if node:
            if node.car_held:
                try:
                    node.send("fail")
                except Exception:
                    log.exception("끝내면서 fail 보내기 실패")
            node.arm.close()      # 대기 자세 복귀 → 포트 닫기 (토크는 켠 채)
            node.vision.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
