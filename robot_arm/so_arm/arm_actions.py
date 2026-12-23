"""(B 담당) 로봇팔 동작. 기본은 '느리고 안정적으로'.

자세 이름은 config/README.md 목록과 글자까지 똑같이 맞춘다.
단독 실행하면 빨간 공 한 번 집어서 넣기를 느린 속도로 재생한다 (테스트용).
    python3 arm_actions.py
"""

import logging
import os
import time

from soarm import Robot

log = logging.getLogger("so_arm")

PORT = os.environ.get("SOARM_PORT", "/dev/ttyACM0")

# ▼ 속도: 안정 우선. 안정되면 마지막 날 전에 조금씩 올린다
MOVE_SPEED = 100   # 빈 공간 이동
SLOW_SPEED = 50    # 집기·넣기 근처
PAUSE = 0.4        # 동작 사이 쉬는 시간(초)

# ▼ 그리퍼 (실습 05에서 찾은 값으로 바꾼다)
GRIP_OPEN = 60
GRIP_CLOSE = 5
LOAD_MIN = 100     # 이보다 부하가 작으면 헛잡은 것 (티칭하며 값 측정)


class Arm:
    def __init__(self, port=PORT, retries=10):
        self.bot = None
        for i in range(retries):            # 부팅 직후 USB가 늦게 잡힐 수 있다
            try:
                self.bot = Robot(port, speed=MOVE_SPEED)
                break
            except Exception as e:
                log.warning(f"[arm] 연결 실패 {i + 1}/{retries}: {e}")
                time.sleep(2)
        if self.bot is None:
            raise SystemExit("[arm] 로봇팔 연결 실패: 포트·전원·권한 확인")
        self.bot.torque(True)

    # ---------- 기본 동작 ----------
    def go(self, name, speed=MOVE_SPEED):
        self.bot.go_pose(name, speed=speed)
        self.bot.wait_until_settled(timeout=10)
        time.sleep(PAUSE)

    def grip(self, pct):
        self.bot.gripper(pct, speed=150)
        self.bot.wait_until_settled(timeout=6)
        time.sleep(PAUSE)

    def load(self):
        return abs(self.bot.driver.get_load(6))

    # ---------- 미션 동작 ----------
    def wait_pose(self):
        """대기 자세: 카메라가 도로를 내려다봄."""
        self.go("wait")

    def pick(self, color):
        """color 공을 집는다. 집었으면 True."""
        self.grip(GRIP_OPEN)
        self.go(f"above_{color}")
        self.go(f"pick_{color}", SLOW_SPEED)
        self.grip(GRIP_CLOSE)
        load = self.load()
        held = load >= LOAD_MIN
        self.go(f"above_{color}", SLOW_SPEED)
        log.info(f"[arm] pick {color}: {'성공' if held else '헛잡음'} (부하 {load}, 기준 {LOAD_MIN})")
        return held

    def place(self):
        """바구니에 공을 놓는다."""
        self.go("above_basket")
        self.go("place", SLOW_SPEED)
        self.grip(GRIP_OPEN)
        self.go("above_basket", SLOW_SPEED)

    def check_pose(self):
        """바구니 안을 내려다보는 자세 (넣었는지 확인용)."""
        self.go("check", SLOW_SPEED)

    # ---------- 끝내기 ----------
    def stop(self):
        self.bot.stop()

    def close(self, to_wait=True):
        """오류가 나도 대기 자세로 돌아간 뒤 포트를 닫는다 (토크는 켠 채)."""
        try:
            if to_wait:
                self.wait_pose()
        finally:
            self.bot.close()


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    arm = Arm()
    try:
        arm.wait_pose()
        if arm.pick("red"):
            arm.place()
        arm.check_pose()
        print("테스트 끝")
    except KeyboardInterrupt:
        arm.stop()
        print("멈춤")
    finally:
        arm.close()
