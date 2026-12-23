"""차 불빛: 확장 보드(MCU) 의 RGB 불빛 2개(RGB1 · RGB2)에 색 보내기.

차의 확장 보드는 `ros_robot_controller` 노드가 맡고 있고, 이 노드는
  /ros_robot_controller/set_rgb   (ros_robot_controller_msgs/msg/RGBStates)
를 받으면 보드 불빛 색을 바꾼다. 불빛마다 번호(index 1 = RGB1, 2 = RGB2) 와 빨강·초록·파랑 0~255.
  예: {states: [{index: 1, red: 0, green: 255, blue: 0}, {index: 2, red: 0, green: 255, blue: 0}]}
차에서 확인함 (2026-11-11): 1 = 왼쪽, 2 = 오른쪽.

⚠ 보드로 너무 자주 보내지 않기 (2026-11-11)
  보드 SDK 의 buf_write 는 동시에 보내는 걸 막는 장치(lock)가 없어서, 바퀴 명령과 겹치면
  보드가 Pi 명령을 아예 안 듣는 상태가 됨 (바퀴 · 부저 · 불빛 모두). 되살리려면 보드 전원을 껐다 켜야 함.
  같은 색을 0.2초마다 다시 보내게 했을 때 두 번 이렇게 됨.
  → 색이 '바뀔 때만' 보내고, 보낸 뒤 MIN_GAP 초 안에는 다시 안 보냄.
"""
import time

TOPIC = '/ros_robot_controller/set_rgb'
LEFT_INDEX = 1
RIGHT_INDEX = 2
MIN_GAP = 0.35   # 보드로 보내는 최소 간격(초). 깜빡임(0.4초)보다 조금 짧게 → 깜빡임은 그대로, 더 자주는 절대 안 보냄


def to_255(rgb):
    """(0~1, 0~1, 0~1) → (0~255, 0~255, 0~255)"""
    return tuple(int(round(min(1.0, max(0.0, v)) * 255)) for v in rgb)


class CarLight:
    """ROS 노드 하나를 받아 차 불빛으로 보내는 일만 함.
    색이 바뀔 때만 보내고, MIN_GAP 초 안에 또 바뀌면 그 간격이 지난 뒤에 보냄 (보드에 부담 최소)."""

    def __init__(self, node, left_index=LEFT_INDEX, right_index=RIGHT_INDEX, dry_run=False,
                 clock=time.monotonic):
        self.node = node
        self.left_index = left_index
        self.right_index = right_index
        self.clock = clock
        self.last = None       # 마지막으로 '보드로 보낸' 색
        self.sent_at = None    # 마지막으로 보낸 시각
        self.sent_count = 0    # 지금까지 보낸 횟수 (확인용)
        self.pub = None
        self.error = None
        if dry_run:
            self.error = '연습 모드 (--dry-run)'
            return
        try:
            from ros_robot_controller_msgs.msg import RGBState, RGBStates
            self.RGBState, self.RGBStates = RGBState, RGBStates
            self.pub = node.create_publisher(RGBStates, TOPIC, 10)
        except Exception as e:   # 메시지 패키지가 없거나 모양이 다름
            self.error = f'{type(e).__name__}: {e}'

    @property
    def real(self):
        return self.pub is not None

    def set(self, left, right, force=False):
        """left · right = (빨강, 초록, 파랑) 각 0~1. 보냈으면 True

        - 색이 같으면 안 보냄
        - 색이 바뀌어도, 직전에 보낸 지 MIN_GAP 초가 안 됐으면 이번엔 안 보냄
          (self.last 를 안 바꾸므로, 다음 호출 때 간격이 지났으면 그때 보냄)
        - force=True 는 끝낼 때 끄기용 (간격 무시)
        """
        colors = (to_255(left), to_255(right))
        now = self.clock()
        if colors == self.last and not force:
            return False
        if not force and self.sent_at is not None and now - self.sent_at < MIN_GAP:
            return False
        self.last, self.sent_at = colors, now
        self.sent_count += 1
        if not self.real:
            return True
        msg = self.RGBStates()
        for index, (r, g, b) in ((self.left_index, colors[0]), (self.right_index, colors[1])):
            s = self.RGBState()
            s.index, s.red, s.green, s.blue = index, r, g, b
            msg.states.append(s)
        self.pub.publish(msg)
        return True

    def off(self):
        self.set((0, 0, 0), (0, 0, 0), force=True)
