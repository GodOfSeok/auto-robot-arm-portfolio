#!/usr/bin/env python3
# encoding: utf-8
"""[우리 팀] 출발 전 신호 확인 (2026-11-11)

출발 지점은 신호등 앞. 차는 항상 신호등이 보이게 놓는다. ▶ 실행하면 바로 달리지 않고 제자리에서:
  - 빨간·노란불 확정 → 초록불까지 대기
  - 초록불 확정     → 출발 (done)
  - 신호등이 안 보이면 → 출발하지 않고 기다림 ('신호등 안 보임 → 정지'). 보이면 이어서 진행
2026-11-11: 안 보일 때 제자리에서 좌우로 돌며 찾던 동작은 지움 (신호등이 보이게 놓기로 함)
ROS 와 상관없는 순수 판단만: step() 이 (회전 속도, 지금 행동 글) 을 돌려줌. 회전은 항상 0.
"""


class StartLight:
    def __init__(self, enabled=True, look_sec=1.5):
        self.look_sec = look_sec
        self.state = 'look' if enabled else 'done'
        self.t0 = None                    # 확인을 시작한 시각

    @property
    def done(self):
        return self.state == 'done'

    def step(self, now, yaw, seen, confirmed):
        """now: 초, yaw: 안 씀 (예전 찾기 동작 때 쓰던 자리)
        seen: 방금 YOLO 화면에서 본 신호 색 ('red'/'yellow'/'green'/None)
        confirmed: 연속 확인된 신호 색 (없으면 None)
        → (회전 rad/s = 0, 행동 글)"""
        if self.state == 'done':
            return 0.0, ''
        if self.t0 is None:
            self.t0 = now
        if confirmed == 'green':
            self.state = 'done'
            return 0.0, '초록불 → 출발'
        if confirmed in ('red', 'yellow'):
            self.state = 'wait'
        if self.state == 'wait':
            color = confirmed or seen
            return 0.0, '출발 전 노란불 → 초록불 대기' if color == 'yellow' else '출발 전 빨간불 → 초록불 대기'
        if seen:
            return 0.0, f'신호등 보임 ({seen}) → 색 확인 중'
        if now - self.t0 < self.look_sec:
            return 0.0, '출발 전 신호등 확인 중'
        return 0.0, '신호등 안 보임 → 정지 (신호등이 보이게 놓기)'
