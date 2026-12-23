"""[우리 팀] ④ 우회전 표지판을 "어디서 봤나"로 판단하기 (2026-11-16)

예전: 표지판을 본 뒤 3초(sign_memory) 안에 횡단보도에 멈추면 우회전
  → 0.4 에서 ④ 를 놓치기도 하고(02:54: 3.15초 전에 봐서 만료), 3구역에서 돌 뻔하기도 함
    (02:45 · 02:54: 3구역 정지 3.1~3.4초 전에 멀리 있는 ④ 표지판을 봄. 조금만 빨랐으면 3구역에서 돎)
  → 시간(또는 거리)으로 기억하면 3구역과 ④ 를 못 가름

11-16 주행 기록 12개 · 횡단보도 정지 41번을 세어 본 결과:
  - ④ 가 아닌 곳: 횡단보도 80cm 안 화면 · 정지 중에 우회전 표지판이 보인 적 0번 (보였다면 3초 넘게 전, 멀리서)
  - 진짜 ④: 거의 매번 횡단보도 45~69cm 앞 화면이나 정지 중에 보임 (0.51~0.97)

그래서:
  1) 횡단보도 바로 앞(같은 화면, near_dist 안)에서 본 것 → 확실 → 지금처럼 ④ 자리(38cm)에 서고 우회전
  2) 횡단보도에 멈춰 있는 동안 본 것(stop_min_score 이상) → 확실 → 정지가 끝날 때 우회전
  3) 멀리서 본 것 → "힌트" 만. 바로 돌지 않고, 멈춘 뒤 look_sec 만큼 더 서서 다시 봄 (02:54 처럼 정지 중 1장만 보고 놓치는 경우)
ROS 와 상관없는 순수 계산. 시각은 time.time() [s].
"""


class RightSign:
    def __init__(self, near_dist=0.8, memory=3.0, hint_sec=5.0, stop_min_score=0.5, look_sec=1.0):
        self.near_dist = near_dist            # 횡단보도가 이 거리(m) 안인 화면에서 본 표지판만 "가까이서 봄"
        self.memory = memory                  # 가까이서 본 뒤 이 초 안에 멈추면 ④
        self.hint_sec = hint_sec              # 멀리서 본 뒤 이 초 안에 멈추면 "더 서서 다시 보기"
        self.stop_min_score = stop_min_score  # 정지 중에는 이 점수 이상만 인정
        self.look_sec = look_sec              # 힌트만 있을 때 정지를 늘리는 시간(초). 0 = 안 늘림
        self.reset()

    def reset(self):
        self.near_t = None     # 횡단보도 바로 앞에서 마지막으로 본 시각
        self.hint_t = None     # 멀리서 마지막으로 본 시각
        self.at_stop = False   # 이번 정지 중에 봤나

    def seen(self, now, score, cross_d, stopped):
        """믿을 만한(번진 사진 아닌) 우회전 표지판 하나. cross_d = 같은 화면의 횡단보도 거리(m, 없으면 None)
        stopped = 지금 횡단보도에 멈춰 있나. 반환: 로그용 판단 글"""
        if stopped:
            if score < self.stop_min_score:
                return f'무시(정지 중 점수 {score:.2f} < {self.stop_min_score:g})'
            self.at_stop = True
            return '확인(정지 중 → 정지 끝나면 우회전)'
        if cross_d is not None and cross_d <= self.near_dist:
            self.near_t = now
            return f'기억(우회전: 횡단보도 {cross_d * 100:.0f}cm 앞)'
        self.hint_t = now
        where = f'횡단보도 {cross_d * 100:.0f}cm' if cross_d is not None else '횡단보도 없음'
        return f'힌트(멀리 — {where}, 바로 안 돎)'

    def wants(self, now):
        """지금 멈추면 ④ 로 설까 (횡단보도 바로 앞에서 봤나)"""
        return self.near_t is not None and now - self.near_t < self.memory

    def look_extra(self, now):
        """일반 정지를 할 때 더 서서 다시 볼 시간(초). 멀리서만 봤으면 look_sec, 아니면 0"""
        if self.hint_t is not None and now - self.hint_t < self.hint_sec:
            return self.look_sec
        return 0.0

    def stopped(self):
        """횡단보도에 멈춤 → 다가올 때 본 것은 지우고, 정지 중에 볼 준비"""
        self.near_t = None
        self.hint_t = None
        self.at_stop = False
