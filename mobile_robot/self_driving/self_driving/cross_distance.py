#!/usr/bin/env python3
# encoding: utf-8
"""[우리 팀] 횡단보도를 "실제 거리"로 멈추기 (2026-11-11)

예전: YOLO 상자 아래끝 y 가 280 이 되면 "정지선" → odom 으로 22cm 더 가서 정지
  → 280 에 해당하는 실제 거리가 매번 달라서(상자 크기 · 비스듬함 · 모서리 직후) 멀리서 서거나,
    횡단보도 위를 지날 때 남은 부분을 "다음 횡단보도" 로 착각해 같은 곳에서 두 번 정지

지금:
  1) 상자 아래끝 y → 카메라에서 횡단보도 앞쪽 끝까지 바닥 거리 D(y) = k / (y - y0)
     (카메라가 고정이라 y 마다 거리가 정해짐. k · y0 는 2026-11-11 주행 기록 3개, 14구간 131화면에서 맞춤, 오차 약 5cm)
  2) 그 사진을 찍은 순간(YOLO 처리 시간 lag 만큼 전)의 odom 위치에서 D - stop_dist 만큼 가면 정지
     → 어느 횡단보도든 같은 간격(stop_dist)에서 섬. 새 화면이 오면 더 가까운(정확한) 값으로 갱신
  3) 멈춘 뒤 lock_dist 를 갈 때까지 횡단보도를 무시 → 같은 횡단보도 · 같은 사거리에서 두 번 서지 않음
     (0.75m: 사거리 안 다음 횡단보도는 첫 정지에서 약 60cm 뒤라 무시, 다른 곳의 횡단보도는 90cm 이상이라 정지)
     상자가 화면 맨 아래(bottom_y)에 닿으면 앞쪽 끝이 안 보이는 것(지금 그 위를 지나는 중) → 거리 계산에 안 씀
ROS 와 상관없는 순수 계산. 위치는 odom (x, y) [m], 시각은 time.time() [s].
"""
import math
from collections import deque


class CrossDistance:
    def __init__(self, k=106.9, y0=145.0, lag=0.40, stop_dist=0.30, plan_max=1.0,
                 lock_dist=0.75, bottom_y=470, new_margin=0.30):
        self.k, self.y0, self.lag = k, y0, lag
        self.stop_dist = stop_dist      # 멈출 때 카메라 ~ 횡단보도 앞쪽 끝 거리(m)
        self.plan_max = plan_max        # 이 거리(m) 안으로 들어온 횡단보도부터 계획
        self.lock_dist = lock_dist      # 멈춘 뒤 이만큼(m) 갈 때까지 횡단보도 무시
        self.bottom_y = bottom_y
        self.new_margin = new_margin    # 무시 끝날 때: 무시 거리 + 이만큼 더 먼 횡단보도면 '다음 횡단보도' 로 봄
        self.hist = deque(maxlen=600)   # (시각, x, y) odom 기록
        self.reset()

    def reset(self):
        self.meas = None      # (거리 D, 사진 찍은 시각) — 아직 안 쓴 최신 측정
        self.target = None    # (사진 찍은 자리 (x, y), 그 자리에서 더 갈 거리, D)
        self.target_t = None  # 그 사진을 찍은 시각 (여기부터 달린 거리를 더함)
        self.lock = None      # 멈춘 자리 (x, y) → lock_dist 갈 때까지 무시

    def distance(self, y):
        """상자 아래끝 y → 바닥 거리(m). 화면 맨 아래에 닿았거나 너무 위(먼 곳)면 None"""
        if y >= self.bottom_y or y <= self.y0 + 10:
            return None
        return self.k / (y - self.y0)   # 예: y=280 → 106.9 / 135 = 0.79 m

    def add_pose(self, t, x, y):
        self.hist.append((t, x, y))

    def pose_at(self, t):
        """시각 t 의 위치 (odom 기록 사이를 이어서). 기록 밖이면 가장 가까운 끝"""
        h = self.hist
        if not h:
            return None
        if t <= h[0][0]:
            return h[0][1:]
        if t >= h[-1][0]:
            return h[-1][1:]
        for i in range(len(h) - 1, 0, -1):
            t1, x1, y1 = h[i - 1]
            t2, x2, y2 = h[i]
            if t1 <= t <= t2:
                r = (t - t1) / (t2 - t1) if t2 > t1 else 0.0
                return (x1 + (x2 - x1) * r, y1 + (y2 - y1) * r)
        return h[-1][1:]

    def measure(self, y, t_frame):
        """YOLO 화면 하나에서 고른 횡단보도의 아래끝 y. 거리를 돌려줌 (못 쓰면 None)"""
        d = self.distance(y)
        if d is not None:
            self.meas = (d, t_frame - self.lag)
        return d

    def step(self, pose, lead=0.0):
        """매 주행 프레임. pose=(x, y) 지금 위치
        lead = 이만큼(m) 일찍 정지 명령 (빠르게 달릴 때 밀리는 거리 보정, speed_guard.brake_lead)
        → 'locked' (멈춘 뒤 무시 중) / 'unlocked' (방금 무시 끝) / 'idle' / 'approach' / 'stop'"""
        x, y = pose
        if self.lock is not None:
            if math.hypot(x - self.lock[0], y - self.lock[1]) < self.lock_dist:
                return 'locked'
            # [우리 팀] 무시하는 동안 본 측정은 버림 (같은 사거리 횡단보도). 단, 그 횡단보도 앞쪽 끝이 무시 거리보다
            #   확실히(new_margin) 멀면 다음 횡단보도 → 남겨서 바로 계획 (2026-11-16 0.6 주행: ④ 를 74cm 에서 봤는데
            #   60ms 뒤 무시가 끝나며 버림 → 다음 사진(0.6초 뒤 = 36cm 더 감)에야 계획 → 정지 자리를 24cm 넘어 섬)
            keep = False
            if self.meas is not None:
                d, tc = self.meas
                p = self.pose_at(tc)
                if p is not None:
                    keep = math.hypot(p[0] - self.lock[0], p[1] - self.lock[1]) + d >= self.lock_dist + self.new_margin
            self.lock = None
            if not keep:
                self.meas = None
            return 'unlocked'
        if self.meas is not None:
            d, tc = self.meas
            self.meas = None
            if d <= self.plan_max:
                p = self.pose_at(tc)
                if p is not None:
                    self.target = (p, d - self.stop_dist, d)
                    self.target_t = tc
        if self.target is None:
            return 'idle'
        _, remain, _ = self.target
        if self.moved((x, y)) >= remain - max(0.0, lead):
            return 'stop'
        return 'approach'

    def moved(self, pose):
        """사진 찍은 순간부터 지금까지 실제로 달린 거리(m) = odom 기록을 따라 더한 길이
        [우리 팀] 2026-11-16: 예전엔 사진 찍은 자리 ~ 지금 자리의 '직선 거리'를 썼음
          → 모서리를 돌면서 다가가면(1 · 2구역은 모서리 바로 뒤 횡단보도) 실제로 달린 곡선보다 짧게 재서 늦게 섬 = 넘어 섬"""
        if self.target is None:
            return 0.0
        (cx, cy), _, _ = self.target
        t0 = getattr(self, 'target_t', None)
        h = [p for p in self.hist if t0 is not None and p[0] > t0]
        if not h:
            return math.hypot(pose[0] - cx, pose[1] - cy)
        total, px, py = 0.0, cx, cy
        for _, hx, hy in h:
            total += math.hypot(hx - px, hy - py)
            px, py = hx, hy
        return total + math.hypot(pose[0] - px, pose[1] - py)

    def remaining(self, pose):
        if self.target is None:
            return None
        _, remain, _ = self.target
        return remain - self.moved(pose)

    def stopped(self, pose):
        """멈췄음 → 여기서부터 lock_dist 무시"""
        self.target = None
        self.meas = None
        self.lock = tuple(pose[:2])
