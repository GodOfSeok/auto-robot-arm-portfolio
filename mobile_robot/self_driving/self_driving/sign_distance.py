#!/usr/bin/env python3
# encoding: utf-8
"""[우리 팀] 표지판이 '가까이' 있을 때만 믿기 — 깊이 카메라로 표지판까지 거리 (2026-11-16)

왜: 11-16 02:08 주행(모서리도 0.4)에서 1구역 뒤 모서리를 빠르게 돌 때 코스 건너편 ④ 우회전 표지판을
  멀리서 잡았고(점수 0.48 · 0.30), 3초 기억(sign_memory) 안에 2구역 횡단보도에 닿아 거기를 ④ 로 착각해
  우회전함. 예전엔 모서리가 느려 기억이 먼저 지워져서 운 좋게 괜찮았음.
어떻게: 표지판 상자 안 깊이(parking_approach.depth_box_distance, #85 와 같은 방법)가 max_dist 안일 때만 기억.
  - 깊이 화면이 아예 없으면(깊이 카메라 꺼짐) 예전처럼 기억 → ④ 를 영영 못 보는 일은 없게
  - 거리를 못 재면(맞는 시각 깊이 없음 · 상자 안이 거의 안 재짐) 믿음 → **멀다고 확실히 재진 것만** 버림
    (11-16 02:34: 진짜 ④ 표지판이 깊이 0% 로 48번 '거리 못 잼 → 무시' 돼서 ④ 에서 우회전을 안 함.
     ④ 표지판은 화면 가장자리 · 얇은 판이라 깊이가 안 잡힘. 02:08 착각은 sign_max_turn 이 막음)
ROS 와 상관없는 계산이라 노트북에서 시험할 수 있음 (test/test_sign_distance.py).
"""
from self_driving.parking_approach import depth_box_distance


def sign_is_near(frames, t_photo, box, img_size, fx, cx, min_valid, max_dist, max_dt=0.3):
    """frames = [(받은 시각, 깊이 배열 mm)], t_photo = 사진 찍은 시각.
    → (믿을지, 로그에 붙일 글). max_dist <= 0 이면 거리 확인을 안 함(예전처럼 항상 믿음)"""
    if max_dist <= 0:
        return True, ''
    if not frames:
        return True, ' 깊이 화면 없음 → 거리 확인 없이'
    t_d, depth = min(frames, key=lambda f: abs(f[0] - t_photo))
    if abs(t_d - t_photo) > max_dt:
        return True, ' 맞는 시각 깊이 없음 → 거리 확인 없이'
    forward, _right, ratio = depth_box_distance(depth, box, img_size, fx, cx, min_valid)
    if forward is None:
        return True, f' 거리 못 잼(재진 {ratio:.0%}) → 거리 확인 없이'
    if forward > max_dist:
        return False, f'멀리 {forward:.2f}m > {max_dist:g}m'
    return True, f' {forward:.2f}m'


def turn_rate_at(yaw_hist, t, half=0.25):
    """yaw_hist = [(시각, yaw rad)] → t 앞뒤 half 초 동안 도는 빠르기 (°/초, 크기). 기록이 모자라면 None
    [우리 팀] 11-16 02:08: 모서리를 초당 약 70° 로 돌 때 찍힌 사진에서 직진 표지판을 우회전(0.48 · 0.30)으로
      잘못 읽음 → 빠르게 도는 동안 찍힌 사진은 표지판 판단에 안 씀"""
    pts = [(tt, yy) for tt, yy in yaw_hist if t - half <= tt <= t + half]
    if len(pts) < 2 or pts[-1][0] - pts[0][0] < half * 0.5:
        return None
    total = 0.0
    for (_, a), (_, b) in zip(pts, pts[1:]):
        d = b - a
        while d > 3.141592653589793:
            d -= 2 * 3.141592653589793
        while d < -3.141592653589793:
            d += 2 * 3.141592653589793
        total += d
    return abs(total) / (pts[-1][0] - pts[0][0]) * 57.29577951308232
