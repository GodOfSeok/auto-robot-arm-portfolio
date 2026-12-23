"""P 표지판 깊이로 주차 자리 정하기 (SignDepthGoal, depth_box_distance).

2026-11-16 실제 주행 기록(깊이 기록기 park_depth.jsonl)의 숫자를 그대로 넣어 다시 돌린다.
  (깊이 앞 거리 m, 첫 사진부터 바퀴 기록 이동 m)
"""
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'self_driving'))
from parking_approach import SignDepthGoal, depth_box_distance

# 09:58 주행 (주차 성공): P 1.58 m → 0.62 m, 옆 +0.26~0.31 m. 6번 사진 뒤 0.373 m 더 가서 옆걸음 시작
RUN_0958 = [(1.581, 0.00), (1.413, 0.15), (1.295, 0.31), (1.165, 0.47), (0.957, 0.64), (0.806, 0.83), (0.619, 0.99)]
STOP_0958 = 0.99 + 0.373
# 10:16 주행 (횡단보도를 한 번도 못 써서 주차 실패): P 1.52 m → 0.91 m, 옆 +0.41 m, 그 뒤 P 가 화면 밖
RUN_1016 = [(1.518, 0.00), (1.343, 0.16), (1.187, 0.34), (1.037, 0.50), (0.906, 0.65)]


def replay(run, start=0.4):
    """⑤ 시작에서 start m 갔을 때 첫 사진이라고 두고 차례로 넣는다"""
    g = SignDepthGoal(stop_dist=0.25)
    for forward, moved in run:
        g.seen(forward, start + moved)
    return g


def test_successful_run_reproduces_the_stop_point():
    g = replay(RUN_0958)
    # 09:58 실제로 옆걸음을 시작한 자리와 4 cm 안 (깊이 · odom 오차 포함)
    assert abs(g.goal - (0.4 + STOP_0958)) < 0.04


def test_failed_crosswalk_run_still_gets_a_parking_point():
    g = replay(RUN_1016)
    assert g.goal is not None
    # P 판 위치는 사진마다 10 cm 안으로 모임 → 마지막 사진(0.906 m) 뒤 약 0.66 m 더 가서 주차
    assert abs(g.remaining(0.4 + 0.65) - (0.906 - 0.25)) < 0.05


def test_needs_two_agreeing_measurements():
    g = SignDepthGoal()
    assert not g.seen(1.5, 0.4) and g.goal is None
    assert not g.seen(1.0, 0.4)            # 위치 1.9 → 1.4, 50 cm 차이 → 다시 셈
    assert g.goal is None
    assert g.seen(0.92, 0.5)               # 1.42 ≈ 1.40
    assert g.goal is not None


def test_out_of_range_or_missing_depth_is_ignored():
    g = SignDepthGoal(see_max=1.8)
    assert not g.seen(None, 0.4, valid=0.1)
    assert not g.seen(2.2, 0.4)            # 너무 멂 (11-16: 2.2 m 에서는 재진 10% 안팎)
    assert not g.seen(0.2, 0.4)            # 너무 가까움 (옆걸음 뒤 등)
    assert g.goal is None and g.remaining(1.0) is None


def test_depth_box_distance_uses_inner_half_and_ignores_zero():
    d = np.zeros((480, 640), np.uint16)
    d[200:300, 400:500] = 1200              # P 판
    d[200:210, 400:500] = 0                  # 위쪽 일부 측정 실패
    f, r, ratio = depth_box_distance(d, (400, 200, 500, 300), (640, 480), fx=576.5, cx=332.6)
    assert abs(f - 1.2) < 1e-6
    assert abs(r - (450 - 332.6) * 1.2 / 576.5) < 1e-3
    assert ratio == 1.0                      # 가운데 절반(225~275)에는 0 이 없음


def test_depth_box_distance_rejects_sparse_box():
    d = np.zeros((480, 640), np.uint16)
    d[240, 440] = 1500                       # 한 점만 재짐
    f, r, ratio = depth_box_distance(d, (400, 200, 500, 300), (640, 480), min_valid=0.5)
    assert f is None and r is None and ratio < 0.5


# 10:34 주행 (주차 성공, 사용자: "10cm 덜 가야 · 5cm 더 들어가야"): P 1.45 m → 0.83 m, 옆 +0.37~0.42 m
#   첫 P 깊이 사진부터 실제 옆걸음 시작까지 1.32 m 이동 (그때 카메라 ~ P 약 0.16 m)
RUN_1034 = [(1.454, 0.00, 0.371), (1.323, 0.16, 0.422), (1.159, 0.32, 0.407), (1.007, 0.49, 0.395), (0.828, 0.65, 0.380)]
STOP_1034 = 1.32


def test_new_default_stops_10cm_earlier_than_1034_run():
    g = SignDepthGoal(stop_dist=0.26)
    for forward, moved, right in RUN_1034:
        g.seen(forward, 0.4 + moved, right=right)
    want = 0.4 + STOP_1034 - 0.10
    assert abs(g.goal - want) < 0.03


def test_side_step_follows_p_side_distance():
    g = SignDepthGoal(stop_dist=0.26)
    for forward, moved, right in RUN_1034:
        g.seen(forward, 0.4 + moved, right=right)
    # 10:34 처럼 마지막으로 믿은 P 옆 0.38 m → 0.50 m (0.45 m 에서 5 cm 더)
    assert abs(g.side_distance(0.50, 0.38, 0.45) - 0.50) < 1e-9
    g.right = 0.29                       # 11:58 주행: P 옆 0.29 → 41cm 에서 '5cm 더' = 46cm
    assert abs(g.side_distance(0.50, 0.38, 0.45) - 0.46) < 0.005
    assert abs(g.side_distance(0.50, 0.38) - 0.41) < 1e-9   # gain 1.0 (예전) 이면 41cm
    g.right = 1.0                        # 이상한 값은 0.65 m 로 제한
    assert g.side_distance(0.50, 0.38, 0.45) == 0.65
    assert SignDepthGoal().side_distance(0.50, 0.38) is None   # P 옆을 모르면 기본 시간으로
