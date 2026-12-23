"""④ 우회전 표지판 착각 막기 (2026-11-16 02:08 주행): 가까울 때만 · 빠르게 돌 때 찍힌 사진은 안 믿기"""
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from self_driving.sign_distance import sign_is_near, turn_rate_at

SIZE = (640, 480)
BOX = (300, 200, 340, 240)          # 표지판 상자 (가운데 근처)


def depth_with(mm):
    d = np.zeros((480, 640), np.uint16)
    d[200:240, 300:340] = mm
    return d


def test_near_sign_is_trusted_and_far_sign_is_ignored():
    near, why = sign_is_near([(10.0, depth_with(900))], 10.0, BOX, SIZE, 576.5, 332.6, 0.5, 1.5)
    assert near and '0.90m' in why
    far, why = sign_is_near([(10.0, depth_with(2300))], 10.0, BOX, SIZE, 576.5, 332.6, 0.5, 1.5)
    assert not far and '멀리 2.30m' in why


def test_unmeasured_or_stale_depth_is_trusted():
    """11-16 02:34: 진짜 ④ 표지판이 깊이 0% → 무시돼서 우회전 안 함 → 못 재면 믿음 (멀다고 재진 것만 버림)"""
    ok, why = sign_is_near([(10.0, depth_with(0))], 10.0, BOX, SIZE, 576.5, 332.6, 0.5, 1.5)
    assert ok and '거리 못 잼' in why
    ok, why = sign_is_near([(9.0, depth_with(900))], 10.0, BOX, SIZE, 576.5, 332.6, 0.5, 1.5)
    assert ok and '맞는 시각' in why


def test_without_depth_camera_or_when_off_behaves_like_before():
    assert sign_is_near([], 10.0, BOX, SIZE, 576.5, 332.6, 0.5, 1.5)[0]          # 깊이 카메라 없음
    assert sign_is_near([(10.0, depth_with(5000))], 10.0, BOX, SIZE, 576.5, 332.6, 0.5, 0)[0]  # 끔


def test_turn_rate_from_yaw_history():
    hist = [(t / 50.0, math.radians(70) * t / 50.0) for t in range(100)]   # 초당 70° 로 도는 중 (모서리)
    assert abs(turn_rate_at(hist, 1.0) - 70) < 1
    straight = [(t / 50.0, 0.01 * math.sin(t)) for t in range(100)]       # 거의 직진
    assert turn_rate_at(straight, 1.0) < 5
    assert turn_rate_at([(0.0, 0.0)], 1.0) is None                          # 기록 모자람


def test_turn_rate_handles_angle_wrap():
    hist = [(t / 50.0, ((math.radians(170) + math.radians(60) * t / 50.0 + math.pi) % (2 * math.pi)) - math.pi)
            for t in range(100)]                                            # +180° 를 넘어가며 돎
    assert abs(turn_rate_at(hist, 1.0) - 60) < 1
