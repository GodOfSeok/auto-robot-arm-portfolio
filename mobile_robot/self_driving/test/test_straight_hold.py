#!/usr/bin/env python3
# encoding: utf-8
"""[우리 팀] 직선에서 자이로 방향으로 곧게 (speed_guard.StraightHold, 2026-11-16)"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from self_driving.speed_guard import StraightHold  # noqa: E402

D = math.radians


def hold(**kw):
    h = StraightHold(**kw)
    h.set_base(D(-54.7))     # 07:49 출발 방향
    return h


def test_on_grid_and_centered_goes_straight():
    assert abs(hold().step(D(-54.7), 130, 130)) < 1e-9


def test_turns_back_to_grid_after_corner_overshoot():
    """모서리를 15° 더 돌고 끝남(-158° → 목표 -144.7°) → 왼쪽(+)으로 되돌림"""
    z = hold().step(D(-158.6), 130, 130)
    assert z > 0.2


def test_other_straights_use_90_degree_steps():
    h = hold()
    assert abs(h.step(D(-144.7), 130, 130)) < 1e-6      # 출발 - 90°
    assert abs(h.step(D(125.3), 130, 130)) < 1e-6       # 출발 - 180°
    assert abs(h.step(D(35.3), 130, 130)) < 1e-6        # 출발 - 270°


def test_not_used_in_middle_of_corner():
    assert hold().step(D(-100.0), 130, 130) is None     # 목표(-54.7 · -144.7)에서 45° → 모서리 도는 중


def test_lane_offset_is_small_and_limited():
    h = hold(lane_gain=0.0015, lane_limit=0.15, max_lane_px=0)
    z = h.step(D(-54.7), 200, 130)                        # 노란선이 오른쪽으로 70px
    assert -0.15 - 1e-9 <= z < 0
    assert abs(h.step(D(-54.7), 1000, 130) + 0.15) < 1e-9


def test_big_lane_offset_hands_back_to_pid():
    """노란선이 40px 넘게 밀리면(출발 방향이 실제 직선과 어긋남) 방향 고정을 쉼 → 노란선 PID"""
    h = hold(max_lane_px=40)
    assert h.step(D(-54.7), 175, 130) is None
    assert h.step(D(-54.7), 160, 130) is not None


def test_disabled_or_no_base():
    assert StraightHold(enabled=False).step(0.0, 130, 130) is None
    assert StraightHold().step(0.0, 130, 130) is None


def test_base_set_once():
    h = StraightHold()
    h.set_base(0.1)
    h.set_base(0.5)
    assert h.base == 0.1
    h.reset()
    assert h.base is None
