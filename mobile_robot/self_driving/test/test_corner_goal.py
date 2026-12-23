#!/usr/bin/env python3
# encoding: utf-8
"""[우리 팀] 모서리 도중 노란선을 놓쳐도 다음 90° 방향까지 계속 돌기 (speed_guard.CornerGoal, 2026-11-16)"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from self_driving.speed_guard import CornerGoal  # noqa: E402

D = math.radians
BASE = D(-54.7)   # 08:26 출발 방향


def started(yaw_deg=-54.7):
    g = CornerGoal()
    g.update(0.0, True, D(yaw_deg), BASE, True)
    return g


def test_goal_is_next_90_to_the_right():
    g = started()
    assert abs(g.remaining(BASE) - 90.0) < 1e-6
    assert g.turning(D(-100.0))           # 45° 남음 → 계속 돎


def test_keeps_turning_when_line_lost_until_near_goal():
    g = started()
    g.update(0.5, False, D(-110.0), BASE, False)    # 노란선 놓침, 아직 34.7° 남음
    assert g.turning(D(-110.0))
    g.update(1.0, False, D(-140.0), BASE, False)    # 4.7° 남음 → 끝
    assert g.goal is None and not g.turning(D(-140.0))


def test_other_straights():
    g = started(-144.7)                                # 출발 - 90° 직선에서 시작
    assert abs(g.remaining(D(-144.7)) - 90.0) < 1e-6   # 목표 = 출발 - 180° (= 125.3°)


def test_timeout():
    g = started()
    g.update(3.5, False, D(-100.0), BASE, False)
    assert g.goal is None


def test_false_corner_that_barely_turned_is_dropped():
    g = started()
    g.update(0.3, False, D(-58.0), BASE, True)       # 노란선 보임 · 모서리 끝남 · 3° 만 돎
    assert g.goal is None


def test_corner_ended_early_keeps_goal():
    g = started()
    g.update(1.0, False, D(-128.0), BASE, True)      # 74° 만 돌고 모서리 끝남 → 16° 남음 → 목표 유지
    assert g.turning(D(-128.0))


def test_disabled_or_no_yaw():
    g = CornerGoal(enabled=False)
    g.update(0.0, True, 0.0, 0.0, True)
    assert g.goal is None
    g = CornerGoal()
    g.update(0.0, True, None, 0.0, True)
    assert g.goal is None
