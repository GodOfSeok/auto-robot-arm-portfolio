#!/usr/bin/env python3
# encoding: utf-8
"""[우리 팀] 모서리에서 노란선을 놓치면 제자리에서 돌며 찾기 (speed_guard.LostSearch, 2026-11-16)"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from self_driving.speed_guard import LostSearch  # noqa: E402


def test_turns_toward_last_seen_side_first():
    """마지막 노란선이 오른쪽(x > 130) 이면 오른쪽(-) 으로 먼저 돎"""
    s = LostSearch(rate=0.6, first_sec=1.5, setpoint=130)
    s.seen(200)
    assert s.step(10.0) == -0.6
    assert s.step(11.0) == -0.6


def test_then_other_side_then_gives_up():
    s = LostSearch(rate=0.6, first_sec=1.5, setpoint=130)
    s.seen(200)
    s.step(10.0)
    assert s.step(11.6) == 0.6       # 1.5초 뒤 반대쪽
    assert s.step(14.4) == 0.6       # 반대쪽은 2배(3초)까지
    assert s.step(14.6) is None      # 그래도 없으면 포기 → 정지


def test_left_side_turns_left():
    s = LostSearch(rate=0.6, first_sec=1.5, setpoint=130)
    s.seen(60)
    assert s.step(1.0) == 0.6


def test_seen_again_resets_search():
    s = LostSearch(rate=0.6, first_sec=1.5, setpoint=130)
    s.seen(200)
    s.step(1.0)
    s.seen(140)                      # 다시 보임 → 찾기 끝
    assert s.start is None
    assert s.step(5.0) == 0.6 * (1 if 140 <= 130 else -1)


def test_disabled_or_never_seen():
    assert LostSearch(enabled=False).step(1.0) is None
    assert LostSearch().step(1.0) is None
