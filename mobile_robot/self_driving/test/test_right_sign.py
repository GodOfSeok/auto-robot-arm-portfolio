"""④ 우회전 표지판을 "어디서 봤나"로 판단 (right_sign.py) — 11-16 실제 주행 기록의 장면으로 시험"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from self_driving.right_sign import RightSign


def test_seen_right_in_front_of_crosswalk_means_turn():
    # 02:00 성공: ④ 횡단보도 58cm 화면에서 right 0.66 → 0.6초 뒤 정지
    r = RightSign()
    note = r.seen(100.0, 0.66, 0.58, stopped=False)
    assert '58cm' in note
    assert r.wants(100.6)


def test_far_sign_is_only_a_hint_not_a_turn():
    # 02:45 · 02:54 3구역: 횡단보도 없는 화면에서 right 0.78 → 3.1초 뒤 3구역 정지 → 돌면 안 됨
    r = RightSign()
    note = r.seen(100.0, 0.78, None, stopped=False)
    assert '힌트' in note
    assert not r.wants(103.1)
    assert not r.wants(100.5)          # 아무리 빨리 와도 멀리서 본 것만으로는 안 돎
    assert r.look_extra(103.1) == 1.0  # 대신 서서 한 번 더 봄


def test_far_crosswalk_frame_is_also_a_hint():
    r = RightSign(near_dist=0.8)
    assert '힌트' in r.seen(100.0, 0.91, 0.90, stopped=False)
    assert not r.wants(100.5)


def test_seen_while_stopped_counts():
    # 02:45 ④: 정지 중 right 0.53 · 0.77 (예전에는 '정지 준비 전' 으로 버림)
    r = RightSign()
    r.stopped()
    assert '확인' in r.seen(200.3, 0.53, 0.33, stopped=True)
    assert r.at_stop


def test_low_score_while_stopped_is_ignored():
    r = RightSign(stop_min_score=0.5)
    r.stopped()
    assert '무시' in r.seen(200.3, 0.30, None, stopped=True)
    assert not r.at_stop


def test_stop_clears_what_was_seen_on_the_way():
    r = RightSign()
    r.seen(100.0, 0.66, 0.58, stopped=False)
    r.seen(100.1, 0.70, None, stopped=False)
    r.stopped()
    assert not r.wants(100.2)
    assert r.look_extra(100.2) == 0.0
    assert not r.at_stop


def test_old_hint_does_not_extend_the_stop():
    r = RightSign(hint_sec=5.0)
    r.seen(100.0, 0.6, None, stopped=False)
    assert r.look_extra(104.9) == 1.0
    assert r.look_extra(105.1) == 0.0


def test_no_sign_no_turn_no_extra_wait():
    # 1 · 2구역처럼 우회전 표지판을 전혀 못 본 곳: 평소대로 1초만 서고 직진
    r = RightSign()
    assert not r.wants(10.0)
    assert r.look_extra(10.0) == 0.0
    assert not r.at_stop
