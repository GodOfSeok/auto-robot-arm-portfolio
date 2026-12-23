# [우리 팀] 빠를 때 횡단보도 · 모서리 감속 계산 시험 (speed_guard.py, cross_distance.py 의 lead)
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from self_driving.cross_distance import CrossDistance
from self_driving.speed_guard import CornerSlow, RecentSpeed, brake_lead, cross_speed_cap


def test_cross_cap_only_near_stop():
    assert cross_speed_cap(None, 0.25, 0.25) is None        # 정지 계획 없음 → 그대로
    assert cross_speed_cap(0.40, 0.25, 0.25) is None        # 아직 멀다
    assert cross_speed_cap(0.10, 0.25, 0.25) == 0.25        # 정지 자리 10cm 앞 → 0.25
    assert cross_speed_cap(0.10, 0.0, 0.25) is None         # 0 = 끔


def test_brake_lead_only_when_faster():
    assert brake_lead(0.25, 0.25, 0.4) == 0.0
    assert brake_lead(0.20, 0.25, 0.4) == 0.0
    assert abs(brake_lead(0.40, 0.25, 0.4) - 0.06) < 1e-9  # 0.4 로 달리면 6cm 일찍


def test_cross_distance_lead_stops_earlier():
    cd = CrossDistance(lag=0.0, stop_dist=0.30)
    cd.add_pose(0.0, 0.0, 0.0)
    cd.measure(cd.y0 + cd.k / 0.50, 0.0)        # 50cm 앞 횡단보도 → 20cm 가서 정지
    assert cd.step((0.0, 0.0)) == 'approach'
    assert cd.step((0.15, 0.0)) == 'approach'      # 15cm: 보정 없으면 아직
    assert cd.step((0.15, 0.0), lead=0.06) == 'stop'  # 6cm 일찍 서면 정지


def test_corner_slow_after_turn_and_before():
    cs = CornerSlow(far_threshold=170, exit_sec=0.6)
    assert cs.update(0.0, False, 120) is None       # 직선
    assert cs.update(0.1, False, 200) == '앞'       # 먼 띠가 꺾임 → 미리 감속
    assert cs.update(0.2, True, 200) is None        # 꺾는 중은 원래 corner_speed
    assert cs.update(1.0, False, 120) == '뒤'       # 꺾기 끝 → 0.6초 감속
    assert cs.update(1.5, False, 120) == '뒤'
    assert cs.update(1.7, False, 120) is None       # 0.6초 지나면 다시 빠르게


def test_corner_slow_off():
    cs = CornerSlow(far_threshold=0, exit_sec=0)
    assert cs.update(0.0, False, 300) is None
    cs.update(0.1, True, 300)
    assert cs.update(0.2, False, 300) is None


def test_cross_distance_counts_curved_path():
    # 모서리를 돌며 다가감: 직선거리는 짧아도 실제로 달린 곡선 길이로 세야 제때 섬
    import math
    cd = CrossDistance(lag=0.0, stop_dist=0.30)
    cd.add_pose(0.0, 0.0, 0.0)
    cd.measure(cd.y0 + cd.k / 0.50, 0.0)        # 20cm 가서 정지
    assert cd.step((0.0, 0.0)) == 'approach'
    # 반지름 0.2m 로 1/4 바퀴 돎: 곡선 길이 ≈ 31cm, 직선거리 ≈ 28cm
    for i in range(1, 11):
        a = math.pi / 2 * i / 10
        cd.add_pose(0.1 * i, 0.2 * math.sin(a), 0.2 * (1 - math.cos(a)))
    end = (0.2, 0.2)
    assert math.hypot(*end) < 0.29
    assert cd.moved(end) > 0.30
    assert cd.remaining(end) < 0


def test_cross_distance_curve_stops_where_straight_would_not():
    import math
    cd = CrossDistance(lag=0.0, stop_dist=0.30)
    cd.add_pose(0.0, 0.0, 0.0)
    cd.measure(cd.y0 + cd.k / 0.60, 0.0)        # 30cm 가서 정지
    cd.step((0.0, 0.0))
    for i in range(1, 11):
        a = math.pi / 2 * i / 10
        cd.add_pose(0.1 * i, 0.2 * math.sin(a), 0.2 * (1 - math.cos(a)))
    # 직선거리 28cm 라 예전 방식이면 'approach', 곡선 31cm 라 이제 'stop'
    assert cd.step((0.2, 0.2)) == 'stop'


def _cd_after_stop():
    cd = CrossDistance(lag=0.0, stop_dist=0.35, lock_dist=1.2)
    cd.add_pose(0.0, 0.0, 0.0)
    cd.stopped((0.0, 0.0))
    return cd


def test_unlock_keeps_far_crosswalk_seen_while_locked():
    """2026-11-16 0.6 주행: ④ 를 74cm 에서 본 직후 무시가 끝나 버림 → 다음 사진(36cm 뒤)에야 계획 → 넘어 섬"""
    cd = _cd_after_stop()
    cd.add_pose(1.0, 1.1, 0.0)
    cd.measure(cd.y0 + cd.k / 0.74, 1.0)            # 무시 중(1.1m)에 74cm 앞 횡단보도
    cd.add_pose(1.1, 1.21, 0.0)
    assert cd.step((1.21, 0.0)) == 'unlocked'
    assert cd.step((1.21, 0.0)) == 'approach'       # 버리지 않고 바로 계획
    assert abs(cd.remaining((1.21, 0.0)) - (0.74 - 0.35 - 0.11)) < 0.02


def test_unlock_still_drops_same_intersection_crosswalk():
    """같은 사거리 안 횡단보도(정지 자리에서 약 60cm)는 예전처럼 버림 → 두 번 안 섬"""
    cd = _cd_after_stop()
    cd.add_pose(1.0, 0.3, 0.0)
    cd.measure(cd.y0 + cd.k / 0.40, 1.0)            # 0.3m 에서 40cm 앞 = 정지 자리에서 70cm
    cd.add_pose(2.0, 1.21, 0.0)
    assert cd.step((1.21, 0.0)) == 'unlocked'
    assert cd.step((1.21, 0.0)) == 'idle'


def test_recent_speed_slow_approach_no_lead():
    """06:06 ① 횡단보도: 출발부터 0.25 로만 다가감 → 일찍 정지 0 (예전엔 설정 속도 0.6 으로 14cm)"""
    r = RecentSpeed(0.8)
    for i in range(20):
        r.add(i * 0.07, 0.25)
    assert brake_lead(r.max(1.4), 0.25, 0.4) == 0.0


def test_recent_speed_fast_approach_full_lead():
    """③ 횡단보도: 0.6 으로 오다가 마지막에 0.3 → 최근 0.8초 안의 0.6 으로 계산"""
    r = RecentSpeed(0.8)
    for i in range(10):
        r.add(i * 0.07, 0.6)
    r.add(0.75, 0.3)
    assert abs(brake_lead(r.max(0.8), 0.25, 0.4) - 0.14) < 1e-9


def test_recent_speed_forgets_old_speed():
    """1초 전에 0.6 이었어도 지금 0.8초 동안 0.25 면 0.25"""
    r = RecentSpeed(0.8)
    r.add(0.0, 0.6)
    for i in range(1, 20):
        r.add(i * 0.1, 0.25)
    assert r.max(1.9) == 0.25


def test_recent_speed_empty_and_reset():
    r = RecentSpeed(0.8)
    assert r.max(5.0) == 0.0
    r.add(1.0, 0.5)
    r.reset()
    assert r.max(1.0) == 0.0


def test_stop_list_parse_and_pick():
    """[우리 팀] 몇 번째 횡단보도 정지마다 거리 따로 (cross_stop_dists)"""
    from self_driving.speed_guard import parse_stop_list, stop_dist_for
    t = parse_stop_list('0.35,0.30')
    assert t == [0.35, 0.30]
    assert stop_dist_for(2, 0.35, t) == 0.30          # ② 만 30cm
    assert stop_dist_for(1, 0.35, t) == 0.35
    assert stop_dist_for(3, 0.35, t) == 0.35          # 표 밖 → 기본
    assert parse_stop_list('0') == [] and parse_stop_list('') == [] and parse_stop_list(None) == []
    assert parse_stop_list(',0.30') == [None, 0.30]
    assert stop_dist_for(1, 0.35, parse_stop_list(',0.30')) == 0.35
    assert parse_stop_list(0.3) == [0.3]               # 숫자 하나로 들어와도


def test_stop_list_underscore_for_web():
    """웹 추가 설정은 쉼표를 못 써서 밑줄로: cross_stop_dists:=0.35_0.30"""
    from self_driving.speed_guard import parse_stop_list, stop_dist_for
    t = parse_stop_list('0.35_0.30')
    assert t == [0.35, 0.30] and stop_dist_for(2, 0.35, t) == 0.30
    assert parse_stop_list('_0.30') == [None, 0.30]
