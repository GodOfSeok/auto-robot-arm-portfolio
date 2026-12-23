"""ROS 없이 ⑤ 후보 선택, 빈 구간 거리, 오래된 위치 정보 정지를 확인."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'self_driving'))
from middle_lane import MiddleLane


def step(tracker, xs, x=0.0, t=10.0, stamp=None):
    return tracker.step(xs, (x, 0, 0, t if stamp is None else stamp), t, 0, 130, 0.2)


def acquire(tracker):
    for t in (10, 10.1, 10.2):
        result = step(tracker, [130], t=t)
    return result


def test_follows_near_line_and_ignores_outer_line():
    tracker = MiddleLane()
    assert acquire(tracker)[0] == 0.12
    assert step(tracker, [15, 140], t=10.3)[1] < 0


def test_gap_uses_low_speed_then_stops_at_distance_limit():
    tracker = MiddleLane()
    acquire(tracker)
    assert step(tracker, [], x=0.1, t=11)[0] == 0.08
    assert step(tracker, [], x=0.36, t=12)[0] == 0
    assert step(tracker, [130], x=0.36, t=12.1)[0] == 0


def test_ambiguous_candidates_do_not_switch_target():
    tracker = MiddleLane()
    acquire(tracker)
    assert step(tracker, [115, 145], t=10.3)[0] == 0.08
    assert tracker.x == 130


def test_reacquisition_needs_three_consistent_frames():
    tracker = MiddleLane()
    acquire(tracker)
    step(tracker, [], x=0.05, t=10.3)
    assert step(tracker, [140], x=0.1, t=10.4)[0] == 0.08
    assert step(tracker, [140], x=0.11, t=10.5)[0] == 0.08
    assert step(tracker, [140], x=0.12, t=10.6)[0] == 0.12
    assert tracker.gap_distance == 0


def test_stale_odometry_stops():
    assert step(MiddleLane(), [130], stamp=8)[0] == 0


def test_gap_timeout_stops_even_if_wheels_report_no_motion():
    tracker = MiddleLane()
    step(tracker, [], t=10)
    assert step(tracker, [], t=16.1)[0] == 0
