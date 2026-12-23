"""⑤ 주차: P 칸 너머 횡단보도 거리(m)로 주차 자리 정하기(CrossParkGoal) + 시간 옆걸음(TimedSideParking)."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'self_driving'))
from parking_approach import CrossParkGoal, TimedSideParking


def test_side_crosswalk_right_after_entry_is_ignored():
    # 17:02 주행: ⑤ 진입 직후(0m) 1.44m 앞 옆 갈림길 횡단보도 → 원본 픽셀 기준으로는 바로 주차했음
    g = CrossParkGoal()
    for _ in range(5):
        assert not g.seen(1.44, 0.0)
    assert g.goal is None
    # 가까이(1.0m 안)에서 봐도 ⑤ 시작에서 1.9m 안쪽이면 옆 갈림길 것
    for _ in range(5):
        assert not g.seen(0.6, 1.0)
    assert g.goal is None


def test_far_measurement_not_used():
    g = CrossParkGoal(see_max=1.0)
    assert not g.seen(1.5, 1.2) and not g.seen(1.5, 1.2)
    assert g.goal is None


def test_goal_from_crosswalk_beyond_p():
    # 차 가운데 1.6m 에서 0.9m 앞 횡단보도 → 횡단보도 2.5m → 주차 시작 2.5 - 0.30 = 2.2m (지도 계산 2.1~2.4m)
    g = CrossParkGoal(stop_dist=0.30)
    assert not g.seen(0.90, 1.60)          # 1번째 = 확인 중
    assert g.seen(0.71, 1.80)              # 2번째, 12cm 안 → 믿음
    assert abs(g.goal - 2.21) < 1e-9
    assert abs(g.remaining(2.0) - 0.21) < 1e-9


def test_disagreeing_measurements_restart_count():
    g = CrossParkGoal(agree=0.12)
    g.seen(0.9, 1.6)                       # 2.5
    assert not g.seen(0.5, 1.6)            # 2.1 → 40cm 차이, 다시 셈
    assert g.goal is None
    assert g.seen(0.48, 1.64)              # 2.12 ≈ 2.1
    assert g.goal is not None


def test_goal_updates_with_closer_measurement_and_no_goal_without_crosswalk():
    g = CrossParkGoal()
    assert g.remaining(2.0) is None        # 횡단보도 못 봤으면 주차 안 함
    g.seen(0.9, 1.6); g.seen(0.8, 1.7)     # 2.5
    g.seen(0.55, 1.9)                      # 2.45 (가까이서 잰 값으로 갱신)
    assert abs(g.cross_s - 2.45) < 1e-9


def test_timed_side_moves_right_for_duration():
    s = TimedSideParking(0.2, 2.25)
    s.start(None, 10.0)
    assert s.step(None, 10.0) == -0.2
    assert s.step(None, 12.2) == -0.2
    assert s.step(None, 12.25) == 0.0 and s.done and not s.failed


def test_timed_side_cancel_stops():
    s = TimedSideParking()
    s.start(None, 0.0)
    s.cancel()
    assert s.step(None, 0.5) == 0.0 and s.failed and not s.done


def test_timed_side_not_started_fails():
    s = TimedSideParking()
    assert s.step(None, 0.0) == 0.0 and s.failed
