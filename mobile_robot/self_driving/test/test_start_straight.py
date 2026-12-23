"""출발 ~ 첫 횡단보도 방향 고정 직진 + 가짜 모서리 막기 (2026-11-16 03:32: 출발 직후 와리가리 · 가짜 모서리)"""
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from self_driving.speed_guard import SmoothCorner, StartStraight


def test_holds_start_heading_until_first_stop():
    ss = StartStraight(max_dist=1.5)
    assert ss.step((0.0, 0.0, 0.0)) == 0.0                     # 출발 방향 기억
    z = ss.step((0.2, 0.0, math.radians(8)))                    # 왼쪽으로 8° 틀어짐 → 오른쪽으로
    assert z < 0 and abs(z) <= 0.3
    z = ss.step((0.4, 0.0, math.radians(-5)))                   # 오른쪽으로 → 왼쪽으로
    assert z > 0
    ss.finish()                                                  # 첫 횡단보도에서 섬
    assert ss.step((0.5, 0.0, 0.0)) is None                      # 이제 노란선 PID


def test_gives_up_after_max_distance_and_when_off():
    ss = StartStraight(max_dist=1.5)
    ss.step((0.0, 0.0, 0.0))
    assert ss.step((1.6, 0.0, 0.0)) is None and ss.done
    off = StartStraight(enabled=False)
    assert off.step((0.0, 0.0, 0.0)) is None


def test_reset_for_new_run():
    ss = StartStraight()
    ss.step((0.0, 0.0, 0.0)); ss.finish(); ss.reset()
    assert ss.step((5.0, 5.0, 1.0)) == 0.0                       # 새 출발 방향


def test_corner_needs_two_frames_in_a_row():
    sc = SmoothCorner(max_rate=1.2, ramp_sec=0, min_ratio=1, confirm=2)
    assert sc.update(200, 0.0) is None                           # 한 장만 튐 → 아직 모서리 아님
    assert sc.update(120, 0.066) is None                         # 다시 가운데 → 가짜였음
    assert sc.update(200, 0.13) is None
    z = sc.update(205, 0.2)                                       # 2장 연속 → 시작
    assert z is not None and abs(z + 1.2) < 1e-9
