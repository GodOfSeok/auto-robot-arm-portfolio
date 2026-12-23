"""⑤ 가운데 길 주행(ParkingApproach)의 안전 한도와 주차 명령 소유권을 확인한다.

[우리 팀] 2026-11-11 저녁 정리: 주차 판단은 CrossParkGoal(test_pixel_parking.py, 2026-11-11 밤 공식 맵 거리 기준).
예전 P 삼각측량 · 횡단보도 거리 기준 · 바퀴 위치 옆걸음 시험은 코드와 함께 지웠다.
"""
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'self_driving'))
from parking_approach import ParkingApproach, TimedSideParking


def pose(x=0, y=0, yaw=0, t=0):
    return x, y, yaw, t


def controller(**kw):
    c = ParkingApproach(**kw)
    c.start(pose(), 0, 0)
    return c


def test_goes_straight_on_road_heading_without_yellow_line():
    c = controller(min_speed=0.12)
    vx, wz, act = c.step(pose(0.3, t=3), 3, requested_speed=0.25)
    assert abs(vx - 0.25) < 1e-9 and abs(wz) < 1e-9 and c.failed is None
    assert '도로 끝 횡단보도' in act
    # 왼쪽으로 밀리면 오른쪽(음수)으로 되돌림, 느린 요청도 최소 속도 이상
    vx, wz, _ = c.step(pose(0.4, y=0.05, t=3.4), 3.4, requested_speed=0.05)
    assert wz < 0 and abs(vx - 0.12) < 1e-9


def test_straight_speed_cap_is_configurable():
    # 기본은 예전처럼 0.25 상한
    c = controller(min_speed=0.12)
    assert abs(c.step(pose(0.3, t=3), 3, requested_speed=0.6)[0] - 0.25) < 1e-9
    # park_straight_speed 0.5 → 0.5 까지, 주행 속도(요청)보다는 안 빠름
    c = controller(min_speed=0.12, max_speed=0.5)
    assert abs(c.step(pose(0.3, t=3), 3, requested_speed=0.6)[0] - 0.5) < 1e-9
    assert abs(c.step(pose(0.4, t=3.2), 3.2, requested_speed=0.4)[0] - 0.4) < 1e-9


def test_rotation_in_place_stops():
    c = controller()
    c.step(pose(0.2, yaw=math.radians(30), t=2), 2)
    assert c.failed == '도로 방향 또는 옆쪽 이탈'


def test_sideways_departure_or_stale_position_stops():
    c = controller()
    assert c.step(pose(0.2, y=0.25, t=2), 2)[0] == 0
    assert c.failed == '도로 방향 또는 옆쪽 이탈'
    c = controller()
    assert c.step(pose(0.2, t=1), 2)[0] == 0
    assert c.failed == '위치 정보 오래됨'


def test_distance_and_time_limits():
    c = controller(max_path=2.0)
    c.step(pose(2.01, t=9), 9)
    assert c.failed == 'P 접근 거리 또는 시간 초과'
    c = controller()
    c.step(pose(0.1, t=36), 36)
    assert c.failed == 'P 접근 거리 또는 시간 초과'


def test_failed_stays_failed_until_restart():
    c = controller()
    c.step(pose(0.2, y=0.3, t=1), 1)
    assert c.step(pose(0.3, t=2), 2)[0] == 0 and c.failed
    c.start(pose(), 0, 3)
    assert c.failed is None


def test_actual_park_action_does_not_send_motion_after_stop_request():
    import ast
    import threading
    from types import SimpleNamespace
    from unittest.mock import Mock
    source = pathlib.Path(__file__).resolve().parents[1] / 'self_driving/self_driving.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    cls = next(item for item in tree.body if isinstance(item, ast.ClassDef))
    method = next(item for item in cls.body if getattr(item, 'name', None) == 'park_action')
    ns = dict(Twist=lambda: SimpleNamespace(linear=SimpleNamespace(y=0.0)),
              time=SimpleNamespace(monotonic=lambda: 1.0))
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), ns)
    side = TimedSideParking()
    side.start(pose(), 0)
    node = SimpleNamespace(lock=threading.RLock(), start=False, side_parking=side,
        odom_pose=pose(t=1), mecanum_pub=Mock(), park_done=False,
        act_event=Mock(), set_act=Mock())
    ns['park_action'](node)
    assert node.mecanum_pub.publish.call_args.args[0].linear.y == 0
    assert side.failed and not side.done
