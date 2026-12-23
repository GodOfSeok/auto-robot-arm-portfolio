"""right_entry.py 시험 (ROS 없이). 노트북에서:  python -m pytest mobile_robot/self_driving/test -q

차 모형: pose = (x, y, yaw, 시각). step() 이 돌려준 (앞 속도, 회전) 으로 0.03초씩 움직인다.
LANE(노란선 따라가기) 이면 그냥 지금 방향으로 0.1 m/s 직진한다고 본다.
"""
import math
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'self_driving'))
import right_entry  # noqa: E402
from right_entry import LANE, RightEntry, entry_distance  # noqa: E402

DT = 0.03


class Car:
    def __init__(self, yaw_deg=0.0):
        self.x = self.y = 0.0
        self.yaw = math.radians(yaw_deg)
        self.t = 100.0

    def pose(self):
        return self.x, self.y, self.yaw, self.t

    def move(self, cmd):
        v, w = (0.1, 0.0) if cmd == LANE else cmd
        self.x += v * math.cos(self.yaw) * DT
        self.y += v * math.sin(self.yaw) * DT
        self.yaw += w * DT
        self.t += DT


def drive(entry, car, aligned=lambda car, e: False, steps=2000, pose_ok=lambda car: True):
    """끝(done/failed)날 때까지 몰고, 거친 상태 순서와 명령 목록을 돌려준다"""
    states, cmds = [], []
    entry.state = 'pending'
    for _ in range(steps):
        pose = car.pose() if pose_ok(car) else None
        cmd = entry.step(car.t, pose, aligned(car, entry))
        if not states or states[-1] != entry.state:
            states.append(entry.state)
        if entry.state in ('done', 'failed'):
            return states, cmds, cmd
        cmds.append(cmd)
        car.move(cmd)
    raise AssertionError(f'끝나지 않음: {states}')


def turned_deg(car, start_deg=0.0):
    return abs(math.degrees(math.remainder(car.yaw - math.radians(start_deg), 2 * math.pi)))


def curve(**kw):
    base = dict(turn_speed=0.08, turn_rate=0.45, min_turn_deg=80, max_turn_deg=110, target_turn_deg=90)
    base.update(kw)
    return RightEntry(0.10, **base)


# ── 기본 흐름 ───────────────────────────────────────────────────────────
def test_ready_and_done_do_nothing():
    e = curve()
    assert e.step(0.0, (0, 0, 0, 0.0), False) is None          # ready
    e.state = 'done'
    assert e.step(0.0, (0, 0, 0, 0.0), False) is None


def test_approach_follows_lane_until_distance_then_turns_right_forward():
    car, e = Car(), curve()
    states, cmds, _ = drive(e, car)
    lane = [c for c in cmds if c == LANE]
    assert len(lane) > 0 and cmds[:len(lane)] == lane              # 처음엔 노란선 따라가기만
    assert abs(len(lane) * 0.1 * DT - 0.10) < 0.01                 # 약 10cm 동안
    turn = [c for c in cmds if c != LANE]
    assert turn and all(c == (0.08, -0.45) for c in turn)          # 그다음 앞으로 가며 오른쪽 (w < 0)
    assert states[:3] == ['approach', 'turn', 'done']


def test_turn_ends_at_target_90_even_without_line():
    """2026-11-11 실패: 회전 중 선을 못 잡아 101~121° 까지 돌았음 → 90° 에서 끝나야 함"""
    car, e = Car(), curve()
    states, _, last = drive(e, car, aligned=lambda c, en: False)
    assert states[-1] == 'done' and last is None                   # 평소 주행에 넘김
    assert 89.0 <= turned_deg(car) <= 92.0


def test_turn_ends_early_when_line_seen_after_min_turn():
    car, e = Car(), curve()
    seen = lambda c, en: en.state == 'turn' and turned_deg(c) >= 82    # 82° 부터 선이 제자리
    drive(e, car, aligned=seen)
    assert 82.0 <= turned_deg(car) < 90.0


def test_line_seen_before_min_turn_is_ignored():
    """회전 초반(80° 전)에 우연히 맞은 선으로 일찍 끝내지 않음"""
    car, e = Car(), curve()
    early = lambda c, en: en.state == 'turn' and 20 <= turned_deg(c) <= 60
    drive(e, car, aligned=early)
    assert turned_deg(car) >= 89.0


def test_line_must_be_seen_two_frames_in_a_row():
    car, e = Car(), curve()
    flicker = {'n': 0}

    def once(c, en):                                               # 85° 부근에서 한 화면만 보임
        if en.state == 'turn' and 85 <= turned_deg(c) and flicker['n'] == 0:
            flicker['n'] = 1
            return True
        return False
    drive(e, car, aligned=once)
    assert turned_deg(car) >= 89.0                                 # 한 번으론 안 끝남 → 90° 에서 끝


# ── 예전 동작으로 되돌리기 ─────────────────────────────────────────────────
def test_target_zero_keeps_old_behaviour_turn_to_max_then_acquire():
    car, e = Car(), curve(target_turn_deg=0)
    states, cmds, _ = drive(e, car)
    assert 'acquire' in states                                     # 110° 까지 돈 뒤 직진하며 찾기
    assert states[-1] == 'failed'                                  # 선이 끝내 없으면 25cm 뒤 실패 정지


def test_turn_speed_zero_is_pivot_in_place():
    car, e = Car(), curve(turn_speed=0.0)
    _, cmds, _ = drive(e, car)
    assert all(c == (0.0, -0.45) for c in cmds if c != LANE)


# ── 안전 ───────────────────────────────────────────────────────────────
def test_lost_odom_fails_and_stops():
    car, e = Car(), curve()
    states, _, last = drive(e, car, pose_ok=lambda c: c.t < 100.6)   # 0.6초 뒤 odom 끊김
    assert states[-1] == 'failed' and last == (0.0, 0.0)


def test_stale_odom_fails_and_stops():
    e = curve()
    e.state = 'pending'
    e.step(100.0, (0, 0, 0, 100.0), False)
    assert e.step(101.0, (0, 0, 0, 100.0), False) == (0.0, 0.0)    # 1초 묵은 위치
    assert e.state == 'failed'


def test_deadline_25s_fails_and_stops():
    e = curve()
    e.state = 'pending'
    e.step(100.0, (0, 0, 0, 100.0), False)                         # approach 시작 (차가 안 움직임)
    assert e.step(124.0, (0, 0, 0, 124.0), False) == LANE
    assert e.step(125.1, (0, 0, 0, 125.1), False) == (0.0, 0.0)
    assert e.state == 'failed'


def test_failed_stays_failed():
    e = curve()
    e.state = 'failed'
    for _ in range(3):
        assert e.step(0.0, (0, 0, 0, 0.0), True) == (0.0, 0.0)


def test_clone_keeps_settings_and_resets_state():
    e = curve(turn_rate=0.35, target_turn_deg=85)
    e.state = 'done'
    c = e.clone()
    assert c.state == 'ready'
    assert (c.approach_distance, c.turn_speed, c.turn_rate) == (0.10, 0.08, 0.35)
    assert math.isclose(math.degrees(c.target_turn), 85) and math.isclose(math.degrees(c.min_turn), 80)


def test_turn_angle_wraps_across_plus_minus_180():
    car, e = Car(yaw_deg=170.0), curve()                           # 170° 에서 시작해 -170° 쪽으로 넘어감
    drive(e, car)
    assert 89.0 <= turned_deg(car, 170.0) <= 92.0


def test_module_has_no_ros_dependency():
    assert set(n for n in dir(right_entry) if not n.startswith('_')) >= {'LANE', 'RightEntry', 'math'}


# ── 횡단보도를 다 건넌 뒤 우회전: 실제 거리 (2026-11-11 3차) ────────────────────
#   ④ 정지선(아래끝 y 280)은 카메라에서 횡단보도 앞쪽 끝까지 약 77cm (cross_distance: D = 106.9 / (y - 145))
#   → 10cm · 25cm · '화면에서 사라짐'(카메라 아래 약 33cm 는 안 보임) 으로 돌면 건너기 전에 돎

def D(y):
    return 106.9 / (y - 145.0)


def entry(target, max_distance=1.40):
    e = RightEntry(1.10, turn_speed=0.08, turn_rate=0.45, min_turn_deg=80, max_turn_deg=110,
                   target_turn_deg=90, max_distance=max_distance)
    e.start(target, '시험')
    return e


def turn_start(e, car, steps=4000):
    start = None
    for _ in range(steps):
        cmd = e.step(car.t, car.pose(), False)
        if e.state == 'turn' and start is None:
            start = math.hypot(car.x, car.y)
        if e.state in ('done', 'failed'):
            return start
        car.move(cmd)
    raise AssertionError('끝나지 않음')


def test_entry_distance_at_real_stop_line_is_past_the_crosswalk():
    """01:29 처럼 아래끝 283 에서 섬: 앞쪽 끝 77cm, 위끝 260 이면 먼 쪽 끝 93cm → 폭 15.5cm + 여유 15cm = 108cm"""
    dist, why = entry_distance(D(283), D(260), 0.0, 0.15)
    assert abs(D(283) - 0.775) < 0.01
    assert abs(dist - (D(260) + 0.15)) < 0.001                     # 카메라가 먼 쪽 끝을 지나고 15cm 더
    assert dist > 0.90 and '폭 15cm' in why


def test_entry_distance_subtracts_distance_moved_since_photo():
    d1, _ = entry_distance(D(283), D(260), 0.0, 0.15)
    d2, _ = entry_distance(D(283), D(260), 0.04, 0.15)             # 사진 찍은 뒤 4cm 더 가서 섬
    assert abs((d1 - d2) - 0.04) < 1e-9


def test_entry_distance_clamps_width_when_box_includes_far_crosswalk():
    dist, why = entry_distance(D(283), D(200), 0.0, 0.15)           # 위끝이 먼 횡단보도까지 → 폭 1m 넘게
    assert abs(dist - (D(283) + 0.35 + 0.15)) < 1e-9 and '폭 35cm' in why


def test_entry_distance_minimum_width():
    dist, _ = entry_distance(D(283), D(282), 0.0, 0.15)             # 상자가 너무 얇음
    assert abs(dist - (D(283) + 0.10 + 0.15)) < 1e-9


def test_entry_distance_without_far_edge_uses_default_width():
    dist, why = entry_distance(D(283), None, 0.0, 0.15)
    assert abs(dist - (D(283) + 0.20 + 0.15)) < 1e-9 and '못 잼' in why


def test_entry_distance_none_when_near_edge_unknown():
    assert entry_distance(None, D(260), 0.0, 0.15)[0] is None


def test_turn_starts_at_measured_target():
    e, car = entry(1.08), Car()
    assert abs(turn_start(e, car) - 1.08) < 0.01


def test_turn_starts_at_default_when_not_measured():
    e, car = entry(None), Car()
    assert abs(turn_start(e, car) - 1.10) < 0.01
    assert '기본 거리' in e.target_why


def test_turn_never_beyond_max():
    e, car = entry(2.50, max_distance=1.40), Car()
    assert abs(turn_start(e, car) - 1.40) < 0.01


def test_camera_is_past_far_edge_when_turn_starts_for_typical_stops():
    """정지 때 아래끝 y 270~300 · 폭 10~30cm 어떤 경우든, 돌기 시작할 때 카메라는 횡단보도 먼 쪽 끝을 지나 있음"""
    for y_near in (270, 280, 290, 300):
        for width in (0.10, 0.20, 0.30):
            near = D(y_near)
            y_far = 145.0 + 106.9 / (near + width)
            dist, _ = entry_distance(near, D(y_far), 0.0, 0.15)
            e, car = entry(dist), Car()
            start = turn_start(e, car)
            assert start >= near + width + 0.15 - 0.005, (y_near, width, start)


def test_old_10cm_and_25cm_would_turn_before_crosswalk():
    """회귀 방지: 예전 값으로는 카메라가 횡단보도 앞쪽 끝(77cm)에도 못 감"""
    for old in (0.10, 0.25, 0.38):
        assert old < D(283)


def test_scaled_turn_keeps_radius_when_faster():
    """2026-11-16: 0.6 에서도 ④ 를 31cm 반지름으로, 대신 더 빨리 돎"""
    v, w = right_entry.scaled_turn(0.25, 0.80, 0.6)
    assert abs(v / w - 0.25 / 0.80) < 1e-9          # 반지름 그대로
    assert abs(w - 1.2) < 1e-9 and abs(v - 0.375) < 1e-9
    v, w = right_entry.scaled_turn(0.25, 0.80, 1.0)
    assert w <= 1.2 + 1e-9                          # 세기 한도


def test_scaled_turn_same_at_or_below_ref():
    assert right_entry.scaled_turn(0.25, 0.80, 0.4) == (0.25, 0.80)
    assert right_entry.scaled_turn(0.25, 0.80, 0.25) == (0.25, 0.80)
    assert right_entry.scaled_turn(0.25, 0.80, 0.6, ref_speed=0) == (0.25, 0.80)
    assert right_entry.scaled_turn(0.0, 0.45, 0.6) == (0.0, 0.45)   # 제자리 회전은 그대로
