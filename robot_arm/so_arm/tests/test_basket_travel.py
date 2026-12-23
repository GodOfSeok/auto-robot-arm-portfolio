"""basket.py 높이 유지 이동 시험 — 가상 팔로 (실물 · 카메라 없이)

wait → 바구니 위 → 떨어뜨리는 자세 → wait 를 갈 때, 손끝이 출발 · 도착보다 아래로 처지지 않는지 (차를 퍼올리지 않는지).
  PC PowerShell:  cd 이 폴더(arm_from_pi) 에서
    $env:PYTHONPATH="<팀 저장소>/robot_arm/so_arm"; python -m pytest -q tests
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mission"))
import basket  # noqa: E402
import soarm.driver_sdk as drv  # noqa: E402
from soarm import Robot  # noqa: E402
from soarm.cartesian import rad_to_position, tip_and_pitch  # noqa: E402
from soarm.fake import FakeBus, FakeSerial  # noqa: E402

WAIT = [0, -45, 30, 85, 0]                       # 높은 곳에서 아래를 보는 자세 (카메라로 바구니를 내려다봄)
DROPS = [[0, -30, 60, 60, 0], [15, -28, 58, 62, 0], [-15, -25, 55, 60, 0], [5, -20, 45, 68, 0]]


def pos_of(q):
    p = {j: rad_to_position(j, math.radians(q[j - 1])) for j in range(1, 5)}
    p[5] = 2048
    return p


def tip_of(pos):
    return tip_and_pitch(basket.positions_to_q(pos))[0]


@pytest.fixture
def bot(monkeypatch):
    """WAIT 자세의 가상 팔. 보낸 서보 값을 bot.sent 에 차례로 기록"""
    monkeypatch.setattr(drv.serial, "Serial", FakeSerial)
    present = pos_of(WAIT)
    present[6] = 2500
    FakeSerial.bus = FakeBus(present=present)
    b = Robot("fake")
    b.torque(True)
    b.sent, b.speeds = [], []
    put, set_speed = b.driver.set_all_positions, b._set_speed

    def record(goals):
        b.sent.append({k: int(v) for k, v in goals.items()})
        return put(goals)

    def record_speed(sid, sp):
        b.speeds.append((sid, sp))
        return set_speed(sid, sp)
    monkeypatch.setattr(b.driver, "set_all_positions", record)
    monkeypatch.setattr(b, "_set_speed", record_speed)
    monkeypatch.setattr(basket, "go_wait", lambda bot, speed=None: bot.sent.append("wait"))
    monkeypatch.setattr(basket, "load_settings", lambda: {})          # 기본값 (snap 30 px, 3 cm 위)
    return b


SAMPLES = [{"px": [200 + 300 * i, 300 + 80 * (i % 2)], "pos": pos_of(q), "how": "yolo"} for i, q in enumerate(DROPS)]


def lowest_between(sent, start_tip, end_tip):
    zs = [tip_of(p)[2] for p in sent if p != "wait"]
    return min(zs), min(start_tip[2], end_tip[2])


def test_line_splits_into_small_steps():
    pts = basket._line([0, 0, 0], [0, 0, 0.05], 0.02)
    assert len(pts) == 3 and np.allclose(pts[-1], [0, 0, 0.05])
    assert basket._line([0, 0, 0], [0, 0, 0.00001], 0.02) == []


def test_travel_path_goes_up_over_down():
    q0 = np.array(WAIT, float)
    tip0, pitch0 = tip_and_pitch(q0)
    tip_to, pitch_to = tip_and_pitch(DROPS[1])
    path = basket.travel_path(q0, tip_to, pitch_to, 2048, 2100)
    tips = np.array([tip_of(p) for p in path])
    top = max(tip0[2], tip_to[2])                                     # wait 가 팔 끝 근처라 더 못 올라가면 그 높이 그대로
    assert np.allclose(tips[-1], tip_to, atol=0.002)                  # 끝 = 목표
    assert tips[:, 2].min() >= min(tip0[2], tip_to[2]) - 0.002        # 출발 · 도착보다 아래로 안 처짐
    assert tips[:, 2].max() >= top - 0.002                              # 높은 쪽 높이 이상으로 지나감
    assert len(path) <= 6                                              # 합쳐서 몇 번만 움직임
    rolls = [p[5] for p in path]
    assert rolls[-1] == 2100 and all(2048 <= r2 and r1 <= r2 for r1, r2 in zip(rolls, rolls[1:]))   # 손목은 조금씩


def test_go_drop_and_leave_never_dip_below_start_or_basket(bot):
    """wait → 위 → 옆 → 아래 (놓는 자세) → 거꾸로 wait"""
    start_tip = tip_of(bot.positions())
    plan = basket.go_drop(bot, SAMPLES, SAMPLES[2]["px"], 150)
    assert plan["travel_steps"] >= 1
    drop_tip = tip_of(plan["drop"])
    low, ok = lowest_between(bot.sent, start_tip, drop_tip)
    assert low >= ok - 0.002                                           # 가는 길 내내 바구니 높이보다 아래로 안 감
    assert max(abs(bot.sent[-1][k] - plan["drop"][k]) for k in range(1, 6)) <= basket.FINAL_FIX_TICKS   # 놓는 자세에 도착
    n = len(bot.sent)
    basket.leave_drop(bot, plan, 150)
    back = bot.sent[n:]
    assert back[-1] == "wait"
    back_tips = [tip_of(p) for p in back[:-1]]
    assert min(t[2] for t in back_tips) >= drop_tip[2] - 0.002          # 돌아오는 길도 처지지 않음
    assert np.allclose(back_tips[-1], start_tip, atol=0.003)           # wait 손끝 바로 위까지 온 뒤 wait


def test_go_drop_between_samples_also_travels(bot):
    """가르친 자리 사이(계산) 도 같은 길로"""
    px = [(SAMPLES[0]["px"][0] + SAMPLES[1]["px"][0]) / 2, 340]
    plan = basket.go_drop(bot, SAMPLES, px, 150)
    assert plan["travel_steps"] >= 1


def test_unreachable_travel_falls_back_to_old_move(bot, monkeypatch):
    """길을 못 만들면 알리고 예전처럼 (멈추지 않음)"""
    def fail(*a, **k):
        raise basket.Unreachable("시험")
    monkeypatch.setattr(basket, "travel_path", fail)
    plan = basket.go_drop(bot, SAMPLES, SAMPLES[0]["px"], 150)
    assert plan["travel_steps"] == 0 and bot.sent[-1] == plan["drop"]
    basket.leave_drop(bot, plan, 150)
    assert bot.sent[-1] == "wait"


def test_leave_drop_without_plan_just_goes_wait(bot):
    basket.leave_drop(bot, None, 150)
    assert bot.sent == ["wait"]


def between(a, b, n=10):
    """관절 속도를 맞춰 보내면 두 목표 사이에서 관절이 같이(직선으로) 움직인다 → 그 사이 손끝들"""
    qa, qb = basket.positions_to_q(a), basket.positions_to_q(b)
    return [tip_and_pitch(qa + (qb - qa) * k / n)[0] for k in range(1, n)]


def test_no_scoop_even_between_steps(bot):
    """걸음 사이 (관절이 같이 움직이는 동안) 까지 손끝이 바구니 높이 아래로 처지지 않는다 — 차를 퍼올리지 않음"""
    start = bot.positions()
    plan = basket.go_drop(bot, SAMPLES, SAMPLES[1]["px"], 300)
    drop_z = tip_of(plan["drop"])[2]
    goals = [start] + bot.sent
    low = min(t[2] for a, b in zip(goals, goals[1:]) for t in between(a, b))
    assert low >= drop_z - 0.003


def test_last_part_goes_straight_down(bot):
    """마지막 내려가는 부분은 바구니 바로 위에서 똑바로 아래로 (옆으로 쓸지 않음)"""
    plan = basket.go_drop(bot, SAMPLES, SAMPLES[3]["px"], 300)
    drop = tip_of(plan["drop"])
    tips = [tip_of(p) for p in bot.sent]
    i = max(k for k, t in enumerate(tips) if t[2] > drop[2] + 0.03)       # 마지막으로 3 cm 넘게 높았던 걸음
    for t in tips[i:]:
        assert abs(t[0] - drop[0]) < 0.004 and abs(t[1] - drop[1]) < 0.004
    zs = [t[2] for t in tips[i:]]
    assert all(z2 <= z1 + 0.001 for z1, z2 in zip(zs, zs[1:]))           # 내려가기만


def test_sync_speeds_make_joints_arrive_together():
    sp = basket.sync_speeds({1: 1000, 2: 1000, 3: 1000}, {1: 1400, 2: 1100, 3: 1000}, 300)
    assert sp[1] == 300 and sp[2] == 75 and sp[3] == basket.MIN_JOINT_SPEED


def test_travel_uses_fast_speed(bot):
    """이동 걸음은 travel_speed (기본 300) — 예전 150 보다 빠르게"""
    basket.go_drop(bot, SAMPLES, SAMPLES[0]["px"], 150)
    assert max(sp for _, sp in bot.speeds) == basket.TRAVEL_SPEED == 300


def test_few_moves_above_basket(bot):
    """바구니 위에서 자잘하게 여러 번 움직이지 않는다: 바구니 위(같은 x · y)에 도착한 뒤 움직임은 내려가는 몇 번뿐"""
    plan = basket.go_drop(bot, SAMPLES, SAMPLES[1]["px"], 300)
    drop = tip_of(plan["drop"])
    above = [p for p in bot.sent if np.linalg.norm(tip_of(p)[:2] - drop[:2]) < 0.004]
    assert len(above) <= 4


ABOVE_BALL = [70, -35, 50, 70, 0]                # 옆쪽 공 받침대 위 (wait 에서 어깨를 많이 돌림)


def with_poses(bot, monkeypatch):
    from soarm.robot import pos_to_deg
    names = {"wait": pos_of(WAIT), "above_red": pos_of(ABOVE_BALL)}
    monkeypatch.setattr(bot, "poses", lambda: {n: {"angles": {s: pos_to_deg(p) for s, p in pos.items()}}
                                               for n, pos in names.items()})
    went = []
    monkeypatch.setattr(bot, "go_pose", lambda name, speed=None, **k: went.append(name))
    return names, went


def test_travel_to_pose_keeps_height_to_ball_and_back(bot, monkeypatch):
    """wait → above_red 와 그 반대도: 가는 길 (걸음 사이까지) 출발 · 도착 중 낮은 쪽보다 아래로 안 처짐, 끝은 저장한 자세"""
    names, went = with_poses(bot, monkeypatch)
    start = bot.positions()
    path = basket.travel_to_pose(bot, "above_red", 300)
    assert path and went == ["above_red"]
    floor = min(tip_of(start)[2], tip_of(names["above_red"])[2])
    goals = [start] + bot.sent
    low = min(t[2] for a, b in zip(goals, goals[1:]) for t in between(a, b))
    assert low >= floor - 0.003
    assert np.allclose(tip_of(bot.sent[-1]), tip_of(names["above_red"]), atol=0.003)


def test_pose_positions_round_trip(bot, monkeypatch):
    names, _ = with_poses(bot, monkeypatch)
    got = basket.pose_positions(bot, "above_red")
    assert all(abs(got[s] - names["above_red"][s]) <= 2 for s in range(1, 6))


def test_raised_pose_moves_tip_up_1mm_only(bot, monkeypatch):
    """공 잡는 자세를 1 mm 위로: 손끝은 위로 1 mm, 앞뒤 · 좌우 · 기울기는 그대로"""
    names, _ = with_poses(bot, monkeypatch)
    q0 = basket.positions_to_q(basket.pose_positions(bot, "above_red"))
    up = basket.raised_pose(bot, "above_red", 0.001)
    t0, p0 = tip_and_pitch(q0)
    t1, p1 = tip_and_pitch(basket.positions_to_q(up))
    assert abs((t1[2] - t0[2]) - 0.001) < 0.0006                       # 서보 한 칸(약 0.09°) 만큼의 오차는 둔다
    assert np.linalg.norm(t1[:2] - t0[:2]) < 0.0008
    assert abs(math.degrees(p1 - p0)) < 1.0


def test_go_pose_raised_zero_is_plain_go_pose(bot, monkeypatch):
    names, went = with_poses(bot, monkeypatch)
    basket.go_pose_raised(bot, "above_red", 0.0, 150)
    assert went == ["above_red"]
    n = len(bot.sent)
    basket.go_pose_raised(bot, "above_red", 0.001, 150)
    assert went == ["above_red"] and len(bot.sent) == n + 1          # 저장한 자세 대신 계산한 서보 값으로 한 번
