"""soarm.cartesian 시험 — 가상 팔로 (실물 없이)"""
import math

import numpy as np
import pytest

import soarm.driver_sdk as drv
from soarm import Robot
from soarm.cartesian import Jogger, Unreachable, current_q, rad_to_position, solve, tip_and_pitch
from soarm.fake import FakeBus, FakeSerial

DOWN = [0, -30, 60, 60, 0]          # 그리퍼가 바로 아래를 보는 자세 (손끝 약 x 149 mm, z 6 mm)
HOVER = [0, -20, 40, 70, 0]         # 조금 높은 곳에서 아래를 보는 자세


def bot_at(q_deg, monkeypatch):
    """가상 팔을 q_deg 자세로 시작시킨다 (서보 값은 rad_to_position 으로)"""
    monkeypatch.setattr(drv.serial, "Serial", FakeSerial)
    present = {j: rad_to_position(j, math.radians(q_deg[j - 1])) for j in range(1, 6)}
    present[6] = 2500
    FakeSerial.bus = FakeBus(present=present)                     # 속도 레지스터 0 → 목표에 바로 도착
    bot = Robot("fake")
    bot.torque(True)
    return bot


def test_position_mapping_round_trip(monkeypatch):
    # rad_to_position 은 Robot.joint_radians() 의 거꾸로여야 한다
    bot = bot_at(HOVER, monkeypatch)
    assert np.allclose(current_q(bot)[:4], HOVER[:4], atol=0.2)


def test_down_pose_pitch_is_minus_90():
    _, pitch = tip_and_pitch(DOWN)
    assert abs(math.degrees(pitch) + 90) < 1


@pytest.mark.parametrize("d", [(0.01, 0, 0), (0, 0.01, 0), (0, 0, 0.02), (-0.01, -0.01, 0.01)])
def test_solve_moves_tip_and_keeps_pitch(d):
    p0, pitch = tip_and_pitch(HOVER)
    q = solve(p0 + np.array(d), pitch, HOVER)
    p1, pitch1 = tip_and_pitch(q)
    assert np.linalg.norm(p1 - (p0 + np.array(d))) < 0.0006
    assert abs(math.degrees(pitch1 - pitch)) < 0.6


def test_unreachable_far_target():
    p0, pitch = tip_and_pitch(HOVER)
    with pytest.raises(Unreachable):
        solve(p0 + np.array([0.5, 0, 0]), pitch, HOVER)


def test_jogger_rejects_big_step(monkeypatch):
    jog = Jogger(bot_at(HOVER, monkeypatch))
    with pytest.raises(Unreachable):
        jog.plan(dx=0.05)


def test_jogger_execute_on_fake_arm(monkeypatch):
    bot = bot_at(HOVER, monkeypatch)
    jog = Jogger(bot)
    start = jog.tip()
    plan = jog.plan(dx=0.01, dz=-0.01)
    assert set(plan.positions) == {1, 2, 3, 4}                    # 손목 회전 · 그리퍼는 건드리지 않는다
    arrived = jog.execute(plan)
    assert np.linalg.norm(arrived - (start + [0.01, 0, -0.01])) < 0.002   # 서보 1틱 ≈ 0.09° 라 mm 단위 오차
    assert abs(math.degrees(tip_and_pitch(current_q(bot))[1] - jog.pitch)) < 1
