"""부드러운 가감속 · 핸들 (2026-11-16 웹 0.4: 말 타듯 출렁임, 모서리 빠져나오며 반대로 확 꺾음)"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from self_driving.speed_guard import Smoother


def run_speed(sm, target, t0, sec, dt=0.05):
    v, t = None, t0
    while t < t0 + sec - 1e-9:
        t += dt
        v = sm.speed(target, t)
    return v, t


def test_start_ramps_up_to_0_4_in_about_half_a_second():
    sm = Smoother(accel=0.8, decel=1.0)
    sm.speed(0.4, 0.0)                              # 첫 화면: 아직 0
    v, t = run_speed(sm, 0.4, 0.0, 0.25)
    assert 0.15 < v < 0.25                          # 0.25초 뒤 약 0.2
    v, t = run_speed(sm, 0.4, t, 0.3)
    assert abs(v - 0.4) < 1e-9                      # 0.5초 남짓이면 0.4


def test_stop_is_immediate():
    sm = Smoother(accel=0.8, decel=1.0)
    run_speed(sm, 0.4, 0.0, 1.0)
    assert sm.speed(0.0, 1.05) == 0.0               # 정지는 바로 → 정지 위치 그대로


def test_slow_down_before_crosswalk_is_gradual_but_quick():
    sm = Smoother(accel=0.8, decel=1.0)
    v, t = run_speed(sm, 0.4, 0.0, 1.0)
    v1 = sm.speed(0.25, t + 0.05)
    assert 0.25 < v1 < 0.4                          # 한 번에 0.25 로 뚝 떨어지지 않음
    v2, _ = run_speed(sm, 0.25, t + 0.05, 0.2)
    assert abs(v2 - 0.25) < 1e-9                    # 0.15초쯤이면 0.25


def test_off_means_like_before():
    sm = Smoother(accel=0, decel=0, steer_alpha=0)
    sm.speed(0.4, 0.0)
    assert sm.speed(0.4, 0.05) == 0.4
    assert sm.steer(0.3, True) == 0.3


def test_steer_follows_half_way_on_lane_and_restarts_from_zero_after_corner():
    sm = Smoother(steer_alpha=0.5)
    assert sm.steer(-1.2, False) == -1.2            # 모서리 꺾기는 그대로
    z1 = sm.steer(0.3, True)                        # 모서리 끝 → 노란선 PID 가 반대로 최대
    assert abs(z1 - 0.15) < 1e-9                    # -1.2 가 아니라 0 에서 절반만 → 반대로 확 꺾지 않음
    z2 = sm.steer(0.3, True)
    assert abs(z2 - 0.225) < 1e-9


def test_steer_flip_flop_is_damped():
    sm = Smoother(steer_alpha=0.5)
    out = [sm.steer(z, True) for z in (0.3, -0.3, 0.3, -0.3)]
    assert max(abs(z) for z in out) < 0.2           # 좌우로 0.3 씩 뒤집혀도 바퀴 명령은 작게


def test_reset_after_stop_ramps_again():
    sm = Smoother(accel=0.8)
    run_speed(sm, 0.4, 0.0, 1.0)
    sm.reset()                                      # 횡단보도 정지 · 노란선 놓침
    sm.speed(0.4, 5.0)
    assert sm.speed(0.4, 5.05) < 0.1                # 다시 천천히 출발


def test_corner_brake_drops_speed_at_once():
    """2026-11-16 0.6 주행: 모서리 들어갈 때 0.6 → 0.3 을 천천히 줄이면 0.5 로 꺾어 크게 돎 → 바로 0.3"""
    sm = Smoother(accel=0.8, decel=1.0)
    run_speed(sm, 0.6, 0.0, 2.0)
    assert sm.speed(0.3, 2.05) > 0.5                # 보통은 천천히
    sm2 = Smoother(accel=0.8, decel=1.0)
    run_speed(sm2, 0.6, 0.0, 2.0)
    assert sm2.speed(0.3, 2.05, brake=True) == 0.3  # 모서리면 바로
    assert sm2.speed(0.6, 2.10, brake=True) < 0.4   # 올릴 때는 brake 여도 천천히
