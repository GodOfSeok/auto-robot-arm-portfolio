"""모서리를 핸들 돌리듯 연속으로 (corner_mode:=smooth) — 02:54 첫 모서리처럼 끊겨서 노란선 놓치는 일 막기"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from self_driving.speed_guard import SmoothCorner


def feed(sc, xs, t0=0.0, dt=0.066):
    out, t = [], t0
    for x in xs:
        t += dt
        out.append(sc.update(x, t))
    return out, t


def test_starts_right_away_and_ramps_up_instead_of_jumping():
    sc = SmoothCorner(max_rate=1.2, ramp_sec=0.2)
    assert sc.update(160, 0.0) is None                   # 아직 모서리 아님 → 노란선 PID
    out, _ = feed(sc, [180, 180, 180, 180])
    assert out[0] is not None and -0.6 < out[0] < 0      # 넘자마자 시작, 한 번에 최대로 안 감
    assert out[0] > out[1] >= out[2]                      # 점점 세게 (0.2초에 걸쳐)
    assert abs(out[3] - out[2]) < 1e-9                     # 목표(170 을 10px 넘음 → 최대의 약 58%)에서 멈춤


def test_more_beyond_threshold_turns_harder():
    a, b = SmoothCorner(max_rate=1.2, ramp_sec=0), SmoothCorner(max_rate=1.2, ramp_sec=0)
    za = a.update(175, 0.0)
    zb = b.update(230, 0.0)
    assert za > zb                                        # 230(멀리 넘음)이 더 세게 오른쪽(음수)
    assert abs(zb + 1.2) < 1e-9


def test_does_not_flicker_when_one_frame_dips_below_threshold():
    sc = SmoothCorner(max_rate=1.2, ramp_sec=0)
    out, _ = feed(sc, [200, 200, 160, 200, 155, 210])    # 02:54 처럼 한 장씩 170 아래로 튐
    assert all(z is not None and z < 0 for z in out)     # 계속 오른쪽 (예전엔 +0.27 로 반대로 꺾음)


def test_ends_when_line_returns_to_center_and_releases_smoothly():
    sc = SmoothCorner(max_rate=1.2, ramp_sec=0.2)
    out, t = feed(sc, [240] * 10)                         # 170 + 60 넘음 → 최대
    assert abs(out[-1] + 1.2) < 1e-9
    out, t = feed(sc, [140] * 6, t)                      # setpoint 130 + 20 안으로 돌아옴
    assert not sc.active
    assert out[0] is not None and out[0] > -1.2          # 한 번에 0 이 아니라 풀어 가며
    assert out[-1] is None                                # 다 풀리면 노란선 PID 로 넘김


def test_keeps_turning_briefly_when_line_lost_mid_corner():
    sc = SmoothCorner(max_rate=1.2, ramp_sec=0, lost_sec=0.6)
    feed(sc, [220] * 3)
    out, t = feed(sc, [-1] * 5)                           # 약 0.33초 놓침
    assert all(z is not None and z < 0 for z in out)
    out, _ = feed(sc, [-1] * 6, t)                        # 0.6초 넘게 놓침 → 포기
    assert out[-1] is None and not sc.active


def test_not_eligible_means_no_corner():
    sc = SmoothCorner(max_rate=1.2)
    assert sc.update(250, 0.0, eligible=False) is None    # ④ 접근 · ⑤ 진입 직후
    assert not sc.active
