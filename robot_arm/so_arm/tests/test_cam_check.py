"""scripts/cam_check.py 시험 — 가상 팔 + '손끝 위치로 공 자리를 계산하는' 가짜 카메라"""
import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("cv2")
from soarm.cartesian import Jogger  # noqa: E402
from tests.test_cartesian import HOVER, bot_at  # noqa: E402

spec = importlib.util.spec_from_file_location("cam_check", Path(__file__).parent.parent / "scripts" / "cam_check.py")
cam_check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cam_check)


@pytest.fixture(autouse=True)
def instant_servos(monkeypatch):
    """가상 서보가 속도 레지스터대로 '시간에 따라' 움직이면, 컴퓨터가 바쁠 때 도착 전에 재서 가끔 실패한다
    → 속도를 쓰지 않게 해 바로 도착시킨다 (이 시험은 움직이는 시간이 아니라 위치 계산을 본다)"""
    import soarm.robot as rb
    monkeypatch.setattr(rb.Robot, "_set_speed", lambda self, sid, speed: None)


def fake_camera(jog, px_per_mm=4.0, slant=0.0):
    """아래를 보는 카메라 흉내: 공(책상 위 고정)이 화면에서 손끝과 반대로 움직인다.
    slant: 높이 1 mm 마다 공이 옆으로 밀리는 픽셀 (그리퍼가 비스듬히 오르내리는 경우)"""
    p0 = jog.tip() * 1000

    def look():
        p = jog.tip() * 1000 - p0
        scale = 1 / (1 + p[2] / 100)                            # 높을수록 작게 · 덜 움직이게
        cx = 320 - px_per_mm * scale * p[1] + slant * p[2]
        cy = 240 - px_per_mm * scale * p[0]
        return np.array([cx, cy, 30 * scale])
    return look


def test_good_arm_passes(monkeypatch):
    jog = Jogger(bot_at(HOVER, monkeypatch))
    res = cam_check.run_moves(jog, fake_camera(jog), settle=0, log=lambda *_: None)
    checks, per_cm = cam_check.evaluate(res)
    assert all(ok for ok, _ in checks), checks
    assert abs(abs(per_cm["x"][1]) - 40) < 3                     # 4 px/mm → 1 cm = 40 px
    assert abs(abs(per_cm["y"][0]) - 40) < 3


def test_slanted_z_fails(monkeypatch):
    jog = Jogger(bot_at(HOVER, monkeypatch))
    res = cam_check.run_moves(jog, fake_camera(jog, slant=2.0), settle=0, log=lambda *_: None)
    checks, _ = cam_check.evaluate(res)
    failed = [text for ok, text in checks if not ok]
    assert any("위아래" in t for t in failed), checks


def test_mixed_axes_fail():
    # 앞뒤와 좌우가 화면에서 같은 방향 → 방향이 섞였다
    res = {"x": {"plus": (20, 0, 0), "minus": (-20, 0, 0), "back": 1},
           "y": {"plus": (19, 3, 0), "minus": (-19, -3, 0), "back": 1},
           "z": {"plus": (0, 0, -2), "minus": (0, 0, 2), "back": 1}}
    checks, _ = cam_check.evaluate(res)
    assert not all(ok for ok, _ in checks)
    assert any("°" in t and not ok for ok, t in checks)


def test_angle_is_90_for_perpendicular():
    res = {"x": {"plus": (0, -40, 0), "minus": (0, 40, 0), "back": 0},
           "y": {"plus": (-40, 0, 0), "minus": (40, 0, 0), "back": 0},
           "z": {"plus": (1, 0, -3), "minus": (-1, 0, 3), "back": 0}}
    checks, per_cm = cam_check.evaluate(res)
    assert all(ok for ok, _ in checks), checks
    assert per_cm == {"x": [0.0, -40.0], "y": [-40.0, 0.0], "z": [1.0, 0.0]}
    assert math.isclose(np.hypot(*per_cm["x"]), 40)
