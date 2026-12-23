"""run.py watch_car 시험 — 가짜 카메라 · 가짜 바구니 찾기 · 가짜 차 연결로 (팔 · YOLO · ROS2 없이)

정지 구역에 바구니가 1장만 보여도 바로 stop, 차가 처음 보이면 slow 를 바로 한 번, 들어올 자리를 예측해 미리 stop, 쉬지 않고 계속 봄.
"""
import sys
import types
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mission"))
import run  # noqa: E402

ZONE = (269, 186, 545, 452)


class Cap:
    def __init__(self, n=50):
        self.n = 0
        self.limit = n

    def read(self):
        self.n += 1
        return True, np.zeros((720, 1280, 3), np.uint8)


class Link:
    def __init__(self):
        self.sent = []

    def stop(self):
        self.sent.append("stop")
        return True

    def slow(self):
        self.sent.append("slow")
        return True


def fake_basket(monkeypatch, spots):
    """spots: 화면마다 바구니 가운데 (None = 못 찾음). 다 쓰면 None"""
    it = iter(spots)
    seen = []

    def locate(frame):
        p = next(it, None)
        seen.append(p)
        return None if p is None else {"cx": p[0], "cy": p[1], "box": (0, 0, 10, 10), "score": 0.9, "how": "yolo"}
    monkeypatch.setattr(run.basket, "locate", locate)
    monkeypatch.setattr(run.basket, "get_zone", lambda shape=None: ZONE)
    monkeypatch.setattr(run.basket, "last_detections", lambda: [types.SimpleNamespace(name="car")] if seen and seen[-1] else [])
    monkeypatch.setattr(run.basket, "PACE", 10.0)              # 혹시 쉬면 시험이 오래 걸려 바로 드러남
    return seen


def settings(monkeypatch, **st):
    monkeypatch.setattr(run, "load_settings", lambda: dict(st))


def test_stops_on_first_frame_in_zone(monkeypatch):
    settings(monkeypatch, stop_lead_sec=0)                      # 예측 없이: 지금 자리만
    seen = fake_basket(monkeypatch, [None, (100, 100), (150, 120), (500, 400)])   # 4번째 장에 구역 안
    link = Link()
    assert run.watch_car(Cap(), link, timeout=5) is True
    assert link.sent == ["stop"]                                # 기본: slow 없이 구역 안에서 바로 stop
    assert len(seen) == 4                                       # 구역 안에 처음 보인 그 장에서 바로


def test_slow_off_by_default_and_once_when_on(monkeypatch):
    settings(monkeypatch, car_slow=True)                        # 켰을 때
    fake_basket(monkeypatch, [(100, 100)] * 20)                 # 차 · 바구니는 계속 보이지만 구역 밖 · 멈춰 있음
    link = Link()
    assert run.watch_car(Cap(), link, timeout=0.5) is False
    assert link.sent == ["slow"]                                # 계속 보여도 한 번만
    settings(monkeypatch)                                       # 기본 = 끔
    fake_basket(monkeypatch, [(100, 100)] * 20)
    link = Link()
    run.watch_car(Cap(), link, timeout=0.5)
    assert link.sent == []


class Clock:
    """부를 때마다 0.1초씩 가는 가짜 시계 (예측 시험용)"""
    def __init__(self):
        self.t = 1000.0

    def time(self):
        self.t += 0.1
        return self.t


def test_predicts_and_stops_before_entering_zone(monkeypatch):
    """바구니가 구역 쪽으로 움직이면, 아직 구역 밖이어도 lead 초 뒤 안일 자리면 미리 stop (빠른 차 대비)"""
    settings(monkeypatch, stop_lead_sec=0.5, car_slow=False)
    monkeypatch.setattr(run, "time", types.SimpleNamespace(time=Clock().time, sleep=lambda s: None))
    xs = [100, 140, 180, 220, 260, 300, 340]                    # 구역은 x 269 부터
    seen = fake_basket(monkeypatch, [(x, 400) for x in xs])
    link = Link()
    assert run.watch_car(Cap(), link, timeout=100) is True
    assert link.sent == ["stop"]
    assert seen[-1][0] < ZONE[0]                                # 구역에 들어오기 전 장에서 stop


def test_predict_ignores_jumps_and_gaps():
    assert run.predict(None, (1.0, 100, 100), 0.5) is None
    assert run.predict((0.0, 100, 100), (2.0, 200, 100), 0.5) is None          # 1초 넘게 끊김
    assert run.predict((0.0, 100, 100), (0.1, 900, 100), 0.5) is None          # 0.1초에 800 px = 잘못 찾음
    assert run.predict((0.0, 100, 100), (0.5, 150, 100), 0.5) == (200, 100)
    assert run.predict((0.0, 100, 100), (0.5, 150, 100), 0) is None


def test_does_not_sleep_between_frames(monkeypatch):
    """쉬는 시간(PACE) 없이 계속 본다 → 0.5초에 많은 장"""
    settings(monkeypatch)
    seen = fake_basket(monkeypatch, [None] * 100000)
    run.watch_car(Cap(), Link(), timeout=0.5)
    assert len(seen) > 50


def test_draws_at_most_every_draw_every(monkeypatch):
    settings(monkeypatch)
    fake_basket(monkeypatch, [None] * 100000)
    monkeypatch.setattr(run.basket, "draw_found", lambda frame, f, extra="": frame)
    monkeypatch.setattr(run.basket, "draw_zone", lambda v, zone, active=False: None)
    drawn = []
    run.watch_car(Cap(), Link(), show=drawn.append, timeout=0.5)
    assert 1 <= len(drawn) <= int(0.5 / run.DRAW_EVERY) + 2


def test_stop_frames_is_one():
    assert run.STOP_FRAMES == 1


def test_send_now_publishes_without_waiting():
    """slow 는 대답 · 쉬는 시간 없이 바로 두 번 (지켜보기를 멈추지 않게)"""
    got = []
    link = types.SimpleNamespace(p={"words": {"slow": "slow"}}, _publish=got.append)
    run.send_now(link, "slow")
    assert got == ["slow", "slow"]


def test_grab_raise_defaults_and_settings():
    assert run.grab_raise_m({}, "blue") == 0.0                      # 기본: 가르친 높이 그대로
    assert run.grab_raise_m({}, "red") == 0.0
    assert run.grab_raise_m({"grab_raise_mm": {"blue": 1.5}}, "blue") == 0.0015
    assert run.grab_raise_m({"grab_raise_mm": {"red": -1}}, "red") == -0.001
