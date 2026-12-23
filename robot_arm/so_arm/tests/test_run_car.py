"""run.py 의 차 지켜보기 (watch_car) · 결과 보내기 (report) 시험 — 가짜 카메라 · 가짜 YOLO · 가짜 차 연결"""
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).parent.parent / "mission"))
import basket  # noqa: E402
import common  # noqa: E402
import run  # noqa: E402
from detector import Det  # noqa: E402


class Cam:
    def read(self):
        return True, np.zeros((720, 1280, 3), np.uint8)


class ScriptedYolo:
    """화면마다 정해 둔 것을 찾은 척: 'none' · 'car' · ('basket', cx, cy)"""
    def __init__(self, script):
        self.script = list(script)

    def __call__(self, frame):
        step = self.script.pop(0) if self.script else self.last
        self.last = step
        if step == "none":
            return []
        if step == "car":
            return [Det("car", 0.9, 100, 360, (0, 200, 200, 300))]
        _, cx, cy = step
        return [Det("car", 0.9, cx, cy, (int(cx) - 200, int(cy) - 150, 400, 300)),
                Det("basket", 0.8, cx, cy, (int(cx) - 60, int(cy) - 45, 120, 90))]

    @staticmethod
    def best(found, name):
        return next((d for d in found if d.name == name), None)


class Link:
    def __init__(self):
        self.calls = []

    def slow(self):
        self.calls.append("slow")

    def stop(self):
        self.calls.append("stop")

    def go(self):
        self.calls.append("go")

    def fail(self):
        self.calls.append("fail")


@pytest.fixture
def setup(monkeypatch, tmp_path):
    monkeypatch.setattr(common, "SETTINGS_FILE", tmp_path / "mission.json")
    monkeypatch.setattr(basket.time, "sleep", lambda s: None)
    common.save_settings(car_stop_zone=[540, 260, 200, 200])        # 화면 가운데 근처
    yield
    basket.set_detector("unset")


def test_car_seen_then_basket_in_zone_stops_without_slow(setup):
    """기본: slow 없이, 바구니가 정지 구역에 처음 보인 장에서 바로 stop (2026-11-11: 팔 카메라 범위가 짧아 slow 는 소용없음)"""
    basket.set_detector(ScriptedYolo(["none", "none", "car", "car", "car",
                                      ("basket", 300, 360),          # 바구니가 보이지만 아직 구역 밖
                                      ("basket", 600, 360), ("basket", 640, 360)]))   # 구역 안
    link = Link()
    assert run.watch_car(Cam(), link)
    assert link.calls == ["stop"]


def test_car_slow_setting_sends_slow_once(setup):
    """data/mission.json 의 car_slow: true 면 차가 처음 보일 때 slow 한 번 → 구역 안에서 stop"""
    common.save_settings(car_slow=True)
    basket.set_detector(ScriptedYolo(["none", "car", "car", ("basket", 300, 360), ("basket", 600, 360)]))
    link = Link()
    assert run.watch_car(Cam(), link)
    assert link.calls == ["slow", "stop"]


def test_one_frame_in_zone_is_enough(setup):
    """2026-11-11 실물: 2장 연속을 기다리는 사이 차가 구역을 지나감 → 1장이면 바로 stop"""
    basket.set_detector(ScriptedYolo([("basket", 100, 360), ("basket", 640, 360)] + ["none"] * 5))
    link = Link()
    assert run.watch_car(Cam(), link, timeout=1)
    assert link.calls == ["stop"]


def test_default_zone_is_middle_third(setup):
    common.save_settings(car_stop_zone=None)
    assert basket.get_zone((720, 1280, 3)) == (426, 240, 426, 240)
    assert basket.in_zone(basket.get_zone((720, 1280, 3)), 640, 360)
    assert not basket.in_zone(basket.get_zone((720, 1280, 3)), 100, 360)


@pytest.mark.parametrize("result,word", [("done", "go"), ("fail", "fail"), ("no_color", "fail")])
def test_report_sends_go_or_fail(result, word):
    link = Link()
    run.report(link, result, "red", 1)
    assert link.calls == [word]


def test_fake_car_link_when_no_ros(setup, capsys):
    """--no-car · ROS2 없는 PC: CarLink 가 화면에만 찍는다 (run.py 가 그대로 돈다)"""
    from car_link import CarLink
    link = CarLink(use_ros=False)
    run.report(link, "done")
    assert link.sent[-1] == "go"
    assert "가짜 모드" in capsys.readouterr().out


def test_released_ratio_handles_same_color_ball_already_in_basket():
    """바구니에 같은 색 공이 있어 놓은 뒤에도 절반쯤 남는다 (11-16 시연 92714 → 46612). 공이 끼면 거의 그대로"""
    assert run.released(92714, 46612)                            # 50% → 떨어짐 (예전 기준 40% 였으면 놓침)
    assert not run.released(90000, 85000)                        # 94% → 그리퍼에 낀 것
    assert not run.released(3000, 0)                             # 놓기 전에 든 공이 안 보임 → 모름
    assert not run.released(92714, 46612, ratio=0.4)             # mission.json release_ratio 로 바꿀 수 있음
