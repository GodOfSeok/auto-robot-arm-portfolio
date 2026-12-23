"""scripts/arm_view.py 시험 — 카메라 · ROS2 없이 화면 글자 부분만"""
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).parent.parent / "scripts"))
sys.path.insert(0, str(Path(__file__).parent.parent / "mission"))
import arm_view  # noqa: E402
from detector import Det  # noqa: E402


def test_label_lists_found_things():
    found = [Det("car", 0.91, 10, 10, (0, 0, 20, 20)), Det("basket", 0.5, 5, 5, (0, 0, 10, 10))]
    assert arm_view.label(found) == "car 0.91  basket 0.50"
    assert arm_view.label([]) == "nothing"


def test_stamp_draws_black_bar_on_top():
    img = np.full((120, 200, 3), 255, np.uint8)
    arm_view.stamp(img, "ARM VIEW")
    assert img[30, 199].tolist() == [0, 0, 0]          # 위쪽 띠는 검정
    assert img[100, 100].tolist() == [255, 255, 255]   # 아래는 그대로


def test_load_view_defaults_when_missing(tmp_path):
    view, domain = arm_view.load_view(tmp_path / "nope.json")
    assert view == arm_view.VIEW_DEFAULTS and domain == "1"


def test_load_view_reads_car_link_json():
    """팀 약속 파일(config/car_link.json) 의 view 를 그대로 씀 → 조종판이 받는 토픽과 같음"""
    view, domain = arm_view.load_view()
    assert view["image_topic"] == "/arm/view/compressed" and domain == "1"


def test_to_jpeg_shrinks_wide_frames():
    import cv2
    big = np.zeros((720, 1280, 3), np.uint8)
    img = cv2.imdecode(np.frombuffer(arm_view.to_jpeg(big, 480), np.uint8), cv2.IMREAD_COLOR)
    assert img.shape[:2] == (270, 480)
    small = np.zeros((100, 200, 3), np.uint8)
    img = cv2.imdecode(np.frombuffer(arm_view.to_jpeg(small, 480), np.uint8), cv2.IMREAD_COLOR)
    assert img.shape[:2] == (100, 200)                # 이미 작으면 그대로


def test_view_sender_publishes_jpeg_without_car_link(monkeypatch):
    """팔 Pi 에 옛 car_link.py (view 없음) 가 있어도 되게: CarLink 없이 직접 보냄"""
    import types
    sent = []

    class Pub:
        def publish(self, msg):
            sent.append(msg)

    class Node:
        def create_publisher(self, typ, topic, depth):
            self.topic = topic
            return Pub()

        def destroy_node(self):
            pass

    node = Node()
    fake_rclpy = types.SimpleNamespace(ok=lambda: True, init=lambda: None, create_node=lambda name: node,
                                       shutdown=lambda: None)
    Msg = type("CompressedImage", (), {})
    monkeypatch.setitem(sys.modules, "rclpy", fake_rclpy)
    monkeypatch.setitem(sys.modules, "sensor_msgs", types.SimpleNamespace())
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", types.SimpleNamespace(CompressedImage=Msg))
    s = arm_view.ViewSender(dict(arm_view.VIEW_DEFAULTS))
    assert node.topic == "/arm/view/compressed"
    assert s.send(np.zeros((360, 640, 3), np.uint8))
    assert sent[0].format == "jpeg" and bytes(sent[0].data[:2]) == b"\xff\xd8"   # jpeg 시작 표시


class PoseBot:
    """자세 이름 · 간 순서만 기록하는 가짜 팔"""
    def __init__(self, names):
        self.names, self.went = names, []

    def poses(self):
        return {n: {} for n in self.names}

    def go_pose(self, name, speed=None, **kw):
        self.went.append(name)


def test_go_home_old_common_goes_up_then_wait(monkeypatch):
    """팔 Pi 의 common.py 가 옛 버전(go_wait 없음)이어도 기본 자세로: 안전한 up 을 거쳐 wait"""
    import common
    monkeypatch.delattr(common, "go_wait", raising=False)
    bot = PoseBot(["up", "wait"])
    assert arm_view.go_home(bot) is True
    assert bot.went == ["up", "wait"]


def test_go_home_without_wait_pose_does_nothing(monkeypatch):
    import common
    monkeypatch.delattr(common, "go_wait", raising=False)
    bot = PoseBot(["up"])
    assert arm_view.go_home(bot) is False and bot.went == []


def test_go_home_uses_mission_go_wait(monkeypatch):
    """새 common.py 면 run.py 와 같은 go_wait 를 그대로 씀"""
    import common
    called = []
    monkeypatch.setattr(common, "go_wait", lambda bot, speed=None: called.append(speed), raising=False)
    assert arm_view.go_home(PoseBot(["wait"])) is True and called == [200]
