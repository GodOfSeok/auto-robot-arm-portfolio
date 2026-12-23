"""mission/car_link.py 시험 — 가짜 ROS2(rclpy)로 차가 대답하는 상황까지 (실물 · ROS2 없이)"""
import sys
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "mission"))
import car_link  # noqa: E402


# ── 가짜 ROS2 ────────────────────────────────────────────────────────────
class FakeRos:
    """rclpy 대신. 팔이 보낸 글자를 모으고, car(글자) 함수로 차의 대답을 흉내 낸다"""

    def __init__(self, car=None):
        self.car = car                    # 팔이 보낸 글자 → 차가 /car/state 로 답할 글자 (None 이면 무응답)
        self.published = []               # (토픽, 글자)
        self.subs = {}                    # 토픽 → 콜백
        self.inbox = []                   # 아직 전달 안 한 (토픽, 글자)
        self.state_publishers = 1         # /car/state 를 보내는 쪽(차) 수. 0 = 차 팀이 아직 안 만듦
        self._ok = False

    def module(self):
        ros = self

        class Pub:
            def __init__(self, topic):
                self.topic = topic

            def publish(self, msg):
                ros.published.append((self.topic, msg.data))
                answer = ros.car(msg.data) if ros.car else None
                if answer:
                    ros.inbox.append(("/car/state", answer))

        class Node:
            def create_publisher(self, _type, topic, _qos):
                return Pub(topic)

            def create_subscription(self, _type, topic, cb, _qos):
                ros.subs[topic] = cb

            def count_publishers(self, topic):
                return ros.state_publishers if topic == "/car/state" else 0

            def destroy_node(self):
                pass

        def spin_once(node, timeout_sec=0.0):
            while ros.inbox:
                topic, text = ros.inbox.pop(0)
                if topic in ros.subs:
                    ros.subs[topic](types.SimpleNamespace(data=text))

        def init():
            ros._ok = True

        def shutdown():
            ros._ok = False

        return types.SimpleNamespace(ok=lambda: ros._ok, init=init, shutdown=shutdown,
                                     create_node=lambda name: Node(), spin_once=spin_once)


@pytest.fixture
def ros(monkeypatch):
    fake = FakeRos()
    monkeypatch.setitem(sys.modules, "rclpy", fake.module())
    monkeypatch.setitem(sys.modules, "std_msgs", types.SimpleNamespace())
    monkeypatch.setitem(sys.modules, "std_msgs.msg",
                       types.SimpleNamespace(String=lambda data="": types.SimpleNamespace(data=data)))
    monkeypatch.setenv("ROS_DOMAIN_ID", "1")
    monkeypatch.setattr(car_link.time, "sleep", lambda s: None)
    return fake


def cfg(plan="A", **over):
    c = car_link.load_config()
    c.update({"plan": plan, "interval": 0.0, "ack_timeout": 0.05, **over})
    return c


def polite_car(text):
    """신호를 받으면 바로 대답하는 차"""
    return {"stop": "stopped", "go": "moving", "fail": "moving"}.get(text)


# ── 설정 파일 ─────────────────────────────────────────────────────────────
def test_config_matches_interface_doc():
    c = car_link.load_config()
    assert c["plan"] == "A"
    assert c["A"]["command_topic"] == "/arm/command" and c["A"]["state_topic"] == "/car/state"
    assert set(c["A"]["words"]) == set(car_link.WORDS)
    assert c["B"]["words"] == {"go": "done", "fail": "fail"}


def test_bad_plan_is_rejected():
    with pytest.raises(ValueError):
        car_link.CarLink(cfg(plan="C"), use_ros=False)


# ── 계획 A ────────────────────────────────────────────────────────────────
def test_stop_waits_for_car_answer(ros):
    ros.car = polite_car
    link = car_link.CarLink(cfg())
    assert link.stop() is True
    assert link.car_state == "stopped"
    assert ros.published == [("/arm/command", "stop")] * 3      # 대답이 와도 최소 3번은 보낸다


def test_stop_without_answer_keeps_sending_then_gives_up(ros):
    link = car_link.CarLink(cfg())                                # 차가 대답 안 함
    assert link.stop() is False
    assert len(ros.published) >= 3
    assert all(p == ("/arm/command", "stop") for p in ros.published)


def test_no_car_state_topic_means_no_waiting(ros):
    """차 팀이 /car/state 를 아직 안 만들었으면 대답을 기다리지 않고 3번만 보낸다 (매번 2초 늦어짐 방지)"""
    ros.state_publishers = 0
    link = car_link.CarLink(cfg(ack_timeout=30.0))                # 기다리면 시험이 30초 걸린다
    t0 = car_link.time.time()
    assert link.stop() is False
    assert car_link.time.time() - t0 < 5
    assert ros.published == [("/arm/command", "stop")] * 3


def test_waits_again_once_car_has_answered(ros):
    """한 번이라도 차의 대답을 받았으면, 그 뒤엔 (토픽 수가 잠깐 0으로 보여도) 대답을 기다린다"""
    ros.car = polite_car
    link = car_link.CarLink(cfg())
    assert link.stop() is True
    ros.state_publishers = 0
    assert link.go() is True


def test_go_and_fail_expect_moving(ros):
    ros.car = polite_car
    link = car_link.CarLink(cfg())
    assert link.go() is True and link.car_state == "moving"
    assert link.fail() is True
    assert [t for _, t in ros.published] == ["go"] * 3 + ["fail"] * 3


def test_slow_does_not_wait_for_answer(ros):
    link = car_link.CarLink(cfg())
    assert link.slow() is False
    assert ros.published == [("/arm/command", "slow")] * 3


def test_old_car_state_does_not_count(ros):
    """예전에 받은 'stopped' 로 착각하지 않게, 보낼 때마다 상태를 지우고 새 대답을 기다린다"""
    link = car_link.CarLink(cfg())
    link.car_state = "stopped"
    assert link.stop() is False


def test_unknown_word_is_rejected(ros):
    link = car_link.CarLink(cfg())
    with pytest.raises(ValueError):
        link.send("hurry")


def test_warns_when_domain_id_differs(ros, monkeypatch, capsys):
    monkeypatch.setenv("ROS_DOMAIN_ID", "7")
    car_link.CarLink(cfg())
    assert "ROS_DOMAIN_ID=7" in capsys.readouterr().out


def test_domain_id_01_counts_as_1(ros, monkeypatch, capsys):
    monkeypatch.setenv("ROS_DOMAIN_ID", "01")                     # 차 도커 설정이 01
    car_link.CarLink(cfg())
    assert "ROS_DOMAIN_ID" not in capsys.readouterr().out


# ── 계획 B ────────────────────────────────────────────────────────────────
def test_plan_b_sends_done_and_skips_stop(ros):
    link = car_link.CarLink(cfg(plan="B"))
    assert link.stop() is False and link.slow() is False         # 계획 B 에서는 안 보냄
    link.go()
    link.fail()
    assert [t for _, t in ros.published] == ["done"] * 3 + ["fail"] * 3
    assert {topic for topic, _ in ros.published} == {"/delivery/result"}


def test_plan_b_arrived(ros):
    link = car_link.CarLink(cfg(plan="B"))
    assert link.arrived() is False
    ros.inbox.append(("/delivery/arrived", "arrived"))
    assert link.arrived() is True
    assert link.arrived() is False                                # 한 번 읽으면 지워짐


# ── 가짜 모드 (ROS2 없음) ─────────────────────────────────────────────────
def test_fake_mode_without_ros(monkeypatch, capsys):
    monkeypatch.setattr(car_link.time, "sleep", lambda s: None)
    link = car_link.CarLink(cfg(), use_ros=False)
    assert link.stop() is False
    assert link.go() is False
    assert link.sent == ["stop"] * 3 + ["go"] * 3
    assert "가짜 모드" in capsys.readouterr().out
    link.close()


def test_missing_rclpy_falls_back_to_fake(monkeypatch, capsys):
    monkeypatch.setitem(sys.modules, "rclpy", None)               # import rclpy → ImportError
    link = car_link.CarLink(cfg())
    assert link.node is None
    out = capsys.readouterr().out
    assert "rclpy" in out and "가짜 모드" in out


# ── 차 web_ui 반반 화면 (팔 카메라 · 단계) ─────────────────────────────────
@pytest.fixture
def ros_view(ros, monkeypatch):
    class CompressedImage:
        def __init__(self):
            self.format, self.data = "", b""
    monkeypatch.setitem(sys.modules, "sensor_msgs", types.SimpleNamespace())
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg", types.SimpleNamespace(CompressedImage=CompressedImage))
    return ros


def test_phase_is_sent_once_per_change(ros_view):
    link = car_link.CarLink(cfg())
    for p in ("watch", "watch", "read", "read", "pick"):
        link.phase(p)
    assert [t for topic, t in ros_view.published if topic == "/arm/phase"] == ["watch", "read", "pick"]


def test_view_sends_small_jpeg_at_most_fps(ros_view, monkeypatch):
    np = pytest.importorskip("numpy")
    cv2 = pytest.importorskip("cv2")
    link = car_link.CarLink(cfg())
    now = [100.0]
    monkeypatch.setattr(car_link.time, "time", lambda: now[0])
    frame = np.zeros((720, 1280, 3), np.uint8)
    link.view(frame)
    link.view(frame)                      # 같은 순간 → 건너뜀 (5장/초)
    now[0] += 0.25
    link.view(frame)
    jpgs = [d for topic, d in ros_view.published if topic == "/arm/view/compressed"]
    assert len(jpgs) == 2
    img = cv2.imdecode(np.frombuffer(jpgs[0], np.uint8), cv2.IMREAD_COLOR)
    assert img.shape[1] == 480            # 작게 줄여서 보냄


def test_view_and_phase_do_nothing_without_ros():
    link = car_link.CarLink(cfg(), use_ros=False)
    link.phase("watch")
    link.view(None)                       # 오류 없이 그냥 지나감
