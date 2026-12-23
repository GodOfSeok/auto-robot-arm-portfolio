"""관문 판단(GateLogic) 시험 — ROS2 없이 노트북에서:  cd common/arm_gate && python -m pytest -q test"""
import ast
import json
import sys
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PKG))
from arm_gate.gate import HOLD, PASS, SLOW, GateLogic  # noqa: E402

REPO = PKG.parent.parent
CAR_LINK = REPO / "robot_arm" / "so_arm" / "config" / "car_link.json"


@pytest.fixture
def g():
    return GateLogic(slow_speed=0.1, safety_sec=60, slow_timeout=15, settle_sec=0.3)


def test_pass_by_default(g):
    assert g.mode == PASS
    assert g.filter(0.3, 0.0, 0.5) == (0.3, 0.0, 0.5)
    assert g.car_state(0) == "moving"


def test_stop_holds_and_reports_stopped_after_settle(g):
    assert "정지" in g.on_command("stop", 10.0)
    assert g.filter(0.3, 0.0, 0.5) is None              # 자율주행 명령은 바퀴로 안 감
    assert g.holding()
    assert g.car_state(10.1) == "moving"                 # 아직 미끄러지는 중
    assert g.car_state(10.4) == "stopped"


def test_repeated_stop_keeps_first_time(g):
    g.on_command("stop", 10.0)
    assert g.on_command("stop", 10.2) is None
    assert g.since == 10.0                               # 안전장치 시간이 반복 신호로 늘어나지 않게


def test_go_and_fail_release(g):
    for word in ("go", "fail"):
        g.on_command("stop", 0.0)
        assert "통과" in g.on_command(word, 5.0)
        assert g.mode == PASS
        assert g.filter(0.3, 0.0, 0.0) == (0.3, 0.0, 0.0)


def test_slow_scales_speed_keeping_path_shape(g):
    g.on_command("slow", 0.0)
    x, y, z = g.filter(0.3, 0.0, 0.6)
    assert x == pytest.approx(0.1) and z == pytest.approx(0.2)   # 같은 비율 (1/3)
    assert g.filter(0.05, 0.0, 0.1) == (0.05, 0.0, 0.1)          # 이미 느리면 그대로


def test_slow_handles_sideways_move(g):
    g.on_command("slow", 0.0)
    x, y, _ = g.filter(0.0, -0.2, 0.0)                           # 메카넘 옆걸음
    assert y == pytest.approx(-0.1)


def test_late_slow_does_not_undo_stop(g):
    g.on_command("stop", 0.0)
    assert g.on_command("slow", 0.1) is None
    assert g.mode == HOLD


def test_safety_timer(g):
    g.on_command("stop", 0.0)
    assert g.tick(30.0) is None
    assert "안전장치" in g.tick(61.0)
    assert g.mode == PASS


def test_slow_timeout(g):
    g.on_command("slow", 0.0)
    assert "다시 통과" in g.tick(16.0)
    assert g.mode == PASS


def test_unknown_word_ignored(g):
    assert "모르는 신호" in g.on_command("hurry", 0.0)
    assert g.mode == PASS


def test_go_while_passing_is_quiet(g):
    assert g.on_command("go", 0.0) is None


def test_defaults_match_car_link_json():
    """관문의 기본 글자 · 토픽 = 팔 쪽 약속(config/car_link.json). 한쪽만 바꾸면 여기서 걸린다
    (팔 쪽 PR 이 아직 안 합쳐져 car_link.json 이 없으면 건너뜀)"""
    if not CAR_LINK.exists():
        pytest.skip("robot_arm/so_arm/config/car_link.json 없음 (팔 쪽 PR 합쳐진 뒤 확인)")
    a = json.loads(CAR_LINK.read_text(encoding="utf-8"))["A"]
    assert set(GateLogic().word_of) == set(a["words"].values())
    src = (PKG / "arm_gate" / "gate.py").read_text(encoding="utf-8")
    assert f'"command_topic": "{a["command_topic"]}"' in src
    assert f'"state_topic": "{a["state_topic"]}"' in src
    assert {"stopped", "moving"} == set(a["car_states"].values())


def test_launch_files_parse():
    for f in [PKG / "launch" / "self_driving_with_arm.launch.py",
              REPO / "mobile_robot" / "self_driving" / "launch" / "self_driving.launch.py"]:
        ast.parse(f.read_text(encoding="utf-8"))


def test_safe_publish_after_ctrl_c():
    """Ctrl+C 로 ROS2 통신이 먼저 닫힌 뒤 마지막 '정지' 를 보내도 오류로 죽지 않는다 (차 Pi 실물에서 난 오류)"""
    from types import SimpleNamespace

    from arm_gate.gate import safe_publish
    sent = []

    class Pub:
        def publish(self, msg):
            sent.append(msg)

    class DeadPub:
        def publish(self, msg):
            raise RuntimeError("Failed to publish: publisher's context is invalid")

    assert safe_publish(SimpleNamespace(ok=lambda: True), Pub(), "stop") is True and sent == ["stop"]
    assert safe_publish(SimpleNamespace(ok=lambda: False), Pub(), "stop") is False and sent == ["stop"]
    assert safe_publish(SimpleNamespace(ok=lambda: True), DeadPub(), "stop") is False


def test_init_keeps_context_on_ctrl_c(monkeypatch):
    """Humble 의 rclpy 면 Ctrl+C 에 통신을 먼저 닫지 않는 옵션으로 시작, 옛 rclpy 면 그냥 시작"""
    import sys
    import types

    from arm_gate.gate import init_keep_context
    calls = []
    new = types.SimpleNamespace(init=lambda **kw: calls.append(kw))
    monkeypatch.setitem(sys.modules, "rclpy.signals",
                        types.SimpleNamespace(SignalHandlerOptions=types.SimpleNamespace(NO="NO")))
    assert init_keep_context(new) is True and calls == [{"signal_handler_options": "NO"}]

    calls.clear()

    def old_init(**kw):
        if kw:
            raise TypeError("unexpected keyword")
        calls.append("plain")
    assert init_keep_context(types.SimpleNamespace(init=old_init)) is False and calls == ["plain"]


# ── 조종판(web_ui) 에 보여 줄 관문 상태 /arm_gate/status ─────────────────────
def test_status_pass(g):
    s = g.status(5.0)
    assert s["mode"] == PASS and s["for"] is None and s["left"] is None and s["car_state"] == "moving"


def test_status_hold_counts_down_safety(g):
    g.on_command("stop", 10.0)
    s = g.status(25.0)
    assert s["mode"] == HOLD and s["for"] == 15.0 and s["left"] == 45.0 and s["car_state"] == "stopped"


def test_status_slow_counts_down_timeout(g):
    g.on_command("slow", 0.0)
    s = g.status(4.0)
    assert s["mode"] == SLOW and s["left"] == 11.0 and s["slow_speed"] == 0.1


def test_status_json_speeds_and_stale(g):
    from arm_gate.gate import status_json
    g.on_command("stop", 0.0)
    j = json.loads(status_json(g, 2.0, last_in=(0.2, 0.0, -0.31234, 1.9), last_out=(0.0, 0.0, 0.0, 1.95)))
    assert j["mode"] == HOLD and j["in"] == [0.2, 0.0, -0.312] and j["out"] == [0.0, 0.0, 0.0]
    j = json.loads(status_json(g, 5.0, last_in=(0.2, 0.0, 0.0, 1.9), last_out=None))
    assert j["in"] is None and j["out"] is None          # 1초 넘게 안 옴 = 자율주행 꺼짐 등
