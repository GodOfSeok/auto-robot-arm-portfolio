"""관문 자동 점검(selftest) 시험 — 가짜 ROS2 위에서 진짜 GateLogic 과 함께 돌려 본다"""
import builtins
import sys
import time
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from arm_gate import selftest  # noqa: E402
from arm_gate.gate import GateLogic  # noqa: E402


def test_judge():
    assert selftest.judge("pass", 0.2) and not selftest.judge("pass", 0.1)
    assert selftest.judge("slow", 0.1) and not selftest.judge("slow", 0.0) and not selftest.judge("slow", 0.2)
    assert selftest.judge("zero", 0.0) and not selftest.judge("zero", 0.05)
    assert not selftest.judge("pass", None)


class Msg(types.SimpleNamespace):
    pass


def fake_ros(gate_alive=True, broken_slow=False):
    """가짜 rclpy: 관문(진짜 GateLogic)이 같은 '방'에 있는 것처럼 메시지를 이어 준다"""
    logic = GateLogic(slow_speed=0.1, settle_sec=0.3)
    subs = {}

    def deliver(topic, msg):
        if topic in subs:
            subs[topic](msg)

    class Pub:
        def __init__(self, topic):
            self.topic = topic

        def publish(self, msg):
            if not gate_alive:
                return
            now = time.time()
            if self.topic == "/arm/command":
                logic.on_command(msg.data, now)
            elif self.topic == "/arm_gate/cmd_vel_in":
                r = logic.filter(msg.linear.x, 0.0, 0.0)
                if r is not None:
                    x = r[0] if not (broken_slow and logic.mode == "slow") else msg.linear.x
                    deliver("/controller/cmd_vel", Msg(linear=Msg(x=x)))

    class Node:
        def create_publisher(self, _t, topic, _q):
            return Pub(topic)

        def create_subscription(self, _t, topic, cb, _q):
            subs[topic] = cb

        def count_publishers(self, topic):
            return 1 if gate_alive else 0

        def destroy_node(self):
            pass

    def spin_once(node, timeout_sec=0.0):
        if not gate_alive:
            return
        now = time.time()
        logic.tick(now)
        if logic.holding():
            deliver("/controller/cmd_vel", Msg(linear=Msg(x=0.0)))
        deliver("/car/state", Msg(data=logic.car_state(now)))

    state = {"ok": True}
    rclpy = types.SimpleNamespace(init=lambda: None, ok=lambda: state["ok"],
                                  shutdown=lambda: state.update(ok=False),
                                  create_node=lambda name: Node(), spin_once=spin_once)

    def twist():
        return Msg(linear=Msg(x=0.0, y=0.0), angular=Msg(z=0.0))

    mods = {"rclpy": rclpy,
            "geometry_msgs": types.SimpleNamespace(), "geometry_msgs.msg": types.SimpleNamespace(Twist=twist),
            "std_msgs": types.SimpleNamespace(), "std_msgs.msg": types.SimpleNamespace(String=lambda data="": Msg(data=data))}
    return mods


@pytest.fixture
def run(monkeypatch, capsys):
    def go(**kw):
        for name, mod in fake_ros(**kw).items():
            monkeypatch.setitem(sys.modules, name, mod)
        monkeypatch.setattr(builtins, "input", lambda *a: "")
        monkeypatch.setattr(selftest, "SETTLE", 0.4)
        selftest.main()
        return capsys.readouterr().out
    return go


def test_all_steps_pass_with_real_gate_logic(run):
    out = run()
    assert out.count("✅") == 4 and "관문 점검 통과" in out


def test_reports_missing_gate(run):
    out = run(gate_alive=False)
    assert "관문이 안 보입니다" in out


def test_catches_broken_slow(run):
    out = run(broken_slow=True)
    assert "❌ slow" in out and "실패한 단계" in out


def test_wait_for_gate_gives_discovery_time():
    """관문이 1~2초 늦게 보여도(ROS2 가 서로 찾는 시간) 찾는다. 끝까지 없으면 False"""
    class Clock:
        t = 0.0

        def time(self):
            return self.t

    clock = Clock()

    class Node:
        def __init__(self, appear_at):
            self.appear_at = appear_at

        def count_publishers(self, topic):
            return 1 if clock.t >= self.appear_at else 0

    def spin_once(node, timeout_sec=0.0):
        clock.t += timeout_sec

    rclpy = types.SimpleNamespace(spin_once=spin_once)
    assert selftest.wait_for_gate(Node(appear_at=1.5), rclpy, clock) is True
    clock.t = 0.0
    assert selftest.wait_for_gate(Node(appear_at=99), rclpy, clock) is False
    assert clock.t >= selftest.FIND_GATE_S
