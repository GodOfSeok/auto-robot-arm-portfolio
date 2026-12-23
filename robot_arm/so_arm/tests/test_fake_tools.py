"""scripts/fake_car.py · fake_arm.py 시험 — 차 · 팔 흉내가 약속대로 움직이는지 (ROS2 없이)"""
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent.parent
sys.path.insert(0, str(HERE / "scripts"))
sys.path.insert(0, str(HERE / "mission"))
import car_link  # noqa: E402
import fake_arm  # noqa: E402
import fake_car  # noqa: E402


@pytest.fixture
def car():
    return fake_car.FakeCar(car_link.load_config(), delay=0.5)


# ── fake_car: 차 흉내 ─────────────────────────────────────────────────────
def test_car_stops_after_delay(car):
    assert "stop" in car.on_command("stop", now=0.0)
    assert car.state == "moving"                       # 아직 지연 시간 안
    assert car.tick(0.2) is None
    assert "stopped" in car.tick(0.6)
    assert car.state == "stopped"


def test_repeated_stop_is_counted_not_restarted(car):
    car.on_command("stop", 0.0)
    line = car.on_command("stop", 0.1)
    assert "2번째" in line
    assert car.held_since == 0.0                       # 처음 stop 시각 그대로 (안전장치 시간이 늘어나지 않게)


def test_go_and_fail_make_car_move(car):
    for word in ("go", "fail"):
        car.on_command("stop", 0.0)
        car.tick(1.0)
        assert "출발" in car.on_command(word, 2.0)
        car.tick(3.0)
        assert car.state == "moving" and car.held_since is None


def test_slow_changes_speed(car):
    assert "slow" in car.on_command("slow", 0.0)
    assert car.speed == "천천히"
    car.on_command("go", 1.0)
    assert car.speed == "보통"


def test_safety_timer_moves_car(car):
    car.on_command("stop", 0.0)
    car.tick(1.0)
    line = car.tick(fake_car.SAFETY_SECONDS + 1)
    assert "안전장치" in line and car.state == "moving"


def test_unknown_word_is_reported(car):
    assert "모르는 신호" in car.on_command("hurry", 0.0)


# ── fake_arm: 팔 흉내 (가짜 모드 CarLink) ──────────────────────────────────
@pytest.fixture
def link(monkeypatch):
    monkeypatch.setattr(car_link.time, "sleep", lambda s: None)
    cfg = car_link.load_config()
    cfg.update({"interval": 0.0, "ack_timeout": 0.0})
    return car_link.CarLink(cfg, use_ros=False)


def test_keys_send_words(link):
    assert fake_arm.send_key(link, "s\n") == "stop"
    assert fake_arm.send_key(link, "L") == "slow"
    assert fake_arm.send_key(link, "x") is None
    assert link.sent == ["stop"] * 3 + ["slow"] * 3


def test_demo_order(link):
    waits = []
    assert fake_arm.run_demo(link, wait=waits.append) == ["slow", "stop", "go"]
    assert waits == [2.0, 5.0]
    assert link.sent == ["slow"] * 3 + ["stop"] * 3 + ["go"] * 3


def test_tools_use_same_words_as_config():
    """fake_car 가 알아듣는 글자 = car_link 가 보내는 글자 (설정 한 곳에서)"""
    cfg = car_link.load_config()
    car = fake_car.FakeCar(cfg)
    assert set(car.word_of) == set(cfg["A"]["words"].values())
    assert set(fake_arm.KEYS.values()) == set(car_link.WORDS)
