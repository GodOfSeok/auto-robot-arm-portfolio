"""scripts/gripper_range.py 시험 — 범위 계산 + 가상 팔로 파일 고치기"""
import importlib.util
import json
from pathlib import Path

import pytest

import soarm.driver_sdk as drv
from soarm.fake import FOLDED, FakeBus, FakeSerial

spec = importlib.util.spec_from_file_location("gripper_range", Path(__file__).parent.parent / "scripts" / "gripper_range.py")
gr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gr)


@pytest.mark.parametrize("closed,opened,expect", [
    (1161, 2700, {"min": 1161, "max": 2700, "flip": False}),     # 열수록 값이 커짐
    (2700, 1161, {"min": 1161, "max": 2700, "flip": True}),      # 열수록 값이 작아짐 → min 이 열림 쪽
    (3915, 1302, {"min": 3915, "max": 5398, "flip": False}),     # 0/4095 경계를 넘음 (driver_sdk 주석의 예)
    (1302, 3915, {"min": 3915, "max": 5398, "flip": True}),
])
def test_window(closed, opened, expect):
    assert gr.window(closed, opened) == expect


def test_window_same_values():
    with pytest.raises(ValueError):
        gr.window(2000, 2000)


def test_rewrites_only_gripper(monkeypatch, tmp_path, capsys):
    cal = tmp_path / "calibration.json"
    cal.write_text(json.dumps({"robot": "follower", "joints": {
        "1": {"min": 839, "max": 3243}, "6": {"min": 2016, "max": 3607, "rad_min": -0.175}}}))
    monkeypatch.setattr(gr, "CALIBRATION_FILE", cal)
    monkeypatch.setattr(drv.serial, "Serial", FakeSerial)
    monkeypatch.setattr(gr.time, "sleep", lambda s: None)
    FakeSerial.bus = FakeBus(present={**FOLDED, 6: 1161})
    steps = iter([1161, 2650])                                  # Enter 를 칠 때마다 손으로 옮긴 그리퍼 자리

    def fake_input(prompt=""):
        FakeSerial.bus.servos[6].push(next(steps))
        return ""
    monkeypatch.setattr("builtins.input", fake_input)
    monkeypatch.setattr(gr.sys, "argv", ["gripper_range.py", "fake"])
    gr.main()
    data = json.loads(cal.read_text())
    assert data["joints"]["6"] == {"rad_min": -0.175, "min": 1161, "max": 2650}   # rad_min 은 그대로
    assert data["joints"]["1"] == {"min": 839, "max": 3243}                       # 다른 관절은 그대로
    assert (tmp_path / "calibration.bak.json").exists()
    assert "2016~3607" in capsys.readouterr().out


def test_servo_limits_from_calibration():
    assert gr.servo_limits({"min": 1059, "max": 2352}) == (1039, 2372)      # 여유 20칸씩
    assert gr.servo_limits({"min": 10, "max": 4090}) == (0, 4095)           # 0 · 4095 밖으로 안 나감
    assert gr.servo_limits({"min": 3915, "max": 5398}) == (0, 4095)         # 경계를 넘는 범위는 제한 없음


def test_apply_writes_servo_limits(monkeypatch, tmp_path):
    """실측 상황: 서보 제한은 예전 범위(2017~3559), calibration 은 새 범위(1059~2352)"""
    cal = tmp_path / "calibration.json"
    cal.write_text(json.dumps({"joints": {"6": {"min": 1059, "max": 2352}}}))
    monkeypatch.setattr(gr, "CALIBRATION_FILE", cal)
    monkeypatch.setattr(drv.serial, "Serial", FakeSerial)
    FakeSerial.bus = FakeBus(present={**FOLDED, 6: 2011})
    FakeSerial.bus.servos[6].set16(9, 2017)
    FakeSerial.bus.servos[6].set16(11, 3559)
    monkeypatch.setattr(gr.sys, "argv", ["gripper_range.py", "fake", "--apply"])
    gr.main()
    arm = drv.STS3215Driver(port="fake")
    arm.connect()
    assert arm.get_angle_limits(6) == (1039, 2372)
