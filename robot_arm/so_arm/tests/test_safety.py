"""soarm.safety 시험 — 가상 팔로 '서보가 스스로 토크를 끈' 상황을 흉내 낸다"""
import pytest

import soarm.driver_sdk as drv
import soarm.safety as safety
from soarm import Robot, RobotError
from soarm.fake import FOLDED, TORQUE, FakeBus, FakeSerial


@pytest.fixture
def bot(monkeypatch):
    monkeypatch.setattr(drv.serial, "Serial", FakeSerial)
    monkeypatch.setattr(safety.time, "sleep", lambda s: None)
    FakeSerial.bus = FakeBus(present=FOLDED)
    b = Robot("fake")
    b.torque(True)
    return b


def test_gripper_that_turned_itself_off_is_relocked(bot):
    FakeSerial.bus.servos[6].mem[TORQUE] = 0                     # 과부하로 스스로 꺼진 그리퍼
    with pytest.raises(RobotError):
        bot.gripper(50)                                         # 원래 오류 (Pi 에서 본 것)
    safety.ensure_locked(bot, [6])
    bot.gripper(50)                                             # 이제 된다
    assert FakeSerial.bus.servos[6].mem[TORQUE] == 1


def test_gives_reason_when_torque_will_not_come_on(bot, monkeypatch):
    # 아무리 켜도 꺼진 채로 읽히는 그리퍼 (가상 서보는 목표를 받으면 스스로 켜지므로 읽기를 바꾼다)
    real = bot.driver.get_torque
    monkeypatch.setattr(bot.driver, "get_torque", lambda sid: False if sid == 6 else real(sid))
    with pytest.raises(RobotError, match="Gripper.*온도"):
        safety.ensure_locked(bot, [6])


def test_release_turns_all_torque_off(bot):
    safety.release(bot)
    assert all(FakeSerial.bus.servos[s].mem[TORQUE] == 0 for s in FOLDED)


def test_release_does_nothing_when_already_off(bot, capsys):
    bot.torque(False)
    safety.release(bot)
    assert "토크를 풉니다" not in capsys.readouterr().out


def test_release_never_raises(bot, monkeypatch):
    monkeypatch.setattr(bot.driver, "get_torque", lambda sid: (_ for _ in ()).throw(OSError("선 빠짐")))
    safety.release(bot)                                         # 오류를 출력만 하고 끝
    safety.release(None)


def test_relock_warns_when_whole_arm_dropped(bot, capsys):
    """움직이다 팔 전체 토크가 한꺼번에 꺼짐 (12V 순간 부족) → 다시 켜고 그 이유를 알려 준다"""
    for s in FOLDED:
        FakeSerial.bus.servos[s].mem[TORQUE] = 0
    safety.ensure_locked(bot, [1, 2, 3, 4, 5])
    out = capsys.readouterr().out
    assert "다시 켭니다" in out and "전원" in out
    assert all(FakeSerial.bus.servos[s].mem[TORQUE] == 1 for s in (1, 2, 3, 4, 5))


def test_no_warning_when_already_on(bot, capsys):
    safety.ensure_locked(bot)
    assert "다시 켭니다" not in capsys.readouterr().out
