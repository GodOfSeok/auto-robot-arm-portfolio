"""버튼 준비 전 입력, 잘못된 버튼, 연속 입력을 로봇 없이 확인한다."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'self_driving'))
from button_start import ButtonStart


def test_waits_for_ready_and_expected_event():
    button = ButtonStart()
    assert not button.accept(1, 1, 0, False)
    button.ready = True
    assert not button.accept(2, 1, 1, False)
    assert not button.accept(1, 2, 1, False)
    assert button.accept(1, 1, 1, False)


def test_duplicate_and_running_do_not_restart():
    button = ButtonStart()
    button.ready = True
    assert button.accept(1, 1, 1, False)
    assert not button.accept(1, 1, 1.1, False)
    assert not button.accept(1, 1, 2, True)
    assert button.accept(1, 1, 3, False)
