"""mission/ 시험 — 가상 팔 + 가짜 카메라 (실물 없이)"""
import sys
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).parent.parent / "mission"))
import common  # noqa: E402
import run  # noqa: E402

import soarm.driver_sdk as drv  # noqa: E402
import soarm.robot as rb  # noqa: E402
from soarm import Robot  # noqa: E402
from soarm.fake import FOLDED, FakeBus, FakeSerial  # noqa: E402

ST = {"open": 60, "close": 0, "hold_min": 20, "check_grip": True}


@pytest.fixture
def bot(monkeypatch, tmp_path):
    monkeypatch.setattr(drv.serial, "Serial", FakeSerial)
    monkeypatch.setattr(rb, "POSES_FILE", tmp_path / "poses.json")
    monkeypatch.setattr(common.time, "sleep", lambda s: None)
    monkeypatch.setattr(run.time, "sleep", lambda s: None)
    FakeSerial.bus = FakeBus(present=FOLDED)
    b = Robot("fake")
    b.torque(True)
    for name in common.POSES:                                   # 모든 자세 = 지금 자세 (움직임은 안 본다)
        b.save_pose(name)
    return b


def gripper_with(monkeypatch, bot, results):
    """닫을 때마다 results 순서대로 '공이 있음(True) · 없음(False)'. 공이 있으면 40% 에서 멈춘 척"""
    seq = iter(results)
    state = {"pct": 60.0}

    def fake_gripper(pct, speed=None):
        state["pct"] = (40.0 if next(seq) else 1.0) if pct <= ST["close"] else float(pct)
    monkeypatch.setattr(bot, "gripper", fake_gripper)
    monkeypatch.setattr(bot, "gripper_percent", lambda: state["pct"])


def test_pick_first_try(bot, monkeypatch):
    gripper_with(monkeypatch, bot, [True])
    assert run.pick(bot, "red", ST) == 1


def test_pick_third_try(bot, monkeypatch):
    gripper_with(monkeypatch, bot, [False, False, True])
    assert run.pick(bot, "blue", ST) == 3


def test_pick_gives_up_after_three(bot, monkeypatch):
    gripper_with(monkeypatch, bot, [False, False, False, True])   # 4번째는 안 간다
    assert run.pick(bot, "red", ST) == 0


def test_holding_needs_measured_threshold():
    assert common.is_holding(40, ST)
    assert not common.is_holding(1, ST)
    assert not common.is_holding(40, {**ST, "hold_min": None})    # 기준을 안 쟀으면 '잡음' 이라 하지 않는다


class FakeCap:
    """정해 둔 색 순서대로 사진을 준다 (None = 빈 바구니)"""
    def __init__(self, colors):
        self.colors = list(colors)

    def read(self):
        img = np.full((480, 640, 3), (120, 120, 120), np.uint8)
        c = self.colors.pop(0) if self.colors else None
        if c:
            cv2.circle(img, (320, 240), 40, {"red": (30, 30, 200), "blue": (200, 80, 20)}[c], -1)
        return True, img


def test_read_color_needs_stable_frames():
    cap = FakeCap([None] * 4 + ["red", "blue", "red"] + ["blue"] * 5)   # 앞 4장은 버리는 사진
    assert common.read_color(cap, stable=5, timeout=2) == "blue"


def test_read_color_gives_up_when_unsure():
    cap = FakeCap([None] * 4 + ["red", "blue"] * 50)
    assert common.read_color(cap, stable=5, timeout=0.3) is None


def test_settings_round_trip(monkeypatch, tmp_path):
    monkeypatch.setattr(common, "SETTINGS_FILE", tmp_path / "mission.json")
    assert common.load_settings()["hold_min"] is None
    common.save_settings(hold_min=22.5)
    assert common.load_settings() == {"open": 60, "close": 0, "hold_min": 22.5, "sticky": None}


def test_grip_test_by_hand(bot, monkeypatch, tmp_path):
    """손으로 닫는 방식: 그리퍼 토크를 풀고, Enter 때마다 읽은 % 로 기준을 정한다"""
    import grip_test
    monkeypatch.setattr(grip_test.time, "sleep", lambda s: None)
    monkeypatch.setattr(common, "SETTINGS_FILE", tmp_path / "mission.json")
    readings = iter([2.0, 40.0, 3.0, 38.0])                      # 빈손 · 공 · 빈손 · 공
    cur = {"pct": None}
    monkeypatch.setattr("builtins.input", lambda prompt="": cur.update(pct=next(readings)))
    monkeypatch.setattr(bot, "gripper_percent", lambda: cur["pct"])
    empty, ball = grip_test.measure_hand(bot)
    assert not bot.driver.get_torque(6)                          # 그리퍼 토크가 풀려 있어야 손으로 닫는다
    assert (empty, ball) == ([2.0, 3.0], [40.0, 38.0])
    grip_test.decide(empty, ball, ST)
    assert common.load_settings()["hold_min"] == 20.5            # (빈손 최대 3 + 공 최소 38) / 2


# ── 포스트잇 (분홍 → 빨간 공, 파랑 → 파란 공) ──────────────────────────────
PINK = (200, 170, 255)          # BGR. 옅은 분홍 포스트잇 (S ≈ 85)
BLUE = (230, 160, 60)           # BGR. 파랑 포스트잇


def hsv_of(bgr, size=21, noise=6, seed=0):
    """한 색 조각 + 카메라 잡음 → HSV"""
    rng = np.random.default_rng(seed)
    img = np.clip(np.array(bgr, float) + rng.normal(0, noise, (size, size, 3)), 0, 255).astype(np.uint8)
    return cv2.cvtColor(img, cv2.COLOR_BGR2HSV)


def catches(ranges, bgr):
    import sticky
    return sticky.overlap(ranges, hsv_of(bgr, seed=1)) > 0.9


def test_learned_pink_catches_pink_only():
    pink = common.learn_range(hsv_of(PINK))
    assert catches(pink, PINK)
    assert not catches(pink, BLUE)
    assert not catches(pink, (235, 235, 235))                   # 흰 바구니는 안 잡는다
    assert not catches(pink, (90, 90, 90))                      # 회색 바닥도


def test_learned_blue_catches_blue_only():
    blue = common.learn_range(hsv_of(BLUE))
    assert catches(blue, BLUE)
    assert not catches(blue, PINK)


def test_learn_range_splits_across_hue_wrap():
    hsv = hsv_of((60, 40, 220))                                 # 빨강에 가까운 분홍: H 가 178 · 1 처럼 0 을 넘나든다
    ranges = common.learn_range(hsv)
    assert len(ranges) == 2                                     # 0 근처 + 180 근처 두 칸
    assert catches(ranges, (60, 40, 220))


def test_default_sticky_ranges_tell_pink_from_blue():
    r = common.sticky_ranges({})
    assert catches(r["pink"], PINK) and not catches(r["pink"], BLUE)
    assert catches(r["blue"], BLUE) and not catches(r["blue"], PINK)


def test_learned_range_overrides_default():
    mine = [[[150, 60, 100], [170, 255, 255]]]
    r = common.sticky_ranges({"sticky": {"pink": mine}})
    assert r["pink"] == mine and r["blue"] == common.DEFAULT_STICKY["blue"]


class StickyCap:
    """정해 둔 포스트잇 색 순서대로 사진 (회색 바닥 위 흰 바구니 + 사각 포스트잇)"""
    def __init__(self, stickies):
        self.stickies = list(stickies)

    def read(self):
        img = np.full((480, 640, 3), (110, 110, 110), np.uint8)
        cv2.rectangle(img, (220, 140), (420, 340), (235, 235, 235), -1)
        c = self.stickies.pop(0) if self.stickies else None
        if c:
            cv2.rectangle(img, (290, 210), (350, 270), {"pink": PINK, "blue": BLUE}[c], -1)
        return True, img


@pytest.mark.parametrize("sticky,ball", [("pink", "red"), ("blue", "blue")])
def test_read_sticky_then_pick_matching_ball(sticky, ball):
    cap = StickyCap([None] * 4 + [sticky] * 6)
    got = common.read_color(cap, stable=5, timeout=2, ranges=common.sticky_ranges({}))
    assert got == sticky
    assert common.STICKY_TO_BALL[got] == ball


@pytest.mark.parametrize("ball", ["red", "blue"])
def test_indicator_ball_picks_same_colour(ball):
    cap = FakeCap([None] * 4 + [ball] * 6)                      # 차 바구니 안에 공
    assert run.read_ball(cap, (220, 140, 200, 200), {}, sticky=False) == ball


def test_indicator_sticky_maps_pink_to_red():
    cap = StickyCap([None] * 4 + ["pink"] * 6)
    assert run.read_ball(cap, (220, 140, 200, 200), {}, sticky=True) == "red"


@pytest.mark.parametrize("argv,port", [
    (["teach.py"], None),                                       # 빼면 Robot 이 SOARM_PORT · 꽂힌 보드로
    (["teach.py", "above_red", "red"], None),                   # 자세 이름은 포트가 아니다
    (["teach.py", "/dev/ttyACM1", "red"], "/dev/ttyACM1"),
    (["grip_test.py", "--open", "70", "COM4"], "COM4"),
    (["run.py", "fake"], "fake"),
])
def test_port_from_argv(argv, port):
    from soarm.robot import port_from_argv
    assert port_from_argv(argv) == port


@pytest.mark.parametrize("extra,succeeded", [([], [True]), ([], [False, False, False])])
def test_pick_test_runs_with_fake_arm(bot, monkeypatch, tmp_path, capsys, extra, succeeded):
    import pick_test
    monkeypatch.setattr(common, "SETTINGS_FILE", tmp_path / "mission.json")
    common.save_settings(**ST)
    gripper_with(monkeypatch, bot, succeeded)
    monkeypatch.setattr(pick_test, "Robot", lambda port=None: bot)
    monkeypatch.setattr(pick_test, "release", lambda b: None)
    monkeypatch.setattr(sys, "argv", ["pick_test.py", "red", "fake", *extra])
    pick_test.main()
    out = capsys.readouterr().out
    assert ("1/1 성공" if succeeded[-1] else "0/1 성공") in out


def test_grip_raises_when_gripper_does_not_move(bot):
    """서보 각도 제한이 예전 범위로 남아 그리퍼가 꼼짝 안 함 → '잡았다' 가 아니라 오류"""
    from soarm import RobotError
    here = bot.driver.get_position(6)
    FakeSerial.bus.servos[6].set16(9, here - 5)                 # 지금 자리 둘레만 허락 → 어떤 명령도 무시
    FakeSerial.bus.servos[6].set16(11, here + 5)
    target = 90 if bot.gripper_percent() < 50 else 10           # 지금에서 멀리 (캘리브레이션 파일과 상관없이)
    with pytest.raises(RobotError, match="움직이지 않습니다"):
        common.grip(bot, target)


def test_grip_ok_when_it_moves(bot):
    before = bot.gripper_percent()
    target = 90 if before < 50 else 10
    assert abs(common.grip(bot, target) - before) > 30          # 제한이 없으면 명령 쪽으로 크게 움직인다


def test_pick_without_grip_check_trusts_first_close(bot, monkeypatch):
    """기본(check_grip 없음): 말랑한 공이 눌려 빈손처럼 닫혀도 한 번에 잡았다고 본다"""
    gripper_with(monkeypatch, bot, [False])                      # 1% 까지 닫힘
    assert run.pick(bot, "red", {"open": 60, "close": 0, "hold_min": 20}) == 1


@pytest.mark.parametrize("script", ["run.py", "pick_test.py", "basket.py", "collect.py"])
def test_help_does_not_crash(script):
    """--help 가 도움말 글자의 % 때문에 죽지 않는지 (argparse 는 % 를 %% 로 써야 함)"""
    import subprocess
    path = Path(__file__).parent.parent / "mission" / script
    r = subprocess.run([sys.executable, str(path), "--help"], capture_output=True, timeout=60,
                       env={**__import__("os").environ, "PYTHONIOENCODING": "utf-8"})
    assert r.returncode == 0, r.stderr.decode("utf-8", "replace")[-400:]


def test_no_taught_basket_pose():
    """차 바구니에 놓는 자세는 가르치지 않는다 (카메라로 매번 계산)"""
    assert "above_basket" not in common.POSES
    assert list(common.POSES) == ["wait", "above_red", "red", "above_blue", "blue"]


def test_teach_forget_deletes_old_poses(bot, monkeypatch, capsys):
    import teach
    monkeypatch.setattr(teach, "Robot", lambda port=None: bot)
    bot.save_pose("above_basket")
    monkeypatch.setattr(sys, "argv", ["teach.py", "--forget", "above_basket", "basket_high"])
    teach.main()
    out = capsys.readouterr().out
    assert "above_basket: 지움" in out and "basket_high: 없음" in out
    assert "above_basket" not in rb.Robot.poses(bot)



def test_pick_test_place_needs_camera_basket_setup(monkeypatch, tmp_path):
    """--place 는 이제 가르친 바구니 자세가 아니라 카메라 → basket.py learn · teach 가 없으면 안내하고 끝"""
    import basket
    import pick_test
    monkeypatch.setattr(common, "SETTINGS_FILE", tmp_path / "mission.json")
    monkeypatch.setattr(basket, "TEMPLATE_DIR", tmp_path / "none")
    basket.set_templates(None)
    common.save_settings(**ST)
    monkeypatch.setattr(sys, "argv", ["pick_test.py", "red", "fake", "--place"])
    with pytest.raises(SystemExit, match="basket.py learn"):
        pick_test.main()


def test_show_is_small_and_throttled(monkeypatch):
    """카메라 창은 폭 800 으로 줄이고, 초당 8번까지만 새로 그린다 (VNC 가 멈추지 않게)"""
    shown = []
    monkeypatch.setattr(cv2, "imshow", lambda win, img: shown.append(img.shape))
    t = {"now": 100.0}
    monkeypatch.setattr(common.time, "time", lambda: t["now"])
    img = np.zeros((720, 1280, 3), np.uint8)
    assert common.show("w", img)
    assert shown[-1] == (450, 800, 3)
    t["now"] += 0.05
    assert not common.show("w", img)                            # 0.05초 뒤 → 건너뜀
    t["now"] += 0.1
    assert common.show("w", img) and len(shown) == 2            # 0.15초 뒤 → 그림


def test_go_wait_goes_straight_to_wait(bot, monkeypatch):
    """경유 자세 up 은 팀에서 뺐다 (11-16 팔 Pi 기준): 언제나 바로 wait. 토크가 꺼져 있었으면 다시 켠 뒤"""
    bot.save_pose("up")                                          # 예전에 가르친 up 이 남아 있어도 안 들른다
    went = []
    real = bot.go_pose
    monkeypatch.setattr(bot, "go_pose", lambda name, *a, **k: (went.append(name), real(name, *a, **k)))
    for sid in range(1, 6):
        FakeSerial.bus.servos[sid].mem[40] = 0                   # 도중에 토크가 꺼짐
    common.go_wait(bot)
    assert went == ["wait"]
    assert all(FakeSerial.bus.servos[sid].mem[40] == 1 for sid in range(1, 6))


def test_teach_never_falls_back_to_all_poses():
    """모르는 이름 · 빈 이름이면 전부(wait 포함) 가르치지 않고 멈춘다"""
    import teach
    assert teach.pose_names(["red", "/dev/ttyACM0"]) == ["red"]
    with pytest.raises(SystemExit, match="모르는 자세"):
        teach.pose_names(["up"])                                 # 경유 자세 up 은 뺐다
    with pytest.raises(SystemExit, match="이름을 적어"):
        teach.pose_names([])


def test_window_closed_only_after_it_was_visible(monkeypatch):
    """막 띄운 창이 '안 보임' 으로 나와도 닫은 것으로 보지 않는다 (컨테이너 GTK 에서 바로 꺼지던 문제)"""
    states = iter([0.0, 0.0, 1.0, 1.0, 0.0])
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *a: next(states))
    common._visible_once.discard("t")
    assert [common.window_closed("t") for _ in range(5)] == [False, False, False, False, True]
