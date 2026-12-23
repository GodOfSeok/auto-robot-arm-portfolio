"""mission/basket.py 시험 — 가상 팔 + wait 자세에 고정된 가상 카메라.

가상 카메라: 바구니가 기준 자리에서 (bx, by) m 옮겨지면 화면에서 C0 + M·(bx, by) 픽셀에 보인다.
바구니를 놓은 자리의 '공 떨어뜨리는 손끝' = 기준 손끝 + (bx, by). 가르친 예시들로 이 관계를 맞히는지 본다.
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).parent.parent / "mission"))
import basket  # noqa: E402
import common  # noqa: E402
import run  # noqa: E402

import soarm.driver_sdk as drv  # noqa: E402
import soarm.robot as rb  # noqa: E402
from soarm import Robot  # noqa: E402
from soarm.cartesian import current_q, rad_to_position, solve, tip_and_pitch  # noqa: E402
from soarm.fake import FakeBus, FakeSerial  # noqa: E402

HOVER = [0, -20, 40, 70, 0]                     # wait
DOWN = [0, -30, 60, 60, 0]                      # 기준 자리 바구니 위 떨어뜨리는 자세
C0 = np.array([330.0, 250.0])
M = np.array([[-40.0, -900.0], [-950.0, 30.0]])   # 바구니 1 m 옮김 → 화면 픽셀 (앞 → 위, 왼쪽 → 왼쪽, 살짝 기움)
P_REF, PITCH_REF = tip_and_pitch(DOWN)
ST = {"open": 60, "close": 0, "hold_min": 20}
TEACH_SPOTS = [(0.0, 0.0), (0.04, 0.0), (0.0, 0.04), (-0.03, -0.03)]


class SimCam:
    def __init__(self):
        self.ball = np.zeros(2)                 # 바구니가 기준 자리에서 옮겨진 거리 (m)
        self.visible = True
        self.inside = (30, 30, 200)             # 바구니 안 공 색 (BGR) — 빨강
        self.extra = None                       # 바구니 밖 다른 공 (x, y, BGR)

    def px(self):
        return C0 + M @ self.ball

    def read(self):
        """회색 바닥 위 바구니 (흰 테두리 · 어두운 안 · 손잡이) + 안에 공"""
        img = np.full((480, 640, 3), (110, 110, 110), np.uint8)
        if self.visible:
            x, y = (int(round(v)) for v in self.px())
            cv2.rectangle(img, (x - 60, y - 45), (x + 60, y + 45), (235, 235, 235), -1)
            cv2.rectangle(img, (x - 48, y - 33), (x + 48, y + 33), (60, 60, 60), -1)
            cv2.rectangle(img, (x + 60, y - 12), (x + 78, y + 12), (40, 40, 40), -1)
            if self.inside:
                cv2.circle(img, (x, y), 20, self.inside, -1)
        if self.extra:
            cv2.circle(img, self.extra[:2], 25, self.extra[2], -1)
        return True, img

    def box(self):
        x, y = self.px()
        return (int(round(x)) - 64, int(round(y)) - 49, 146, 98)

    def photo(self):
        return basket.cut_template(self.read()[1], self.box())


def go(bot, q):
    """가상 팔을 q 자세로 (토크를 끄고 손으로 옮긴 것처럼)"""
    bot.torque(False)
    for j in range(1, 6):
        FakeSerial.bus.servos[j].push(rad_to_position(j, math.radians(q[j - 1])))
    bot.torque(True)


def tip(bot):
    return tip_and_pitch(current_q(bot))[0]


def drop_q(b):
    """바구니가 b 에 있을 때 사람이 가르칠 떨어뜨리는 자세"""
    return solve(P_REF + np.array([b[0], b[1], 0.0]), PITCH_REF, DOWN)


def sample(cam, b):
    cam.ball = np.array(b)
    q = drop_q(b)
    pos = {sid: rad_to_position(sid, math.radians(q[sid - 1])) for sid in range(1, 6)}
    return {"px": list(cam.px()), "pos": pos}


@pytest.fixture
def setup(monkeypatch, tmp_path):
    monkeypatch.setattr(drv.serial, "Serial", FakeSerial)
    monkeypatch.setattr(rb, "POSES_FILE", tmp_path / "poses.json")
    monkeypatch.setattr(common, "SETTINGS_FILE", tmp_path / "mission.json")
    monkeypatch.setattr(rb.Robot, "_set_speed", lambda self, sid, speed: None)   # 속도 0 → 가상 서보가 바로 도착
    for mod in (basket, common, run):
        monkeypatch.setattr(mod.time, "sleep", lambda s: None)
    monkeypatch.setattr(basket, "TEMPLATE_DIR", tmp_path / "basket_templates")
    basket.set_detector(None)                                   # 기본은 사진 비교 방식 (YOLO 시험은 따로)
    monkeypatch.setattr(basket, "DROP_LIFT_CM", 0.0)             # 시험은 가르친 높이 그대로 (올리기 시험은 따로)
    common.save_settings(snap_px=0)                              # 계산 시험: 가까운 예시 자세로 맞추기(snap) 끔 (snap 시험은 따로)
    present = {j: rad_to_position(j, math.radians(HOVER[j - 1])) for j in range(1, 6)}
    present[6] = 2500
    FakeSerial.bus = FakeBus(present=present)
    bot = Robot("fake")
    bot.torque(True)
    bot.save_pose("wait")
    cam = SimCam()
    basket.save_templates([cam.photo()])                       # learn 한 셈 (공 있는 바구니 한 장)
    common.save_settings(**ST)
    return bot, cam


def taught(cam):
    samples = [sample(cam, b) for b in TEACH_SPOTS]
    cam.ball = np.zeros(2)
    return samples


# ── 바구니 찾기 ──────────────────────────────────────────────────────────
def test_see_basket_finds_center(setup):
    bot, cam = setup
    cam.ball = np.array([0.03, -0.05])
    f = basket.see_basket(cam)
    assert np.allclose([f["cx"], f["cy"]], cam.px() + [9, 0], atol=3)   # 감싼 상자 가운데 (손잡이 쪽 9 픽셀)


def test_basket_found_with_other_ball_outside(setup):
    bot, cam = setup
    cam.extra = (80, 420, (30, 30, 200))                         # 바구니 밖 빨간 공
    cam.ball = np.array([-0.02, 0.03])
    f = basket.see_basket(cam)
    assert np.allclose([f["cx"], f["cy"]], cam.px() + [9, 0], atol=3)


def test_wait_for_basket_and_gone(setup):
    bot, cam = setup
    seen = []
    cam.visible = False
    assert basket.wait_for_basket(cam, timeout=0.2) is None      # 차가 없으면 계속 기다림
    cam.visible = True
    assert basket.wait_for_basket(cam, show=seen.append) is not None
    assert seen                                                  # 창에 그렸음
    cam.visible = False
    assert basket.wait_until_gone(cam, timeout=2)


def test_read_ball_only_inside_basket(setup):
    """바구니 안은 빨간 공, 밖에는 큰 파란 공 → 빨강"""
    bot, cam = setup
    cam.extra = (560, 80, (200, 80, 20))
    f = basket.see_basket(cam)
    assert run.read_ball(cam, f["box"], ST) == "red"
    cam.inside = (200, 80, 20)
    assert run.read_ball(cam, f["box"], ST) == "blue"


# ── 떨어뜨리는 자세 ──────────────────────────────────────────────────────
@pytest.mark.parametrize("b", [(0.02, -0.025), (0.0, 0.0), (-0.02, 0.03), (0.035, 0.02)])
def test_drop_plan_hits_basket(setup, b):
    bot, cam = setup
    samples = taught(cam)
    cam.ball = np.array(b)
    plan = basket.drop_plan(samples, cam.px())
    go(bot, [0, 0, 0, 0, 0])
    bot._move_positions(plan["drop"], None)
    t, pitch = tip_and_pitch(current_q(bot))
    assert np.allclose(t[:2], P_REF[:2] + b, atol=0.003)         # 바구니 위 (3 mm 안)
    assert abs(t[2] - P_REF[2]) < 0.003                          # 가르친 높이
    assert abs(math.degrees(pitch - PITCH_REF)) < 1
    assert plan["above"] is not None


def test_go_drop_never_dips_below_drop_height(setup, monkeypatch):
    """높이 유지 이동 (위로 → 옆으로 → 아래로, 2026-11-11): 가는 길 내내 놓는 높이 아래로 안 처지고, 놓는 자세에서 끝"""
    bot, cam = setup
    samples = taught(cam)
    cam.ball = np.array([0.02, 0.01])
    path = []
    real = bot.driver.set_all_positions
    monkeypatch.setattr(bot.driver, "set_all_positions", lambda goals: (real(goals), path.append(tip(bot))))
    plan = basket.go_drop(bot, samples, cam.px())
    drop = path[-1]
    assert plan["travel_steps"] >= 1
    assert min(t[2] for t in path) >= drop[2] - 0.003                # 놓는 높이보다 3 mm 넘게 아래로 안 감
    assert np.allclose(drop, plan["tip"], atol=0.003)


def test_check_samples():
    s = {"pos": {}}
    assert basket.check_samples([])
    assert basket.check_samples([{**s, "px": [100, 100]}, {**s, "px": [200, 200]}])          # 2개
    assert basket.check_samples([{**s, "px": [100, 100]}, {**s, "px": [200, 200]}, {**s, "px": [300, 301]}])  # 한 줄
    assert not basket.check_samples([{**s, "px": [100, 100]}, {**s, "px": [200, 200]}, {**s, "px": [100, 250]}])


def test_teach_samples_records_screen_and_hand_pose(setup):
    """바구니를 놓고 Enter → 화면 위치 → 토크 풀림 → 손으로 떨어뜨리는 자세 → 저장 (3번) → q"""
    bot, cam = setup
    spots = iter(TEACH_SPOTS[:3])
    state = {"b": None}

    def confirm(c, n):                                          # 창에서 바구니 놓고 Enter (상자가 맞음)
        try:
            state["b"] = next(spots)
        except StopIteration:
            return "quit"
        cam.ball = np.array(state["b"])
        return basket.see_basket(c)

    def ask(prompt=""):
        if "테두리 바로 위" in prompt:                           # 사람이 팔을 그 자리로 옮김
            q = drop_q(state["b"])
            for j in range(1, 6):
                FakeSerial.bus.servos[j].push(rad_to_position(j, math.radians(q[j - 1])))
        return ""
    samples = basket.teach_samples(bot, cam, ask=ask, confirm=confirm)
    assert len(samples) == 3 and common.load_settings()["basket_samples"] == json_round(samples)
    assert not basket.check_samples(samples)
    cam.ball = np.array([0.02, 0.02])
    plan = basket.drop_plan(samples, (cam.px() + [9, 0]))        # 가르칠 때와 같은 '상자 가운데' 기준
    go(bot, [0, 0, 0, 0, 0])
    bot._move_positions(plan["drop"], None)
    assert np.allclose(tip(bot)[:2], P_REF[:2] + cam.ball, atol=0.004)


def json_round(samples):
    """파일에 저장하면 자세 키(서보 번호)가 글자가 된다"""
    return [dict(s, pos={str(k): v for k, v in s["pos"].items()}) for s in samples]


# ── 미션 흐름 ────────────────────────────────────────────────────────────
def test_place_goes_back_to_wait_then_drops_over_basket(setup, monkeypatch):
    bot, cam = setup
    samples = [dict(s, px=list(np.add(s["px"], [9, 0]))) for s in taught(cam)]   # 화면 위치 = 상자 가운데
    cam.ball = np.array([0.03, -0.02])
    go(bot, DOWN)                                               # 공을 집은 자리라 치고
    events = []
    real_go = bot.go_pose
    monkeypatch.setattr(bot, "go_pose", lambda name, *a, **k: (events.append(name), real_go(name, *a, **k)))
    monkeypatch.setattr(run, "grip", lambda b, pct: events.append(("open", tip(b))))
    assert run.place(bot, ST, samples, cam)
    assert events[0] == "wait"                                  # 먼저 기본 자세로
    opened = [e for e in events if isinstance(e, tuple)][0][1]
    assert np.allclose(opened[:2], P_REF[:2] + cam.ball, atol=0.004)
    assert events[-1] == "wait"


def test_place_refuses_when_basket_gone(setup):
    bot, cam = setup
    samples = taught(cam)
    cam.visible = False
    assert not run.place(bot, ST, samples, cam)


def test_lookalike_basket_without_ball_is_ignored(setup):
    """화면 다른 곳에 바구니 닮은 것 (공 없음) 이 더 또렷해도, 공이 든 진짜 바구니를 고른다"""
    bot, cam = setup
    read = cam.read

    def with_lookalike():
        ok, img = read()
        x, y = 520, 400
        cv2.rectangle(img, (x - 60, y - 45), (x + 60, y + 45), (235, 235, 235), -1)
        cv2.rectangle(img, (x - 48, y - 33), (x + 48, y + 33), (60, 60, 60), -1)
        cv2.rectangle(img, (x + 60, y - 12), (x + 78, y + 12), (40, 40, 40), -1)
        return ok, img
    cam.read = with_lookalike
    cam.ball = np.array([0.03, 0.08])                           # 진짜 바구니는 화면 왼쪽 위
    f = basket.see_basket(cam)
    assert f["how"] == "basket"
    assert np.allclose([f["cx"], f["cy"]], cam.px() + [9, 0], atol=3)


def test_falls_back_to_ball_when_basket_shape_unknown(setup):
    """배운 사진이 이 바구니와 전혀 다르면 공 자리를 바구니로 쓴다"""
    bot, cam = setup
    stripes = np.zeros((60, 60), np.uint8)
    stripes[::6] = 255
    basket.set_templates([stripes])
    cam.ball = np.array([-0.02, 0.02])
    f = basket.see_basket(cam)
    assert f["how"] == "ball"
    assert np.allclose([f["cx"], f["cy"]], cam.px(), atol=2)


def test_view_saves_wait_and_clears_examples(setup, monkeypatch):
    """view --free: s 로 지금 자세를 wait 로 저장하면 예전 떨어뜨리는 자리 예시는 지운다, q 로 끝"""
    bot, cam = setup
    common.save_settings(basket_samples=taught(cam))
    keys = iter([ord("s"), ord("q")])
    monkeypatch.setattr(cv2, "namedWindow", lambda *a: None)
    monkeypatch.setattr(cv2, "resizeWindow", lambda *a: None)
    monkeypatch.setattr(cv2, "imshow", lambda *a: None)
    monkeypatch.setattr(cv2, "destroyWindow", lambda *a: None)
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *a: 1)
    monkeypatch.setattr(cv2, "waitKey", lambda *a: next(keys))
    go(bot, DOWN)
    basket.view(bot, cam, free=True)
    assert not bot.driver.get_torque(1)                          # 손으로 옮기게 토크가 풀림
    assert common.load_settings()["basket_samples"] is None
    bot.torque(True)
    go(bot, HOVER)
    bot.go_pose("wait")
    assert np.allclose(tip(bot), tip_and_pitch(DOWN)[0], atol=0.002)   # 새 wait = 저장한 자세



def test_confirm_mark_by_mouse_when_box_is_wrong(setup, monkeypatch):
    """초록 상자가 틀렸을 때 m → 마우스로 감싼 상자 가운데를 쓰고, 그 모양을 사진에 더한다"""
    bot, cam = setup
    cam.ball = np.array([0.02, -0.03])
    keys = iter([ord("m")])
    real_box = cam.box()
    for name in ("namedWindow", "resizeWindow", "imshow"):
        monkeypatch.setattr(cv2, name, lambda *a: None)
    monkeypatch.setattr(cv2, "waitKey", lambda *a: next(keys))
    monkeypatch.setattr(cv2, "selectROI", lambda *a, **k: real_box)
    n0 = len(basket.get_templates())
    f = basket.confirm_basket(cam)
    x, y, w, h = real_box
    assert f["how"] == "hand" and (f["cx"], f["cy"]) == (x + w / 2, y + h / 2)
    assert len(basket.get_templates()) == n0 + 1


def test_confirm_quit(setup, monkeypatch):
    bot, cam = setup
    for name in ("namedWindow", "resizeWindow", "imshow"):
        monkeypatch.setattr(cv2, name, lambda *a: None)
    monkeypatch.setattr(cv2, "waitKey", lambda *a: ord("q"))
    assert basket.confirm_basket(cam) == "quit"


def test_check_size_stops_when_resolution_changed(setup):
    bot, cam = setup
    cam.get = lambda prop: 640 if prop == cv2.CAP_PROP_FRAME_WIDTH else 480
    common.save_settings(basket_cam_size=[1280, 720])
    with pytest.raises(SystemExit):
        basket.check_size(cam)
    common.save_settings(basket_cam_size=[640, 480])
    basket.check_size(cam)                                       # 같으면 통과



# ── YOLO 로 바구니 찾기 ──────────────────────────────────────────────────
class FakeYolo:
    """YOLO 대신: 가상 카메라가 그린 바구니 자리를 그대로 '찾았다' 고 돌려준다 (차도 하나)"""
    def __init__(self, cam, conf=0.9):
        self.cam, self.conf = cam, conf

    def __call__(self, frame):
        import detector
        if not self.cam.visible:
            return []
        x, y = self.cam.px()
        return [detector.Det("basket", self.conf, x, y, (int(x) - 60, int(y) - 45, 120, 90)),
                detector.Det("car", 0.95, x, y + 80, (int(x) - 150, int(y) - 60, 300, 280))]

    best = staticmethod(lambda found, name: next((d for d in found if d.name == name), None))


def test_locate_uses_yolo_when_model_exists(setup):
    bot, cam = setup
    basket.set_detector(FakeYolo(cam))
    basket.set_templates([])                                    # 사진이 없어도
    assert basket.ready()
    cam.ball = np.array([0.02, -0.03])
    f = basket.see_basket(cam)
    assert f["how"] == "yolo"
    assert np.allclose([f["cx"], f["cy"]], cam.px(), atol=1)
    ok, frame = cam.read()
    v = basket.draw_found(frame, basket.locate(frame))          # 차 네모도 같이 그려도 죽지 않음
    assert v.shape == frame.shape


def test_yolo_none_when_no_basket(setup):
    bot, cam = setup
    basket.set_detector(FakeYolo(cam))
    cam.visible = False
    assert basket.see_basket(cam) is None
    assert basket.wait_until_gone(cam, timeout=2)


def test_teach_and_drop_with_yolo(setup):
    """YOLO 로 찾은 바구니 위치로 예시를 가르치고, 새 자리에 놓으면 그 위로 간다"""
    bot, cam = setup
    basket.set_detector(FakeYolo(cam))
    spots = iter(TEACH_SPOTS)
    state = {}

    def confirm(c, n):
        try:
            state["b"] = next(spots)
        except StopIteration:
            return "quit"
        cam.ball = np.array(state["b"])
        return basket.see_basket(c)

    def ask(prompt=""):
        if "테두리 바로 위" in prompt:
            q = drop_q(state["b"])
            for j in range(1, 6):
                FakeSerial.bus.servos[j].push(rad_to_position(j, math.radians(q[j - 1])))
        return ""
    samples = basket.teach_samples(bot, cam, ask=ask, confirm=confirm)
    cam.ball = np.array([0.02, 0.02])
    f = basket.see_basket(cam)
    plan = basket.drop_plan(samples, (f["cx"], f["cy"]))
    go(bot, [0, 0, 0, 0, 0])
    bot._move_positions(plan["drop"], None)
    assert np.allclose(tip(bot)[:2], P_REF[:2] + cam.ball, atol=0.004)


REAL = Path(r"C:/Users/user/Desktop/best.onnx")
CHECK = Path(r"C:/Users/user/Desktop/yolo_check")


@pytest.mark.skipif(not (REAL.exists() and CHECK.exists()), reason="실제 모델 · 사진 없음")
def test_real_yolo_finds_basket_in_test_photos():
    pytest.importorskip("onnxruntime")
    import detector
    basket.set_detector(detector.Detector(REAL))
    hits = 0
    for f in sorted(CHECK.glob("*.jpg")):
        if basket.locate(cv2.imread(str(f))):
            hits += 1
    basket.set_detector("unset")
    assert hits >= 5                                            # 시험 사진 33장 중 바구니가 있는 사진에서



# ── YOLO 바구니만 ────────────────────────────────────────────────────────
def test_old_ball_mode_samples_are_refused(setup):
    """예전 '공 색' 방식으로 가르친 예시는 YOLO 바구니 기준과 달라 test · run · check 가 멈추고 다시 가르치라고 한다"""
    bot, cam = setup
    common.save_settings(basket_target="ball", basket_samples=taught(cam))
    with pytest.raises(SystemExit) as e:
        basket.samples_or_exit()
    assert "teach --new" in str(e.value)
    common.save_settings(basket_target="yolo")
    assert len(basket.samples_or_exit()) == len(TEACH_SPOTS)


def test_terminal_teach_with_yolo(setup):
    """창 없이: 터미널 Enter 로 YOLO 바구니 자리 → 손으로 떨어뜨리는 자세 → 4개 → q. 예시에 how='yolo' 가 남는다"""
    bot, cam = setup
    basket.set_detector(FakeYolo(cam))
    spots = iter(TEACH_SPOTS)
    state = {}

    def ask(prompt=""):
        if "새 자리" in prompt:
            try:
                state["b"] = next(spots)
            except StopIteration:
                return "q"
            cam.ball = np.array(state["b"])
        elif "테두리 바로 위" in prompt:
            q = drop_q(state["b"])
            for j in range(1, 6):
                FakeSerial.bus.servos[j].push(rad_to_position(j, math.radians(q[j - 1])))
        return ""
    samples = basket.teach_samples(bot, cam, ask=ask, confirm=lambda c, n: basket.confirm_terminal(c, n, ask=ask))
    basket.set_detector(None)
    assert len(samples) == len(TEACH_SPOTS) and all(s["how"] == "yolo" for s in samples)


def test_teach_skips_non_yolo_spot_when_yolo_is_on(setup):
    """YOLO 를 쓰는데 다른 방식(공 자리 · 손 지정)으로 찾은 자리는 저장하지 않는다"""
    bot, cam = setup
    basket.set_detector(FakeYolo(cam))
    answers = iter([{"cx": 100.0, "cy": 100.0, "box": (90, 90, 20, 20), "how": "ball"}, "quit"])
    samples = basket.teach_samples(bot, cam, keep=False, ask=lambda p="": "", confirm=lambda c, n: next(answers))
    basket.set_detector(None)
    assert samples == []


def test_go_drop_relocks_if_torque_dropped(setup):
    """test 에서 본 오류: 기본 자세로 가다 토크가 꺼진 뒤 떨어뜨리는 자세로 가면 '토크가 꺼진 관절' 오류 → 이제 다시 켜고 간다"""
    bot, cam = setup
    samples = taught(cam)
    for s in range(1, 6):
        FakeSerial.bus.servos[s].mem[40] = 0                    # 40 = 토크 주소
    cam.ball = np.array([0.02, 0.0])
    basket.go_drop(bot, samples, cam.px())
    assert np.allclose(tip(bot)[:2], P_REF[:2] + cam.ball, atol=0.004)


def test_yolo_does_not_fall_back_to_ball(setup):
    """YOLO 가 바구니를 못 찾으면 (차만 보여도) 공 자리로 대신하지 않고 '없음'"""
    bot, cam = setup
    import detector

    class CarOnly:
        def __call__(self, frame):
            x, y = cam.px()
            return [detector.Det("car", 0.9, x, y, (int(x) - 150, int(y) - 120, 300, 260))]
        best = staticmethod(lambda found, name: next((d for d in found if d.name == name), None))
    basket.set_detector(CarOnly())
    cam.ball = np.array([0.02, 0.01])
    assert basket.see_basket(cam) is None
    basket.set_detector(None)


def _hand_teacher(cam, spots, state):
    def ask(prompt=""):
        if "새 자리" in prompt:
            try:
                state["b"] = next(spots)
            except StopIteration:
                return "q"
            cam.ball = np.array(state["b"])
        elif "테두리 바로 위" in prompt:
            q = drop_q(state["b"])
            for j in range(1, 6):
                FakeSerial.bus.servos[j].push(rad_to_position(j, math.radians(q[j - 1])))
        return ""
    return ask


def test_teach_resumes_after_restart(setup):
    """2개 하고 꺼짐 → 다시 켜서 2개 더 → 4개 (처음 2개가 남아 있다)"""
    bot, cam = setup
    state = {}
    ask = _hand_teacher(cam, iter(TEACH_SPOTS[:2]), state)
    basket.teach_samples(bot, cam, ask=ask, confirm=lambda c, n: basket.confirm_terminal(c, n, ask=ask))
    assert len(common.load_settings()["basket_samples"]) == 2          # 한 자리마다 바로 저장됨
    ask = _hand_teacher(cam, iter(TEACH_SPOTS[2:]), state)              # 프로그램을 다시 켠 셈
    samples = basket.teach_samples(bot, cam, ask=ask, confirm=lambda c, n: basket.confirm_terminal(c, n, ask=ask))
    assert len(samples) == 4 and len(common.load_settings()["basket_samples"]) == 4


def test_teach_undo_removes_last(setup):
    bot, cam = setup
    state = {}
    teach_ask = _hand_teacher(cam, iter(TEACH_SPOTS[:2]), state)
    answers = iter(["", "", "u", "q"])                          # 1번째 · 2번째 저장 → u → q

    def ask(prompt=""):
        if "새 자리" in prompt:
            a = next(answers)
            if a == "":
                return teach_ask(prompt)
            return a
        return teach_ask(prompt)
    samples = basket.teach_samples(bot, cam, ask=ask, confirm=lambda c, n: basket.confirm_terminal(c, n, ask=ask))
    assert len(samples) == 1 and len(common.load_settings()["basket_samples"]) == 1


def test_settings_save_is_atomic(setup, tmp_path):
    common.save_settings(basket_samples=[{"px": [1, 2], "pos": {}}])
    assert not list(tmp_path.glob("*.tmp"))                     # 임시 파일이 남지 않음
    assert common.load_settings()["basket_samples"][0]["px"] == [1, 2]


def test_check_report_flags_wrong_sample(setup, capsys):
    """check: 잘 가르친 예시는 서로 맞고, 화면 위치가 엉뚱한 예시 하나는 '안 맞는 것' 으로 나온다"""
    bot, cam = setup
    samples = taught(cam)
    samples.append(sample(cam, (0.03, 0.03)))
    rows = basket.sample_report(samples)
    assert all(r["loo_cm"] is not None and r["loo_cm"] < 1.0 for r in rows)
    samples[-1] = dict(samples[-1], px=[samples[-1]["px"][0] + 150, samples[-1]["px"][1] - 120])
    basket.print_check(samples)
    out = capsys.readouterr().out
    assert "가장 의심되는 것: 5번" in out


def test_remove_samples_by_number(setup):
    bot, cam = setup
    common.save_settings(basket_target="yolo", basket_samples=taught(cam))
    keep = basket.remove_samples([2, 4])
    assert len(keep) == 2 and len(common.load_settings()["basket_samples"]) == 2
    assert len(common.load_settings()["basket_samples_removed"]) == 2
    with pytest.raises(SystemExit):
        basket.remove_samples([9])


def test_drop_is_lifted_above_taught_height(setup):
    """drop_lift_cm 만큼 가르친 높이보다 바로 위 (앞뒤 · 좌우는 그대로)"""
    bot, cam = setup
    samples = taught(cam)
    common.save_settings(drop_lift_cm=3)
    cam.ball = np.array([0.02, 0.01])
    plan = basket.drop_plan(samples, cam.px())
    go(bot, [0, 0, 0, 0, 0])
    bot._move_positions(plan["drop"], None)
    t, pitch = tip_and_pitch(current_q(bot))
    assert np.allclose(t[:2], P_REF[:2] + cam.ball, atol=0.004)
    assert abs(t[2] - (P_REF[2] + 0.03)) < 0.004


def test_lift_goes_straight_up_as_far_as_joints_allow(setup, monkeypatch):
    """lift 0 자세에서 기울기 그대로 수직으로만 올린다. 관절 끝에 걸리면 (여기선 1 cm 위) 거기까지 — 못 간다고 멈추지 않는다"""
    bot, cam = setup
    samples = taught(cam)
    common.save_settings(drop_lift_cm=3)
    cam.ball = np.array([0.02, 0.01])
    real = basket.solve

    def blocked_above_1cm(target, pitch, q0, **k):
        if target[2] > P_REF[2] + 0.0101:
            raise basket.Unreachable("관절 끝")
        return real(target, pitch, q0, **k)
    monkeypatch.setattr(basket, "solve", blocked_above_1cm)
    plan = basket.drop_plan(samples, cam.px())
    assert abs(plan["lift"] - 0.01) < 1e-9 and plan["blocked"]
    go(bot, [0, 0, 0, 0, 0])
    bot._move_positions(plan["drop"], None)
    t, pitch = tip_and_pitch(current_q(bot))
    assert np.allclose(t[:2], P_REF[:2] + cam.ball, atol=0.004)  # 앞뒤 · 좌우는 그대로
    assert abs(t[2] - (P_REF[2] + 0.01)) < 0.004
    assert abs(math.degrees(pitch - PITCH_REF)) < 1              # 기울기 그대로


def test_far_spot_relaxes_pitch_instead_of_failing(setup, monkeypatch):
    """먼 자리: 가르친 기울기 그대로는 관절 끝이라 못 가면 기울기를 조금 바꿔서 같은 위치로 간다"""
    bot, cam = setup
    samples = taught(cam)
    cam.ball = np.array([0.02, 0.01])
    real = basket.solve

    def same_pitch_blocked(target, pitch, q0, **k):
        if abs(pitch - PITCH_REF) < 0.01:                       # 0.6° 안 = 가르친 기울기 그대로 (서보 반올림 오차 포함)
            raise basket.Unreachable("관절 끝")
        return real(target, pitch, q0, **k)
    monkeypatch.setattr(basket, "solve", same_pitch_blocked)
    plan = basket.drop_plan(samples, cam.px())
    assert plan["pitch_change"] != 0
    go(bot, [0, 0, 0, 0, 0])
    bot._move_positions(plan["drop"], None)
    t, _ = tip_and_pitch(current_q(bot))
    assert np.allclose(t[:2], P_REF[:2] + cam.ball, atol=0.004)  # 공이 떨어질 위치는 그대로


def test_place_uses_position_seen_before_pick_when_view_is_blocked(setup, monkeypatch):
    """공을 든 그리퍼가 카메라를 가려 wait 에서 바구니를 못 보면, 집기 전에 본 자리로 넣는다"""
    bot, cam = setup
    samples = [dict(s, px=list(np.add(s["px"], [9, 0]))) for s in taught(cam)]
    cam.ball = np.array([0.02, 0.02])
    before = basket.see_basket(cam)                             # 차가 선 뒤 (집기 전에) 본 자리
    cam.visible = False                                         # 집고 돌아오니 안 보임
    opened = []
    monkeypatch.setattr(run, "grip", lambda b, pct: opened.append(tip(b)))
    assert run.place(bot, ST, samples, cam, before=before)
    assert np.allclose(opened[0][:2], P_REF[:2] + cam.ball, atol=0.004)


def test_drop_snaps_to_taught_pose_when_close_on_screen(setup):
    """화면에서 가르친 예시와 snap_px 안이면 계산하지 않고 그 예시 자세 그대로, 멀면 계산"""
    bot, cam = setup
    samples = taught(cam)
    common.save_settings(snap_px=30)
    px = samples[0]["px"]
    plan = basket.drop_plan(samples, (px[0] + 5, px[1] + 5))
    assert plan["snapped"] and plan["near"] == 1
    assert all(abs(plan["drop"][sid] - basket.sample_positions(samples[0])[sid]) <= 1 for sid in range(1, 5))
    common.save_settings(snap_px=0)
    assert not basket.drop_plan(samples, (px[0] + 5, px[1] + 5))["snapped"]
