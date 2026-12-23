"""scripts/teach_web.py 시험 — 카메라 · 팔 · YOLO 없이 (그림 · 웹 · 명령줄만)"""
import sys
import threading
import types
import urllib.request
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).parent.parent / "scripts"))
sys.path.insert(0, str(Path(__file__).parent.parent / "mission"))
import teach_web as tw  # noqa: E402
from detector import Det  # noqa: E402


def test_build_args_adds_no_window_and_keeps_options():
    assert tw.build_args(["teach"]) == ["basket.py", "teach", "--no-window"]
    assert tw.build_args(["teach", "--new"]) == ["basket.py", "teach", "--new", "--no-window"]
    assert tw.build_args(["test", "--no-window"]) == ["basket.py", "test", "--no-window"]   # 두 번 붙이지 않음


@pytest.mark.parametrize("argv", [[], ["zone"], ["view"]])
def test_build_args_only_teach_and_test(argv):
    """zone · view 는 창(마우스)이 필요해서 웹으로 못 함 → 쓰는 법 안내하고 멈춤"""
    with pytest.raises(SystemExit):
        tw.build_args(argv)


def test_peek_does_not_take_the_frame_from_teaching():
    """LatestFrame 이면 들고 있는 장을 복사만 → 가르치기 쪽 read() 의 '새 화면' 을 빼앗지 않음"""
    cap = types.SimpleNamespace(_cond=threading.Condition(), _frame=np.full((4, 4, 3), 7, np.uint8), _seen=0)
    f = tw.peek(cap)
    assert f[0, 0, 0] == 7 and f is not cap._frame and cap._seen == 0
    cap._frame = None
    assert tw.peek(cap) is None


def test_peek_plain_camera():
    cap = types.SimpleNamespace(read=lambda: (True, np.zeros((2, 2, 3), np.uint8)))
    assert tw.peek(cap).shape == (2, 2, 3)


def frame():
    return np.zeros((720, 1280, 3), np.uint8)


def test_draw_view_basket_in_zone_turns_zone_red():
    dets = [Det("basket", 0.9, 500, 400, (400, 300, 200, 200)), Det("car", 0.95, 640, 360, (300, 100, 700, 600))]
    v = tw.draw_view(frame(), dets, (269, 186, 545, 452), [], 30)
    assert v[186, 400].tolist() == [0, 0, 255]               # 정지 구역 테두리 = 빨강 (바구니가 안)
    assert v[300, 450].tolist() == [0, 255, 0]               # 바구니 상자 = 초록


def test_draw_view_basket_outside_zone_and_taught_spots():
    dets = [Det("basket", 0.8, 100, 650, (50, 600, 100, 100))]
    samples = [{"px": [700, 300]}, {"px": [900, 500]}]
    v = tw.draw_view(frame(), dets, (269, 186, 545, 452), samples, 30)
    assert v[186, 400].tolist() == [0, 220, 255]             # 구역 밖 → 노랑
    assert v[300, 700].tolist() == [255, 200, 0]             # 가르친 자리 점
    assert v[300, 730].tolist() == [255, 200, 0]             # 그 둘레 기준 원 (반지름 30)


def test_draw_view_without_basket_or_zone():
    v = tw.draw_view(frame(), [], None, [], 30)
    assert v.shape == (720, 1280, 3)


def test_to_jpeg_shrinks_to_800():
    jpg = tw.to_jpeg(frame())
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    assert img.shape[:2] == (450, 800)


def test_web_page_and_snapshot():
    latest = tw.Latest()
    server = tw.make_server(latest, port=0)                  # 빈 번호 아무거나
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        page = urllib.request.urlopen(base + "/", timeout=3).read().decode("utf-8")
        assert "/stream" in page and "가르치기" in page
        with pytest.raises(urllib.error.HTTPError):          # 아직 화면 없음 → 503
            urllib.request.urlopen(base + "/snapshot.jpg", timeout=3)
        latest.put(tw.to_jpeg(frame()))
        jpg = urllib.request.urlopen(base + "/snapshot.jpg", timeout=3).read()
        assert jpg[:2] == b"\xff\xd8"
    finally:
        server.shutdown()


def test_viewer_loop_makes_frames_with_fake_basket_module():
    """가짜 카메라 · 가짜 basket 모듈로 뒤 스레드가 jpeg 를 만드는지"""
    cap = types.SimpleNamespace(_cond=threading.Condition(), _frame=frame())
    fake_det = lambda img: [Det("basket", 0.9, 500, 400, (400, 300, 200, 200))]   # noqa: E731
    basket = types.SimpleNamespace(get_detector=lambda: fake_det, get_zone=lambda shape: (269, 186, 545, 452),
                                   load_settings=lambda: {"basket_samples": [{"px": [500, 400]}]}, snap_px=lambda: 30)
    latest, stop = tw.Latest(), threading.Event()
    t = threading.Thread(target=tw.viewer_loop, args=(cap, latest, basket, stop), daemon=True)
    t.start()
    for _ in range(50):
        if latest.get()[0] is not None:
            break
        threading.Event().wait(0.05)
    stop.set()
    t.join(timeout=2)
    assert latest.get()[0][:2] == b"\xff\xd8"
