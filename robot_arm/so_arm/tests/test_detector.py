"""mission/detector.py 시험 — 가짜 ONNX 세션으로 (실제 모델 없이). 실제 모델이 있으면 그것도 한 번"""
import sys
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).parent.parent / "mission"))
import detector  # noqa: E402

NAMES = {0: "basket", 1: "blue_ball", 2: "car", 3: "red_ball"}


class FakeSession:
    """모델 대신: 640 사진 좌표로 정해 둔 후보들을 (1, 8, N) 모양으로 돌려준다"""
    def __init__(self, cands):
        self.cands = cands                                      # [(cx, cy, w, h, cls, conf), ...]

    def run(self, _, feeds):
        out = np.zeros((1, 8, max(1, len(self.cands))), np.float32)
        for i, (cx, cy, w, h, c, s) in enumerate(self.cands):
            out[0, :4, i] = (cx, cy, w, h)
            out[0, 4 + c, i] = s
        return [out]


def fake_detector(cands, stretch=True):
    d = detector.Detector.__new__(detector.Detector)
    d.sess, d.input_name, d.size, d.names = FakeSession(cands), "images", 640, NAMES
    d.conf, d.iou, d.stretch = 0.4, 0.5, stretch
    return d


def test_coordinates_back_to_1280x720_stretch():
    d = fake_detector([(320, 320, 64, 64, 0, 0.9)])            # 640x640 가운데 = 원래 사진 가운데
    found = d(np.zeros((720, 1280, 3), np.uint8))
    assert len(found) == 1 and found[0].name == "basket"
    assert (round(found[0].cx), round(found[0].cy)) == (640, 360)
    assert found[0].box == (576, 324, 128, 72)                  # 가로 2배 · 세로 1.125배로 되돌림


def test_coordinates_back_letterbox():
    d = fake_detector([(320, 320, 64, 36, 2, 0.9)], stretch=False)
    f = d(np.zeros((720, 1280, 3), np.uint8))[0]
    assert (round(f.cx), round(f.cy)) == (640, 360) and f.box[2] == 128


def test_low_scores_dropped_and_nms_per_class():
    d = fake_detector([(100, 100, 50, 50, 2, 0.9), (102, 101, 50, 50, 2, 0.8),   # 같은 차 두 번 → 하나
                       (100, 100, 20, 20, 0, 0.7),                                # 차 안의 바구니 → 남김
                       (500, 500, 20, 20, 3, 0.2)])                               # 점수 낮음 → 버림
    found = d(np.zeros((640, 640, 3), np.uint8))
    assert [f.name for f in found] == ["car", "basket"]
    assert detector.Detector.best(found, "basket").conf == pytest.approx(0.7)
    assert detector.Detector.best(found, "red_ball") is None


MODEL = Path(r"C:/Users/user/Desktop/best.onnx")


@pytest.mark.skipif(not MODEL.exists(), reason="실제 모델 없음")
def test_real_model_loads_names():
    pytest.importorskip("onnxruntime")
    d = detector.Detector(MODEL)
    assert set(d.names.values()) == {"basket", "blue_ball", "car", "red_ball"}
    assert d(np.zeros((720, 1280, 3), np.uint8)) == [] or True     # 빈 화면에서도 죽지 않음
