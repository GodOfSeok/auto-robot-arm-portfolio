"""mission/collect.py 시험 — 가짜 카메라 · 키 목록으로 (창 없이)"""
import sys
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).parent.parent / "mission"))
import collect  # noqa: E402


class Cam:
    def __init__(self):
        self.n = 0

    def read(self):
        self.n += 1
        return True, np.full((72, 128, 3), self.n % 256, np.uint8)


def test_space_saves_original_frames(tmp_path):
    saved = collect.loop(Cam(), out_dir=tmp_path, keys=[255, ord(" "), 255, ord("s"), ord("q")], window=False)
    files = sorted(tmp_path.glob("*.jpg"))
    assert saved == 2 and len(files) == 2
    img = cv2.imread(str(files[0]))
    assert img.shape == (72, 128, 3)                            # 원본 크기, 글자 없이


def test_auto_saves_every_interval(tmp_path):
    t = {"now": 0.0}

    def clock():
        t["now"] += 0.4                                         # 화면마다 0.4초 지난 셈
        return t["now"]
    saved = collect.loop(Cam(), out_dir=tmp_path, keys=[ord("a")] + [255] * 10 + [ord("q")], window=False,
                         every=0.7, clock=clock)
    assert 4 <= saved <= 6                                      # 0.7초마다 → 4.4초 동안 약 5장


def test_count(tmp_path):
    assert collect.count(tmp_path / "none") == 0
    collect.save_frame(np.zeros((8, 8, 3), np.uint8), tmp_path)
    assert collect.count(tmp_path) == 1
