"""화면에서 빨강 · 파랑 물체 찾기 — 어디에(중심 픽셀) · 얼마나 크게 · 얼마나 둥글게.

color.py 는 '정해진 자리(ROI)에 무슨 색이 있나' 를 본다. 여기는 '그 색이 화면 어디에 있나' 를 찾는다.
공을 화면의 목표 자리로 맞춰 집기, 바구니 찾기, 차가 다가오는지 보기에 쓴다.

    from soarm.vision import find_objects
    objs = find_objects(frame)          # 큰 것부터
    objs[0]   # Blob(color='red', cx=318.0, cy=242.5, area=2830.0, radius=30.1, circularity=0.88, box=(288, 212, 61, 61))

색 범위(HSV)는 color.py 의 DEFAULT_RANGES 를 같이 쓴다 → 한쪽을 맞추면 둘 다 맞는다.
cv2 · numpy 가 필요하다.
"""
from __future__ import annotations

import json
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path

from .color import DEFAULT_RANGES

BGR = {"red": (0, 0, 255), "blue": (255, 0, 0), "pink": (180, 105, 255)}     # 화면에 그릴 때 색
VISION_FILE = Path(__file__).resolve().parent.parent / "project" / "vision.json"   # 목표 자리 · 픽셀/cm (팔마다 다름)


def load_vision(path: Path = VISION_FILE) -> dict:
    """project/vision.json → dict (없으면 빈 dict)"""
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (FileNotFoundError, ValueError):
        return {}


def update_vision(path: Path = VISION_FILE, **fields) -> Path:
    """project/vision.json 에 fields 만 덮어쓴다 (다른 값은 그대로 둔다)"""
    data = load_vision(path)
    data.update(fields)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
    return path


@dataclass
class Blob:
    color: str                 # "red" · "blue"
    cx: float                  # 중심 (픽셀, 화면 왼쪽 위가 0,0)
    cy: float
    area: float                # 윤곽 안 넓이 (픽셀²). 가까울수록 · 클수록 크다
    radius: float              # 물체를 감싸는 가장 작은 원의 반지름 (픽셀)
    circularity: float         # 4π·넓이/둘레² — 원 1.0, 정사각형 0.79, 가늘고 길수록 0 에 가깝다
    box: tuple                 # 감싸는 사각형 (x, y, w, h)


BY_ID = Path("/dev/v4l/by-id")


def usb_cameras(by_id: Path = BY_ID) -> list[str]:
    """꽂힌 USB 카메라의 화면 장치 경로들 (예: /dev/v4l/by-id/usb-icSpring_icspring_camera_...-video-index0).
    이 이름은 USB 를 다시 꽂아도 그대로라, 번호(video0 · video1)가 바뀌어도 찾을 수 있다.
    video-index0 만 고른다: 카메라 하나가 장치를 2개 만드는데 두 번째(index1)는 화면이 아니라 정보용이다"""
    if not by_id.is_dir():
        return []
    return [str(p) for p in sorted(by_id.iterdir()) if p.name.endswith("video-index0")]


def open_cam(source=0, width: int = 640, height: int = 480, mjpg: bool = False):
    """카메라 열기. 형식 · 크기는 첫 장을 읽기 전에 정해야 한다.

    source: 번호(0) · '/dev/video0' · 영상 파일 경로.
    리눅스(Pi)는 V4L2 로 직접 연다. OpenCV 가 GStreamer 로 열면 연 뒤에 크기를 바꿀 때
    파이프라인이 깨진다 ('unable to start pipeline', 크기 0x0).
    """
    import cv2
    if isinstance(source, str) and os.path.isfile(source):
        cap = cv2.VideoCapture(source)                           # 영상 파일
    elif sys.platform == "win32" and isinstance(source, int):
        cap = cv2.VideoCapture(source, cv2.CAP_DSHOW)            # Windows 카메라
    else:
        cap = cv2.VideoCapture(source, cv2.CAP_V4L2)             # 리눅스 카메라
    if not cap.isOpened() and sys.platform != "win32" and not (isinstance(source, str) and os.path.isfile(source)):
        # USB 가 한 번 끊겼다 다시 잡히면 번호가 바뀐다 (video0 → video1). 꽂힌 USB 카메라를 이름으로 찾아 연다
        for path in usb_cameras():
            cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
            if cap.isOpened():
                print(f"[camera] {source} 를 열 수 없어 꽂힌 USB 카메라로 엽니다: {path}")
                break
    if not cap.isOpened():
        raise RuntimeError(f"카메라 {source} 를 열 수 없습니다 (ls /dev/video* 로 번호 확인, 다른 프로그램이 쓰는지 확인)")
    if mjpg:   # 큰 해상도는 MJPG(카메라가 압축해서 보냄)로 받아야 USB 로 빨리 온다. 기본 YUYV 는 1080p 에서 몇 fps 뿐
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    for _ in range(5):                                           # 처음 몇 장은 노출이 맞지 않아 버린다
        cap.read()
    return cap


class LatestFrame:
    """카메라를 뒤(스레드)에서 쉬지 않고 읽고, 가장 최근 화면 한 장만 들고 있다.

    cap.read() 를 그대로 쓰면 카메라 안에 쌓여 있던 '몇 장 전' 화면이 나온다 (팔이 움직인 뒤에도 잠깐 옛 화면).
    여기의 read() 는 '지난번 read() 뒤에 새로 찍힌 화면' 을 준다 → 늘 지금 화면. 쓰는 법은 cap 과 같다.
    """

    def __init__(self, cap, timeout: float = 2.0):
        import threading
        self.cap, self.timeout = cap, timeout
        self._frame, self._seq, self._seen = None, 0, 0
        self._cond = threading.Condition()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                continue
            with self._cond:
                self._frame, self._seq = frame, self._seq + 1
                self._cond.notify_all()

    def read(self):
        """(True, 새 화면) — timeout 초 안에 새 화면이 없으면 (False, None)"""
        with self._cond:
            if not self._cond.wait_for(lambda: self._seq > self._seen, timeout=self.timeout):
                return False, None
            self._seen = self._seq
            return True, self._frame.copy()

    def get(self, prop):
        return self.cap.get(prop)

    def release(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()


def color_mask(hsv, ranges):
    """HSV 영상에서 ranges([[lo, hi], ...]) 중 하나에라도 드는 픽셀 = 255"""
    import cv2
    import numpy as np
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    return mask


def find_objects(frame, ranges: dict | None = None, min_area: float = 150, roi=None) -> list[Blob]:
    """frame(BGR) 에서 색마다 덩어리를 찾아 큰 것부터 돌려준다.

    min_area: 이보다 작은 덩어리는 잡음으로 버린다 (640x480 기준 150 픽셀² ≈ 14x14)
    roi: (x, y, w, h) 를 주면 그 안에서만 찾는다. 돌려주는 좌표는 언제나 전체 화면 기준
    """
    import cv2
    ranges = ranges or DEFAULT_RANGES
    ox, oy = 0, 0
    if roi:
        ox, oy, w, h = [int(v) for v in roi]
        frame = frame[oy:oy + h, ox:ox + w]
    blur = cv2.GaussianBlur(frame, (5, 5), 0)                  # 픽셀 하나하나의 잡음을 뭉갠다
    hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    found = []
    for name, color_ranges in ranges.items():
        mask = color_mask(hsv, color_ranges)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)   # 열기: 작은 점(잡음)을 지운다
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # 닫기: 공의 반사광 같은 작은 구멍을 메운다
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if area < min_area:
                continue
            m = cv2.moments(c)                                  # 중심 = 1차 모멘트 / 넓이
            cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
            perimeter = cv2.arcLength(c, True)
            circ = 4 * math.pi * area / (perimeter * perimeter) if perimeter else 0.0
            _, radius = cv2.minEnclosingCircle(c)
            x, y, w, h = cv2.boundingRect(c)
            found.append(Blob(name, cx + ox, cy + oy, area, radius, min(circ, 1.0), (x + ox, y + oy, w, h)))
    found.sort(key=lambda b: b.area, reverse=True)
    return found


def biggest(blobs: list[Blob], color: str | None = None) -> Blob | None:
    """가장 큰 덩어리 (color 를 주면 그 색 중에서). 없으면 None"""
    for b in blobs:                                             # find_objects 가 이미 큰 것부터 정렬했다
        if color is None or b.color == color:
            return b
    return None


def draw_objects(img, blobs: list[Blob]) -> None:
    """찾은 덩어리마다 원 · 중심점 · 글자 (img 에 바로 그린다)"""
    import cv2
    for b in blobs:
        bgr = BGR.get(b.color, (255, 255, 255))
        c = (int(b.cx), int(b.cy))
        cv2.circle(img, c, int(b.radius), bgr, 2)
        cv2.circle(img, c, 3, bgr, -1)
        label = f"{b.color} {b.area:.0f} c{b.circularity:.2f}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        x, y = max(0, c[0] - int(b.radius)), max(th + 4, c[1] - int(b.radius) - 6)
        cv2.rectangle(img, (x - 2, y - th - 4), (x + tw + 2, y + 4), (0, 0, 0), -1)   # 검은 바탕 → 어디서나 보임
        cv2.putText(img, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
