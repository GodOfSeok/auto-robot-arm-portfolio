"""(A 담당) 로봇팔 그리퍼 카메라로 보는 일.

- 차(바구니 색 표시)가 정지 구역에 들어왔는지 / 떠났는지
- 바구니의 포스트잇 색 (red / blue)
- 공을 넣은 뒤 바구니 안에 공이 있는지

단독 실행하면 카메라 화면에 구역과 인식 결과를 그려서 보여준다 (튜닝용).
    python3 vision.py
    - 화면을 마우스로 클릭: 그 점의 HSV 값을 터미널에 출력 (색 범위 맞출 때)
    - s 키: 지금 화면을 snapshots/ 폴더에 저장
    - ESC: 끝내기
"""

import json
import os
import time
from collections import deque

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config", "vision.json")
COLORS = ("red", "blue")


def load_config(path=CONFIG_PATH):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


class StableFlag:
    """같은 결과가 N 프레임 연속으로 나와야 인정한다 (순간 오인식 거르기)."""

    def __init__(self, n):
        self.hist = deque(maxlen=n)

    def push(self, value):
        """value를 기록하고, 꽉 찬 기록이 전부 같으면 그 값을, 아니면 None."""
        self.hist.append(value)
        if len(self.hist) == self.hist.maxlen and len(set(self.hist)) == 1:
            return value
        return None

    def clear(self):
        self.hist.clear()


class Vision:
    def __init__(self, camera_index=None, config=None):
        self.cfg = config or load_config()
        cam = self.cfg.get("camera", {})
        if camera_index is None:
            camera_index = int(os.environ.get("ARM_CAMERA", cam.get("index", 0)))
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            raise RuntimeError(f"[vision] 카메라 {camera_index}번을 열 수 없음: USB 연결, "
                               f"ls /dev/video* 확인, 다른 프로그램이 쓰는지 확인")
        # 카메라가 지난 사진을 쌓아 두지 않게 대기 줄을 1장으로 (지원 안 하는 카메라도 있음)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if "width" in cam:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cam["width"])
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cam["height"])
        self.flush_frames = cam.get("flush_frames", 5)

        n = self.cfg["stable_frames"]
        self._marker = StableFlag(n["marker"])
        self._ball = StableFlag(n["ball"])
        self._arrive = StableFlag(n["arrive"])
        self._leave = StableFlag(n["leave"])

    # ---------- 기본 ----------
    def read(self):
        ok, frame = self.cap.read()
        return frame if ok else None

    def flush(self):
        """팔이 움직인 직후 호출: 움직이기 전에 찍혀 쌓인 사진을 버린다."""
        for _ in range(self.flush_frames):
            self.cap.grab()

    def close(self):
        self.cap.release()

    def reset(self):
        for s in (self._marker, self._ball, self._arrive, self._leave):
            s.clear()

    @staticmethod
    def _crop(frame, roi):
        x, y, w, h = roi
        return frame[y:y + h, x:x + w]

    def _mask(self, bgr, color):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = None
        for lo, hi in self.cfg["colors"][color]:
            m = cv2.inRange(hsv, np.array(lo), np.array(hi))
            mask = m if mask is None else (mask | m)
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))

    @staticmethod
    def _circularity(cnt):
        """1에 가까우면 동그라미(공), 낮으면 네모(포스트잇). 정사각형은 약 0.64."""
        area = cv2.contourArea(cnt)
        (_, _), r = cv2.minEnclosingCircle(cnt)
        circle_area = np.pi * r * r
        return area / circle_area if circle_area > 0 else 0

    def _blank_excluded(self, crop, roi):
        """road_exclude 구역(받침대 옆 공 자리 등)을 검게 칠해 아예 안 보이게 한다."""
        ox, oy = roi[0], roi[1]
        for x, y, w, h in self.cfg.get("road_exclude", []):
            x0, y0 = max(x - ox, 0), max(y - oy, 0)
            x1, y1 = max(x + w - ox, 0), max(y + h - oy, 0)
            crop[y0:y1, x0:x1] = 0
        return crop

    # ---------- 포스트잇 (네모) ----------
    def find_marker(self, frame, roi_key="basket_roi"):
        """ROI 안에서 가장 큰 '네모' 색 덩어리. (color, (cx, cy)) 또는 (None, None)."""
        roi = self.cfg[roi_key]
        crop = self._crop(frame, roi)
        if roi_key == "road_roi":
            crop = self._blank_excluded(crop.copy(), roi)
        best = (None, None, 0)
        for color in COLORS:
            cnts, _ = cv2.findContours(self._mask(crop, color), cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                area = cv2.contourArea(c)
                if area < self.cfg["marker_min_area"]:
                    continue
                if self._circularity(c) >= self.cfg["circle_threshold"]:
                    continue  # 동그라미 = 공이라 제외 (공을 포스트잇으로 읽으면 -20)
                if area > best[2]:
                    m = cv2.moments(c)
                    cx = int(m["m10"] / m["m00"]) + roi[0]
                    cy = int(m["m01"] / m["m00"]) + roi[1]
                    best = (color, (cx, cy), area)
        return best[0], best[1]

    def in_stop_zone(self, frame):
        """이 한 장에서 포스트잇 중심이 정지 구역 안에 있으면 True."""
        _, center = self.find_marker(frame, roi_key="road_roi")
        if center is None:
            return False
        x, y, w, h = self.cfg["stop_zone"]
        return x <= center[0] <= x + w and y <= center[1] <= y + h

    def car_arrived(self, frame):
        """여러 장 연속으로 정지 구역 안에 있을 때만 True (A1)."""
        return self._arrive.push(self.in_stop_zone(frame)) is True

    def car_left(self, frame):
        """도로 화면에서 포스트잇이 여러 장 연속으로 안 보이면 True (차가 떠남)."""
        color, _ = self.find_marker(frame, roi_key="road_roi")
        return self._leave.push(color is None) is True

    def stable_marker_color(self, frame):
        """여러 프레임 연속 같은 색일 때만 색을 돌려준다. 아니면 None (A3)."""
        color, _ = self.find_marker(frame)
        return self._marker.push(color)

    # ---------- 공 (동그라미) ----------
    def ball_seen(self, frame, color):
        """이 한 장에서 check_roi 안에 그 색 동그라미가 있으면 True."""
        crop = self._crop(frame, self.cfg["check_roi"])
        cnts, _ = cv2.findContours(self._mask(crop, color), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        return any(cv2.contourArea(c) >= self.cfg["ball_min_area"] and
                   self._circularity(c) >= self.cfg["circle_threshold"] for c in cnts)

    def ball_in_basket(self, frame, color):
        """check 자세에서 공이 연속 프레임으로 보이면 True (A6)."""
        return self._ball.push(self.ball_seen(frame, color)) is True

    # ---------- 튜닝 화면 ----------
    def draw(self, frame):
        out = frame.copy()
        for key, col in (("road_roi", (200, 200, 200)), ("stop_zone", (0, 255, 255)),
                         ("basket_roi", (255, 255, 0)), ("check_roi", (255, 0, 255))):
            x, y, w, h = self.cfg[key]
            cv2.rectangle(out, (x, y), (x + w, y + h), col, 1)
            cv2.putText(out, key, (x + 2, y + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1)
        for x, y, w, h in self.cfg.get("road_exclude", []):
            cv2.rectangle(out, (x, y), (x + w, y + h), (0, 0, 255), 1)
            cv2.putText(out, "exclude", (x + 2, y + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        (0, 0, 255), 1)
        color, center = self.find_marker(frame, roi_key="road_roi")
        if center:
            cv2.circle(out, center, 6, (0, 255, 0), -1)
        lines = [f"marker: {color}", f"in_stop_zone: {self.in_stop_zone(frame)}"]
        for c in COLORS:
            lines.append(f"ball {c} in check_roi: {self.ball_seen(frame, c)}")
        for i, text in enumerate(lines):
            cv2.putText(out, text, (10, 20 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 255, 0), 2)
        return out


def _tuning_view():
    v = Vision()
    state = {"frame": None}

    def on_click(event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and state["frame"] is not None:
            h, s, val = cv2.cvtColor(state["frame"], cv2.COLOR_BGR2HSV)[y, x]
            print(f"({x}, {y}) HSV = [{h}, {s}, {val}]")

    cv2.namedWindow("vision")
    cv2.setMouseCallback("vision", on_click)
    try:
        while True:
            f = v.read()
            if f is None:
                print("카메라를 읽을 수 없음")
                break
            state["frame"] = f
            cv2.imshow("vision", v.draw(f))
            key = cv2.waitKey(10) & 0xFF
            if key == 27:  # ESC
                break
            if key == ord("s"):
                os.makedirs(os.path.join(HERE, "snapshots"), exist_ok=True)
                path = os.path.join(HERE, "snapshots", time.strftime("%H%M%S.png"))
                cv2.imwrite(path, f)
                print(f"저장: {path}")
    finally:
        v.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    _tuning_view()
