"""YOLO(ONNX) 로 차 · 바구니 · 공 찾기 — GPU 서버에서 학습한 data/models/best.onnx 를 팔 Pi 의 CPU 로 돌린다.

    from detector import Detector
    det = Detector()                     # data/models/best.onnx
    found = det(frame)                   # [Det(name='car', conf=0.93, cx=…, cy=…, box=(x, y, w, h)), …] 큰 점수부터
    det.best(found, "basket")            # 그 이름 중 점수가 가장 높은 것 (없으면 None)

필요한 것: pip3 install --break-system-packages onnxruntime   (torch · ultralytics 는 필요 없다)

하는 일 (ultralytics 의 predict 와 같은 순서)
  1. 사진을 640x640 으로 — 학습 사진과 같은 방식으로 (stretch=True: 그냥 늘이기 / False: 비율 지키며 회색 여백).
     Roboflow v1 버전은 1280x720 을 640x640 으로 '늘여서' 만들었다 (가로가 눌린 사진) → 기본 stretch=True
  2. BGR → RGB, 0~1 로 나눠 모델에 넣는다
  3. 출력 (1, 4+클래스 수, 8400): 후보 8400개마다 가운데 x · y · 너비 · 높이 + 클래스별 점수
  4. 점수가 conf 이상인 후보만 → 같은 클래스끼리 많이 겹치는 것은 하나만 남긴다 (NMS)
  5. 좌표를 원래 사진 크기로 되돌린다
클래스 이름은 모델 파일 안에 저장돼 있어 자동으로 읽는다 (basket · blue_ball · car · red_ball)
"""
from __future__ import annotations

import ast
from dataclasses import dataclass

import numpy as np

from common import ROOT

MODEL_FILE = ROOT / "data" / "models" / "best.onnx"


@dataclass
class Det:
    name: str                  # 클래스 이름
    conf: float                # 점수 0~1
    cx: float                  # 가운데 (원래 사진 픽셀)
    cy: float
    box: tuple                 # (x, y, w, h) 원래 사진 픽셀


class Detector:
    def __init__(self, path=MODEL_FILE, conf: float = 0.4, iou: float = 0.5, threads: int = 3, stretch: bool = True):
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads                     # Pi 5 코어 4개 중 3개 (1개는 VNC · 카메라 · 팔용으로 남김)
        opts.inter_op_num_threads = 1
        self.sess = ort.InferenceSession(str(path), sess_options=opts, providers=["CPUExecutionProvider"])
        inp = self.sess.get_inputs()[0]
        self.input_name = inp.name
        self.size = int(inp.shape[2]) if isinstance(inp.shape[2], int) else 640
        meta = self.sess.get_modelmeta().custom_metadata_map
        names = ast.literal_eval(meta["names"]) if "names" in meta else {}
        self.names = {int(k): v for k, v in names.items()}
        self.conf, self.iou, self.stretch = conf, iou, stretch

    def prepare(self, frame):
        """size x size 사진으로 → (사진, 가로 비율 rx, 세로 비율 ry, 왼쪽 여백 dx, 위 여백 dy)"""
        import cv2
        h, w = frame.shape[:2]
        if self.stretch:                                        # 그냥 늘이기 (학습 사진과 같게)
            img = cv2.resize(frame, (self.size, self.size), interpolation=cv2.INTER_LINEAR)
            return img, self.size / w, self.size / h, 0, 0
        r = min(self.size / h, self.size / w)                   # 비율 지키며 회색 여백 (레터박스)
        nw, nh = int(round(w * r)), int(round(h * r))
        img = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_LINEAR)
        dx, dy = (self.size - nw) // 2, (self.size - nh) // 2
        out = np.full((self.size, self.size, 3), 114, np.uint8)
        out[dy:dy + nh, dx:dx + nw] = img
        return out, r, r, dx, dy

    def __call__(self, frame) -> list[Det]:
        import cv2
        img, rx, ry, dx, dy = self.prepare(frame)
        blob = np.ascontiguousarray(img[:, :, ::-1].transpose(2, 0, 1))[None].astype(np.float32) / 255.0
        out = self.sess.run(None, {self.input_name: blob})[0][0]        # (4 + 클래스 수, 후보 수)
        scores = out[4:].T                                               # (후보, 클래스)
        cls = scores.argmax(axis=1)
        conf = scores[np.arange(len(cls)), cls]
        keep = conf >= self.conf
        if not keep.any():
            return []
        xywh, cls, conf = out[:4].T[keep], cls[keep], conf[keep]
        # 640 사진 좌표 → 원래 사진 좌표
        cx = (xywh[:, 0] - dx) / rx
        cy = (xywh[:, 1] - dy) / ry
        bw, bh = xywh[:, 2] / rx, xywh[:, 3] / ry
        boxes = np.stack([cx - bw / 2, cy - bh / 2, bw, bh], axis=1)
        # NMS: 클래스마다 따로 (다른 클래스끼리는 겹쳐도 둔다 — 차 안의 바구니처럼)
        found = []
        for c in np.unique(cls):
            idx = np.where(cls == c)[0]
            kept = cv2.dnn.NMSBoxes(boxes[idx].tolist(), conf[idx].tolist(), self.conf, self.iou)
            for k in np.array(kept).reshape(-1):
                i = idx[int(k)]
                x, y, w, h = boxes[i]
                found.append(Det(self.names.get(int(c), str(int(c))), float(conf[i]),
                                 float(cx[i]), float(cy[i]), (int(x), int(y), int(w), int(h))))
        found.sort(key=lambda d: d.conf, reverse=True)
        return found

    @staticmethod
    def best(found, name):
        """found 중 name 인 것의 점수 1등 (없으면 None)"""
        return next((d for d in found if d.name == name), None)


COLORS = {"car": (255, 160, 0), "basket": (0, 220, 0), "red_ball": (0, 0, 255), "blue_ball": (255, 0, 0)}


def draw(img, found) -> None:
    """찾은 것마다 네모 · 이름 · 점수 (img 에 바로 그린다)"""
    import cv2
    for d in found:
        x, y, w, h = d.box
        c = COLORS.get(d.name, (255, 255, 255))
        cv2.rectangle(img, (x, y), (x + w, y + h), c, 2)
        label = f"{d.name} {d.conf:.2f}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 1)
        ty = max(th + 4, y - 4)
        cv2.rectangle(img, (x, ty - th - 4), (x + tw + 4, ty + 3), (0, 0, 0), -1)
        cv2.putText(img, label, (x + 2, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 1, cv2.LINE_AA)
