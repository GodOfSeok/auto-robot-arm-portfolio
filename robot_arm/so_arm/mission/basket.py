"""차 바구니 — 대기 자세(wait)의 카메라 화면에서 바구니를 찾고, 그 화면 위치에 맞는 '공 떨어뜨리는 자세' 를 정한다.

    python3 mission/basket.py view --free     0) 카메라를 계속 보며 팔을 손으로 옮겨 wait 자세 맞추기 (s 로 저장)
    python3 mission/basket.py view       카메라 + 바구니 찾기 결과만 계속 보기 (팔은 wait 에서 가만히)
    python3 mission/basket.py learn      1) 바구니 사진 배우기 (wait 자세 카메라, 창에서 a 로 여러 장)
    python3 mission/basket.py learn --more    사진 더 추가 (예전 것 두고)
    python3 mission/basket.py teach      2) 떨어뜨리는 자리 예시 가르치기 (바구니를 여기저기 놓으며 3번 이상)
    python3 mission/basket.py teach --new     저장된 예시를 지우고 처음부터 (그냥 teach 는 늘 이어서 — 한 자리마다 바로 저장)
    python3 mission/basket.py check      저장한 예시 점검 (팔 · 카메라 안 씀): 서로 안 맞는 예시 · 높이 차이
    python3 mission/basket.py check --remove 2 5    그 번호 예시를 지우고 다시 점검
    python3 mission/basket.py check --snap 40       '가르친 자세 그대로' 기준(px)을 바꿔 저장하고 점검
    python3 mission/basket.py test       확인: 바구니를 놓고 Enter → 화면에서 찾아 그 위 떨어뜨리는 자세로 갔다가 wait 로
    python3 mission/basket.py zone       정지 구역 정하기: 바구니 가운데가 이 네모에 들어오면 run.py 가 차에 stop

바구니 찾기: data/models/best.onnx (GPU 서버에서 학습한 YOLO) 의 basket 상자 가운데 (초록 상자).
    teach 로 가르친 예시도, test · run.py 도 모두 이 기준 하나만 쓴다 (공 자리 · 손으로 지정한 자리는 섞지 않는다).
    YOLO 를 쓸 수 없을 때만 예전 방식 (배운 사진 · 템플릿 매칭)

원리 (카메라 화면에 맞춰 가르치기 — 팔이 혼자 재는 일은 없다)
  1. learn: wait 자세에서 보이는 바구니를 마우스로 감싸 여러 장 → data/basket_templates/*.png
     미션 때: 먼저 바구니 안 공(빨강 · 파랑)을 색으로 찾고, 그 둘레에서만 바구니 모양을 찾는다 (템플릿 매칭).
     화면 다른 곳의 '바구니 닮은 것' 에 속지 않는다. 둘레에서 바구니 모양이 약하게 잡히면 공 자리를 쓴다
  2. teach: 바구니를 한 자리에 놓으면 화면 위치(픽셀)를 재고 → 팔을 손으로 그 바구니 위 '공 떨어뜨리는 자세' 에
     두고 Enter → (화면 위치, 자세) 한 쌍 저장. 바구니를 다른 자리로 옮겨 가며 3번 이상 (data/mission.json basket_samples)
  3. 미션 때: 바구니 화면 위치가 가르친 예시와 snap_px (기본 30 px) 안이면 → **그 예시의 서보 값 그대로** 간다 (계산 없음).
     촘촘하게 가르칠수록 이 경우가 많아진다.
     가까운 예시가 없을 때만: 예시들로 '화면 위치 ↔ 손끝 위치 (앞뒤 · 좌우)' 관계를 맞춰 (1차 식) 손끝이 갈 자리를 정하고,
     높이 · 그리퍼 기울기는 예시들을 따라 (먼 자리는 덜 숙임) → 역기구학으로 관절 각도.
     둘 다 그다음 그리퍼 끝을 수직으로 drop_lift_cm 만큼 올리고 → 바구니 위 5 cm 를 거쳐 내려가서 놓는다.
     각도 제한은 서보의 캘리브레이션 범위뿐 (따로 막는 각도 없음)
"""
from __future__ import annotations

import argparse
import math
import sys
import time

import numpy as np

from common import ROOT, load_settings, save_settings, say, show, window_closed

from soarm.cartesian import Unreachable, rad_to_position, solve, tip_and_pitch

TEMPLATE_DIR = ROOT / "data" / "basket_templates"   # 배운 바구니 모양들 (팔마다 · 바구니마다 다름, git 에 안 올림)
MIN_SCORE = 0.5                 # 닮은 정도 (0~1). 화면 전체에서 찾을 때 이보다 낮으면 '바구니 없음'
NEAR_SCORE = 0.35               # 공 둘레에서만 찾을 때의 기준 (좁은 곳이라 낮아도 믿을 만함)
NEAR = 1.3                      # 공 둘레 = 공 가운데에서 바구니 사진 크기의 1.3배까지
BALL_MIN_AREA = 250             # 바구니 안 공으로 볼 최소 크기 (640x480 픽셀²)
SCALES = (0.85, 1.0, 1.15)      # 차가 조금 가깝거나 멀어 크게 · 작게 보여도 찾게
WORK = 0.5                      # 빠르게: 화면 · 사진을 절반으로 줄여서 비교
APPROACH_M = 0.05               # 떨어뜨리는 자세 위 5 cm 를 먼저 거친다 (바구니 테두리에 안 걸리게)
MIN_SAMPLES = 3                 # 화면 ↔ 손끝 관계를 맞추려면 예시가 3개 이상 (일직선이 아니게)
WIN = "basket"
MOVE_SPEED = 150                # 이 파일에서 팔을 옮기는 속도 (틱/초 ≈ 13°/s). 빠르면 12V 가 순간 모자라 토크가 꺼질 수 있다
_templates = None               # 불러 둔 바구니 모양들 (흑백 사진 조각 목록)
YOLO_CONF = 0.4                 # YOLO 점수 기준
_detector = "unset"             # YOLO (mission/detector.py). 처음 쓸 때 한 번 불러온다. None = 못 씀
_last_dets = []                 # 마지막 화면에서 YOLO 가 찾은 것 전부 (창에 그리기용)


def set_detector(det) -> None:
    """YOLO 를 바꿔 끼운다 (시험용 · 끄기: set_detector(None))"""
    global _detector
    _detector = det


def get_detector():
    """data/models/best.onnx 로 만든 YOLO, 못 쓰면 None (모델 없음 · onnxruntime 없음)"""
    global _detector
    if _detector == "unset":
        _detector = None
        try:
            from detector import MODEL_FILE, Detector
            if MODEL_FILE.exists():
                _detector = Detector(MODEL_FILE, conf=YOLO_CONF)
                say(f"바구니 찾기: YOLO ({MODEL_FILE.name})")
        except ImportError:
            say("바구니 찾기: onnxruntime 이 없어 YOLO 대신 사진 비교 (pip3 install --break-system-packages onnxruntime)")
    return _detector


def last_detections() -> list:
    """마지막 locate() 화면에서 YOLO 가 찾은 것 전부 (차 · 공 포함). YOLO 를 못 쓰면 빈 목록"""
    return list(_last_dets) if get_detector() is not None else []


# ── 정지 구역 (차를 세우는 자리) ───────────────────────────────────────────
def get_zone(frame_shape=None):
    """정지 구역 (x, y, w, h) — 바구니 가운데가 여기 들어오면 차에 stop. data/mission.json car_stop_zone.
    정한 적이 없으면 화면 가운데 1/3 (가로 · 세로)"""
    z = load_settings().get("car_stop_zone")
    if z:
        return tuple(int(v) for v in z)
    h, w = (frame_shape or (CAM_SIZE[1], CAM_SIZE[0]))[:2]
    return (w // 3, h // 3, w // 3, h // 3)


def in_zone(zone, cx, cy) -> bool:
    x, y, w, h = zone
    return x <= cx <= x + w and y <= cy <= y + h


def draw_zone(img, zone, active=False) -> None:
    """정지 구역 네모 (노랑, 바구니가 들어와 있으면 빨강)"""
    import cv2
    x, y, w, h = [int(v) for v in zone]
    color = (0, 0, 255) if active else (0, 220, 255)
    cv2.rectangle(img, (x, y), (x + w, y + h), color, 2)
    cv2.putText(img, "STOP ZONE", (x + 4, y + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)


def zone_setup(cap) -> None:
    """창에서 정지 구역 정하기. z = 마우스로 네모 그리기 → 저장, c = 기본값(가운데 1/3)으로, q = 끝
    차가 실제로 멈추는 자리는 stop 을 보낸 뒤 조금 더 간다 → 차가 오는 쪽으로 조금 앞당겨 그리면 된다"""
    import cv2
    say("정지 구역: z = 마우스로 네모 그리고 Enter (저장), c = 기본값으로, q = 끝. "
        "차가 stop 뒤 조금 더 가니, 차가 오는 쪽으로 조금 앞당겨 그리세요")
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 800, 450)
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        f = live_locate(frame)
        zone = get_zone(frame.shape)
        v = draw_found(frame, f)
        draw_zone(v, zone, bool(f and in_zone(zone, f["cx"], f["cy"])))
        cv2.putText(v, "z=draw zone  c=default  q=quit", (10, v.shape[0] - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        show(WIN, v)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27) or window_closed(WIN):
            break
        if key == ord("z"):
            box = cv2.selectROI(WIN, frame, showCrosshair=True)
            if box[2] >= 10 and box[3] >= 10:
                save_settings(car_stop_zone=[int(v) for v in box])
                say(f"정지 구역 저장: {list(box)}")
        if key == ord("c"):
            save_settings(car_stop_zone=None)
            say("정지 구역: 기본값 (화면 가운데 1/3)")
    cv2.destroyWindow(WIN)


def ready() -> bool:
    """바구니를 찾을 준비가 됐나 (YOLO 모델, 없으면 배운 사진)"""
    return get_detector() is not None or bool(get_templates())


# ── 카메라 · 바구니 찾기 ─────────────────────────────────────────────────
CAM_SIZE = (1280, 720)          # 그리퍼 카메라(icSpring)에서 가장 넓게 보이는 모드: MJPG 1280x720 30fps
                                # (640x480 · 800x600 은 가운데를 4:3 으로 잘라 좌우가 좁다)


def open_camera(camera=None, size=CAM_SIZE):
    """그리퍼 카메라를 가장 넓은 모드(MJPG 1280x720)로 열고, 늘 최신 화면을 주게 감싼다 (LatestFrame).
    바구니 찾기는 match 안에서 절반(640x360)으로 줄여서 하므로 느려지지 않는다"""
    import cv2

    from soarm.color import ColorConfig
    from soarm.vision import LatestFrame, open_cam
    cfg = ColorConfig.load()
    source = camera if camera else cfg.camera
    source = int(source) if isinstance(source, str) and source.isdigit() else source
    cap = open_cam(source, size[0], size[1], mjpg=True)
    got = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    if got != tuple(size):
        say(f"⚠ 카메라가 {size[0]}x{size[1]} 대신 {got[0]}x{got[1]} 로 열렸습니다")
    return LatestFrame(cap)


def check_size(cap) -> None:
    """바구니 사진 · 예시를 배운 해상도와 지금 카메라 해상도가 다르면 멈춘다 (화면 위치 · 크기가 다 달라짐)"""
    import cv2
    got = [int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))]
    learned = load_settings().get("basket_cam_size")
    if learned and list(learned) != got:
        sys.exit(f"바구니를 {learned[0]}x{learned[1]} 화면으로 배웠는데 지금은 {got[0]}x{got[1]} 입니다. "
                 "다시:  python3 mission/basket.py learn → teach")


def _gray(frame):
    import cv2
    return cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (5, 5), 0)


def cut_template(frame, box):
    """화면 frame 에서 box (x, y, w, h) 를 잘라 바구니 모양으로 (흑백)"""
    x, y, w, h = [int(v) for v in box]
    return _gray(frame)[y:y + h, x:x + w].copy()


def set_templates(tmpls) -> None:
    """바구니 모양들을 바꿔 끼운다 (None = 다음에 파일에서 다시 읽기)"""
    global _templates
    _templates = None if tmpls is None else list(tmpls)


def get_templates() -> list:
    """배운 바구니 모양들 (없으면 빈 목록). 처음 한 번 data/basket_templates/*.png 에서 읽는다"""
    global _templates
    if _templates is None:
        import cv2
        files = sorted(TEMPLATE_DIR.glob("*.png")) if TEMPLATE_DIR.exists() else []
        _templates = [t for t in (cv2.imread(str(f), cv2.IMREAD_GRAYSCALE) for f in files) if t is not None]
    return _templates


def save_templates(tmpls) -> None:
    """바구니 모양들을 data/basket_templates/000.png, 001.png ... 로 (예전 것은 지운다)"""
    import cv2
    TEMPLATE_DIR.mkdir(parents=True, exist_ok=True)
    for f in TEMPLATE_DIR.glob("*.png"):
        f.unlink()
    for i, t in enumerate(tmpls):
        cv2.imwrite(str(TEMPLATE_DIR / f"{i:03d}.png"), t)
    set_templates(tmpls)


def match(frame, tmpls=None, region=None):
    """화면에서 바구니와 가장 닮은 곳 → dict(cx, cy, box=(x, y, w, h), score 0~1). 사진이 없으면 None.
    region (x, y, w, h) 를 주면 그 안에서만 찾는다 (좌표는 언제나 화면 전체 기준).
    모양마다 크기를 3가지로 바꿔 가며, 화면 · 모양을 절반으로 줄여서 비교한다"""
    import cv2
    tmpls = get_templates() if tmpls is None else tmpls
    if not tmpls:
        return None
    ox = oy = 0
    if region is not None:
        H, W = frame.shape[:2]
        x0, y0 = max(0, int(region[0])), max(0, int(region[1]))
        x1, y1 = min(W, int(region[0] + region[2])), min(H, int(region[1] + region[3]))
        frame, ox, oy = frame[y0:y1, x0:x1], x0, y0
    g = cv2.resize(_gray(frame), None, fx=WORK, fy=WORK, interpolation=cv2.INTER_AREA)
    best = None
    for tmpl in tmpls:
        for sc in SCALES:
            f = sc * WORK
            t = cv2.resize(tmpl, None, fx=f, fy=f, interpolation=cv2.INTER_AREA)
            if t.shape[0] < 8 or t.shape[1] < 8 or t.shape[0] >= g.shape[0] or t.shape[1] >= g.shape[1]:
                continue
            res = cv2.matchTemplate(g, t, cv2.TM_CCOEFF_NORMED)
            _, score, _, (x, y) = cv2.minMaxLoc(res)
            if best is None or score > best["score"]:
                w, h = t.shape[1] / WORK, t.shape[0] / WORK
                best = {"cx": ox + x / WORK + w / 2, "cy": oy + y / WORK + h / 2, "score": float(score),
                        "box": (int(ox + x / WORK), int(oy + y / WORK), int(w), int(h))}
    return best


def find_balls(frame, n=4):
    """빨강 · 파랑 덩어리들 (큰 것부터 n 개) — 바구니 안 표시 공 후보"""
    from soarm.vision import find_objects
    h, w = frame.shape[:2]
    return find_objects(frame, min_area=BALL_MIN_AREA * (w * h) / (640 * 480))[:n]


LIVE_EVERY = 0.33               # 계속 보여 주는 창에서는 YOLO 를 0.33초에 한 번만 (Pi 가 멈추지 않게)
PACE = 0.1                      # 기다리는 반복(차 도착 · 떠남)에서 한 번 볼 때마다 쉬는 시간
_live = {"t": 0.0, "found": None}


def live_locate(frame):
    """창에 계속 보여 줄 때: YOLO 는 LIVE_EVERY 초에 한 번만 돌리고, 그 사이에는 마지막 결과를 쓴다
    (매 화면마다 돌리면 CPU 4개를 다 써서 VNC · 카메라까지 멈춘다)"""
    now = time.time()
    if get_detector() is None or now - _live["t"] >= LIVE_EVERY:
        _live["t"], _live["found"] = now, locate(frame)
    return _live["found"]


def target_mode() -> str:
    """저장한 예시가 어떤 방식으로 가르친 것인지 (data/mission.json 의 basket_target. 정한 적 없으면 yolo).
    예전에 'ball'(공 색) 로 가르친 예시는 YOLO 바구니 위치와 기준이 달라 쓸 수 없다 → samples_or_exit"""
    return load_settings().get("basket_target") or "yolo"


def samples_or_exit() -> list:
    """test · run · check 에서 쓸 떨어뜨리는 자리 예시. 예전 공 색 방식 예시면 멈추고 다시 가르치라고 알린다"""
    samples = load_settings().get("basket_samples") or []
    if samples and target_mode() == "ball":
        sys.exit(f"저장된 예시 {len(samples)}개는 예전 '공 색' 방식 (공 위치 기준) 입니다. "
                 "YOLO 바구니 위치로 다시 가르치세요:  python3 mission/basket.py teach --new")
    return samples


def locate(frame):
    """바구니 찾기 → dict(cx, cy, box, score, how, ball) 또는 None.
    YOLO 모델이 찾은 basket 상자 (점수가 가장 높은 것, how='yolo') 의 가운데. 못 찾으면 None —
    공 자리 등으로 대신하지 않는다 (가르친 기준이 'YOLO 바구니 가운데' 라 다른 기준이 섞이면 엉뚱한 곳에 간다).
    YOLO 를 쓸 수 없을 때만 예전 방식 (사진 비교)"""
    global _last_dets
    det = get_detector()
    if det is not None:
        _last_dets = det(frame)
        b = det.best(_last_dets, "basket")
        if b is None:
            return None
        return {"cx": b.cx, "cy": b.cy, "box": b.box, "score": b.conf, "how": "yolo", "ball": None}
    return locate_by_photos(frame)


def locate_by_photos(frame):
    """(예전 방식) 바구니 찾기 → dict(cx, cy, box, score, how, ball) 또는 None

    1) 빨강 · 파랑 공 후보들을 색으로 찾는다
    2) 후보마다 그 둘레에서만 바구니 모양을 찾아, 가장 닮은 곳 (기준 NEAR_SCORE) → how='basket'
       (바구니 밖에 다른 공이 있어도, 그 둘레엔 바구니가 없으니 점수가 낮다)
    3) 어느 후보 둘레에도 바구니 모양이 약하면: 화면 전체에서 바구니 모양 (기준 MIN_SCORE) → how='basket'
    4) 그것도 없으면 가장 큰 공 자리를 바구니로 (how='ball', 상자는 사진 크기만큼 공 둘레)"""
    tmpls = get_templates()
    balls = find_balls(frame)
    best = None
    if tmpls:
        th = max(t.shape[0] for t in tmpls) * max(SCALES)
        tw = max(t.shape[1] for t in tmpls) * max(SCALES)
        r = NEAR * max(th, tw)
        for ball in balls:
            f = match(frame, tmpls, region=(ball.cx - r, ball.cy - r, 2 * r, 2 * r))
            if f and f["score"] >= NEAR_SCORE and (best is None or f["score"] > best["score"]):
                best = dict(f, how="basket", ball=ball)
        if best:
            return best
        f = match(frame, tmpls)
        if f and f["score"] >= MIN_SCORE:
            return dict(f, how="basket", ball=None)
    if not balls:
        return None
    ball = balls[0]
    if tmpls:
        w, h = int(max(t.shape[1] for t in tmpls)), int(max(t.shape[0] for t in tmpls))
    else:
        w = h = int(4 * ball.radius)
    box = (int(ball.cx - w / 2), int(ball.cy - h / 2), w, h)
    return {"cx": ball.cx, "cy": ball.cy, "box": box, "score": 0.0, "how": "ball", "ball": ball}


def draw_found(frame, found, extra=""):
    """찾은 바구니 상자 · 공 · 어떻게 찾았나를 그린 사본 (초록 = 바구니 모양, 노랑 = 공 자리로, 회색 = 못 찾음)"""
    import cv2
    view = frame.copy()
    if get_detector() is not None:                              # YOLO 가 찾은 것 전부 (차 · 공도)
        from detector import draw
        draw(view, [d for d in _last_dets if d.name != "basket"])
    if found:
        color = (0, 255, 0) if found["how"] in ("basket", "yolo") else (0, 255, 255)
        x, y, w, h = found["box"]
        cv2.rectangle(view, (x, y), (x + w, y + h), color, 2)
        cv2.drawMarker(view, (int(found["cx"]), int(found["cy"])), color, cv2.MARKER_CROSS, 20, 2)
        if found.get("ball") is not None:
            b = found["ball"]
            cv2.circle(view, (int(b.cx), int(b.cy)), int(b.radius), (255, 255, 255), 1)
        label = {"yolo": f"basket (YOLO) {found['score']:.2f}", "basket": f"basket {found['score']:.2f}"}.get(
            found["how"], "basket = ball spot")
    else:
        color, label = (160, 160, 160), "no basket"
    cv2.putText(view, label + extra, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
    return view


def see_basket(cap, frames=5, show=None):
    """바구니를 여러 장에서 찾아 가운데값 → dict(cx, cy, box). 절반 넘게 못 찾으면 None"""
    for _ in range(3):                                          # 쌓여 있던 예전 사진 버리기
        cap.read()
    hits = []
    for _ in range(frames):
        ok, frame = cap.read()
        if not ok:
            continue
        f = locate(frame)
        if show:
            show(draw_found(frame, f))
        if f:
            hits.append(f)
    if len(hits) <= frames // 2:
        return None
    cx = float(np.median([h["cx"] for h in hits]))
    cy = float(np.median([h["cy"] for h in hits]))
    near = min(hits, key=lambda h: abs(h["cx"] - cx) + abs(h["cy"] - cy))
    return {"cx": cx, "cy": cy, "box": near["box"], "how": near["how"]}


def wait_for_basket(cap, stable=5, show=None, timeout=None):
    """바구니가 화면에 stable 장 연속 보일 때까지 기다린다 (= 차 도착) → see_basket 결과. timeout 초가 지나면 None"""
    count, t_end = 0, None if timeout is None else time.time() + timeout
    while t_end is None or time.time() < t_end:
        ok, frame = cap.read()
        if not ok:
            continue
        f = locate(frame)
        time.sleep(PACE)                                        # CPU 를 조금 쉬게 (Pi 가 멈추지 않게)
        if show:
            show(draw_found(frame, f, f"  waiting {count}/{stable}"))
        count = count + 1 if f else 0
        if count >= stable:
            return see_basket(cap, show=show)
    return None


def wait_until_gone(cap, frames=15, timeout=60.0, show=None) -> bool:
    """바구니가 frames 장 연속 안 보일 때까지 (= 차가 떠남). timeout 초 안에 안 떠나면 False"""
    gone, t_end = 0, time.time() + timeout
    while time.time() < t_end:
        ok, frame = cap.read()
        if not ok:
            continue
        f = locate(frame)
        time.sleep(PACE)
        if show:
            show(draw_found(frame, f, "  waiting to leave"))
        gone = gone + 1 if not f else 0
        if gone >= frames:
            return True
    return False


# ── 자세 · 손끝 ─────────────────────────────────────────────────────────
def positions_to_q(raw) -> np.ndarray:
    """서보 값 {1..5: 값} → 관절 각도 5개 (도, URDF 기준). Robot.joint_radians 와 같은 식"""
    from soarm.driver_sdk import JOINT_LIMITS, POS_CENTER, window_fraction
    q = []
    for sid in range(1, 6):
        lim = JOINT_LIMITS.get(sid) or {}
        pos = int(raw[sid] if sid in raw else raw[str(sid)])
        t = window_fraction(pos, lim)
        if t is not None and "rad_min" in lim and "rad_max" in lim:
            rad = lim["rad_min"] + t * (lim["rad_max"] - lim["rad_min"])
        else:
            rad = (pos - POS_CENTER) / 4095 * 2 * math.pi
        q.append(math.degrees(-rad if lim.get("invert") else rad))
    return np.array(q)


def fit_screen_to_tip(samples):
    """예시들 → '화면 위치 (cx, cy) → 손끝 (x, y)' 1차 식 A (3x2): [cx, cy, 1] @ A = [x, y]"""
    P = np.array([[s["px"][0], s["px"][1], 1.0] for s in samples])
    T = np.array([tip_and_pitch(positions_to_q(s["pos"]))[0][:2] for s in samples])
    A, *_ = np.linalg.lstsq(P, T, rcond=None)
    return A


def check_samples(samples) -> list[str]:
    """예시가 쓸 만한지. 문제 목록 (없으면 빈 목록)"""
    if len(samples) < MIN_SAMPLES:
        return [f"예시가 {len(samples)}개 (3개 이상, 바구니를 서로 다른 자리에)"]
    P = np.array([s["px"] for s in samples], float)
    spread = np.linalg.svd(P - P.mean(axis=0), compute_uv=False)
    if spread[-1] < 15:                                         # 화면에서 거의 한 줄로만 옮겼음
        return ["바구니를 한 줄로만 옮겼습니다. 앞뒤 · 좌우로 고루 (삼각형이 되게) 옮겨 가며 가르치세요"]
    return []


def sample_report(samples) -> list[dict]:
    """예시마다: 화면 위치 · 손끝 (cm) · 1차 식이 맞춘 자리와의 차이 (cm) · 빼고 맞췄을 때 차이 (cm).
    '빼고' = 그 예시 하나를 빼고 나머지로 식을 만든 뒤 그 자리를 맞혀 본 것 → 처음 보는 자리에서 얼마나 틀릴지"""
    tips = [tip_and_pitch(positions_to_q(s["pos"])) for s in samples]
    P = np.array([[s["px"][0], s["px"][1], 1.0] for s in samples])
    T = np.array([t[0][:2] for t in tips])
    A = fit_screen_to_tip(samples)
    rows = []
    for i, s in enumerate(samples):
        fit = float(np.linalg.norm(P[i] @ A - T[i])) * 100
        loo = None
        if len(samples) >= 4:                                   # 빼고도 3개 이상 남아야 식을 만든다
            rest = [x for j, x in enumerate(samples) if j != i]
            loo = float(np.linalg.norm(P[i] @ fit_screen_to_tip(rest) - T[i])) * 100
        rows.append({"n": i + 1, "px": [int(v) for v in s["px"]],
                     "tip_cm": [round(float(v) * 100, 1) for v in tips[i][0]],
                     "pitch": round(math.degrees(float(tips[i][1])), 1),
                     "fit_cm": round(fit, 1), "loo_cm": None if loo is None else round(loo, 1)})
    return rows


def remove_samples(numbers) -> list:
    """check --remove 2 5: 그 번호(1부터) 예시를 지우고 저장. 지운 것은 basket_samples_removed 에 남겨 둔다 (되살릴 수 있게)"""
    st = load_settings()
    samples = list(st.get("basket_samples") or [])
    bad = [n for n in numbers if not 1 <= n <= len(samples)]
    if bad:
        sys.exit(f"없는 번호: {bad} (예시는 1~{len(samples)}번)")
    gone = [samples[n - 1] for n in sorted(set(numbers))]
    keep = [x for i, x in enumerate(samples, 1) if i not in set(numbers)]
    save_settings(basket_samples=keep, basket_samples_removed=(st.get("basket_samples_removed") or []) + gone)
    say(f"예시 {sorted(set(numbers))}번을 지웠습니다 ({len(samples)} → {len(keep)}개). 번호가 새로 매겨집니다")
    return keep


def close_pairs(samples, limit_px=None) -> list:
    """화면에서 limit_px (기본 snap_px) 안으로 가까운 예시 쌍 → [(i, j, 화면 px 차이, 손끝 cm 차이)] (번호 1부터).
    같은 자리를 두 번 가르친 것: 손끝도 비슷하면 괜찮고, 손끝이 많이 다르면 하나는 잘못 가르친 것"""
    limit = snap_px() if limit_px is None else limit_px
    tips = [tip_and_pitch(positions_to_q(s["pos"]))[0] for s in samples]
    out = []
    for i in range(len(samples)):
        for j in range(i + 1, len(samples)):
            d_px = math.hypot(*np.subtract(samples[i]["px"], samples[j]["px"]))
            if d_px <= limit:
                out.append((i + 1, j + 1, d_px, float(np.linalg.norm(tips[i] - tips[j])) * 100))
    return out


def px_to_cm(samples):
    """화면 1 px 가 바닥에서 대략 몇 cm 인지 (예시들로 맞춘 1차 식의 평균 배율). 예시가 3개 안 되면 None"""
    if len(samples) < MIN_SAMPLES or check_samples(samples):
        return None
    A = fit_screen_to_tip(samples)
    return float(np.mean(np.linalg.svd(A[:2], compute_uv=False))) * 100


def nearest_sample(samples, px):
    """화면 위치 px 에 가장 가까운 예시 → (번호 1부터, 화면 거리 px). 예시가 없으면 (None, inf)"""
    if not samples:
        return None, math.inf
    dist = [math.hypot(*np.subtract(s["px"], px)) for s in samples]
    i = int(np.argmin(dist))
    return i + 1, float(dist[i])


def print_check(samples) -> None:
    """basket.py check: 저장한 예시 표 + 문제 알려 주기 (팔 · 카메라 안 씀)"""
    if not samples:
        sys.exit("저장된 예시가 없습니다:  python3 mission/basket.py teach")
    say(f"예시 {len(samples)}개 (방식: {target_mode()})")
    if len(samples) < MIN_SAMPLES:
        say(f"  ⚠ 3개 이상 필요합니다")
        return
    rows = sample_report(samples)
    say("  번호  화면(px)       손끝 x,y,z (cm)          기울기   식과 차이  빼고 맞힌 차이")
    for r in rows:
        loo = "-" if r["loo_cm"] is None else f"{r['loo_cm']:.1f} cm"
        say(f"  {r['n']:>3}  {str(r['px']):<13} {str(r['tip_cm']):<24} {r['pitch']:>6}°  {r['fit_cm']:>5.1f} cm   {loo}")
    zs = [r["tip_cm"][2] for r in rows]
    say(f"  높이: {min(zs):.1f} ~ {max(zs):.1f} cm")
    for p in check_samples(samples):
        say(f"  ⚠ {p}")
    bad = [r for r in rows if (r["loo_cm"] or r["fit_cm"]) > 3.0]
    if bad:
        # 예시가 적으면 틀린 예시 하나가 이웃 예시들의 '빼고 맞힌 차이' 도 같이 키운다 → 가장 큰 것 하나를 짚는다
        worst = max(rows, key=lambda r: r["loo_cm"] if r["loo_cm"] is not None else r["fit_cm"])
        say(f"  ⚠ 3 cm 넘게 어긋나는 예시: {[r['n'] for r in bad]} · 가장 의심되는 것: {worst['n']}번. "
            "그 예시 때 바구니를 잘못 찾았거나 자세가 어긋났을 수 있습니다")
    pairs = close_pairs(samples)
    cm = px_to_cm(samples)
    say(f"  가르친 자세 그대로 쓰는 기준: 화면에서 {snap_px():g} px 안"
        + (f" (이 카메라에서 약 {snap_px() * cm:.1f} cm)" if cm else "") + "  (바꾸기: check --snap 40)")
    for i, j, d_px, d_cm in pairs:
        warn = "  ⚠ 같은 자리인데 자세가 다름 — 하나는 틀렸을 수 있음 (check --remove 로 지우기)" if d_cm > 2.0 else ""
        say(f"  {i}번 · {j}번: 화면 {d_px:.0f} px 차이, 손끝 {d_cm:.1f} cm 차이{warn}")
    if not bad and not check_samples(samples):
        say("  ✓ 예시들이 서로 잘 맞습니다. 이제 test 로 확인하세요")


PITCH_FLEX_DEG = (10, -10, 20, -20, 30, -30)   # 먼 자리에 기울기 그대로는 못 가면 이만큼 바꿔 본다
LIFT_STEP_M = 0.005             # 수직으로 올릴 때 한 번에 0.5 cm 씩 (관절 끝에 걸리면 거기까지만)
DROP_LIFT_CM = 3.0              # 기본: 가르친 떨어뜨리는 높이보다 3 cm 위에서 놓는다


SNAP_PX = 30                    # 기본: 화면에서 가르친 예시와 30 px 안이면 그 예시 자세 그대로 (1280x720 화면 기준).
                                # 몇 cm 인지는 카메라 높이마다 다르다 → check 가 예시들로 'px 당 cm' 를 재서 알려 준다


def snap_px() -> float:
    """화면에서 이만큼(px) 안에 가르친 예시가 있으면 계산하지 않고 그 예시 자세로 간다. data/mission.json 의 snap_px"""
    return float(load_settings().get("snap_px", SNAP_PX))


def sample_positions(sample) -> dict:
    """예시에 저장한 서보 값 1~5 (파일에서 읽으면 번호가 글자라 둘 다 받는다)"""
    pos = sample["pos"]
    return {sid: int(pos[sid] if sid in pos else pos[str(sid)]) for sid in range(1, 6)}


def drop_lift_m() -> float:
    """떨어뜨릴 때 가르친 높이보다 얼마나 위로 (m). data/mission.json 의 drop_lift_cm (test --lift 로 바꿈)"""
    return float(load_settings().get("drop_lift_cm", DROP_LIFT_CM)) / 100


def drop_plan(samples, px) -> dict:
    """화면 위치 px → 떨어뜨리는 계획 dict. 못 가면 Unreachable
        drop   떨어뜨리는 자세 서보 값 1~5          above  그 위 5 cm (못 가면 None)
        tip    손끝 목표 (m)                        pitch  그리퍼 기울기 (rad)
        how    어떻게 정했나                        near   화면에서 가장 가까운 예시 번호 (1부터)
        near_px  그 예시까지 화면 거리 (px)         snapped  True = 가르친 자세 그대로
        lift   실제로 올린 높이 (m)                 blocked  더 못 올린 이유 (없으면 None)

    ① 화면에서 snap_px 안에 가르친 예시가 있으면: **그 예시의 서보 값 그대로** (계산 없음 — 가르친 대로 간다)
    ② 없으면 (가르친 자리들 사이): 예시들로 맞춘 '화면 위치 → 손끝' 1차 식 + 역기구학.
       높이 · 기울기는 예시 평균 → 안 되면 가장 가까운 예시의 것 → 그래도 안 되면 그 기울기를 ±10~30° 바꿔 본다
    그다음 둘 다 그 자세에서 그리퍼 끝을 기울기 그대로 수직으로만 drop_lift_cm 까지 올린다 (관절 끝에 걸리면 거기까지).
    범위 제한은 서보의 실제 캘리브레이션 범위뿐이다 (따로 막는 각도 없음)"""
    qs = [positions_to_q(s["pos"]) for s in samples]
    tips = [tip_and_pitch(q) for q in qs]
    dist = [math.hypot(*np.subtract(s["px"], px)) for s in samples]
    near = int(np.argmin(dist))
    lift = drop_lift_m()
    pos_near = sample_positions(samples[near])
    wrist_roll = pos_near[5]
    dp = 0
    if dist[near] <= snap_px():
        # ① 가르친 자세 그대로 — 사람이 손으로 바구니 위에 두었던 그 서보 값
        q = qs[near]
        drop = {sid: pos_near[sid] for sid in range(1, 5)}
        target = np.array(tips[near][0], float)
        pitch = float(tips[near][1])
        how, snapped = f"{near + 1}번 예시 자세 그대로", True
    else:
        # ② 가르친 자리들 사이 → 계산
        A = fit_screen_to_tip(samples)
        xy = np.array([px[0], px[1], 1.0]) @ A
        bases = [("평균", float(np.mean([t[0][2] for t in tips])), float(np.mean([t[1] for t in tips]))),
                 (f"{near + 1}번 예시", float(tips[near][0][2]), float(tips[near][1]))]
        # 먼저 기울기 그대로, 안 되면 가장 가까운 예시의 기울기에서 조금씩 바꿔 본다
        # (먼 자리는 덜 숙여야 팔이 닿는다. 공이 떨어질 위치(앞뒤 · 좌우 · 높이)는 그대로 지키고 각도만 양보)
        tries = [(h, z, pt, 0) for h, z, pt in bases]
        tries += [(bases[1][0], bases[1][1], bases[1][2] + math.radians(d), d) for d in PITCH_FLEX_DEG]
        err, found = None, False
        for how, z, pitch, dp in tries:
            target = np.array([xy[0], xy[1], z])
            try:
                q = solve(target, pitch, qs[near])              # 가장 가까운 예시에서 출발해 찾는다
                drop = {sid: rad_to_position(sid, math.radians(q[sid - 1])) for sid in range(1, 5)}
            except Unreachable as e:
                err = e
                continue
            found = True
            break
        if not found:
            t_near = tips[near][0] * 100
            raise Unreachable(f"{err} — 목표 손끝 ({xy[0] * 100:.1f}, {xy[1] * 100:.1f}) cm, "
                              f"가장 가까운 {near + 1}번 예시 손끝 ({t_near[0]:.1f}, {t_near[1]:.1f}) cm "
                              f"(화면 {dist[near]:.0f} px 떨어짐 → 이 근처에 예시를 더 가르치면 그 자세로 감)")
        if dp:
            how = f"{how}, 기울기 {dp:+d}°"
        snapped = False
    # 그 자세에서 그리퍼 끝을 기울기 그대로 수직으로만 LIFT_STEP_M 씩 올린다. 관절 끝에 걸리면 거기까지
    #    마지막 걸음은 남은 만큼만 (0.5 cm 로 안 나눠떨어지는 높이도 그대로 — 예: drop_lift_cm 2.8 = 3 cm 보다 2 mm 아래)
    raised, blocked = 0.0, None
    while raised < lift - 1e-6:
        step = min(LIFT_STEP_M, lift - raised)
        up = target + np.array([0, 0, raised + step])
        try:
            q2 = solve(up, pitch, q)                            # 바로 아래 자세에서 출발 → 조금만 바뀐다
            drop2 = {sid: rad_to_position(sid, math.radians(q2[sid - 1])) for sid in range(1, 5)}
        except Unreachable as e:
            blocked = str(e)
            break
        q, drop, raised = q2, drop2, raised + step
    target = target + np.array([0, 0, raised])
    drop[5] = wrist_roll
    try:
        qa = solve(target + np.array([0, 0, APPROACH_M]), pitch, q)
        above = {sid: rad_to_position(sid, math.radians(qa[sid - 1])) for sid in range(1, 5)}
        above[5] = wrist_roll
    except Unreachable:
        above = None
    return {"drop": drop, "above": above, "tip": target, "pitch": pitch, "how": how, "near": near + 1,
            "near_px": float(dist[near]), "snapped": snapped, "lift": raised, "blocked": blocked,
            "pitch_change": dp}


def describe_plan(plan) -> str:
    """test · run.py 가 찍는 한 줄: 어느 예시를 썼나 · 얼마나 떨어졌나 · 얼마나 올렸나"""
    t = plan["tip"] * 100
    msg = (f"  {plan['how']} (화면에서 가장 가까운 {plan['near']}번 예시까지 {plan['near_px']:.0f} px, "
           f"기준 {snap_px():g} px) · 손끝 ({t[0]:.1f}, {t[1]:.1f}, {t[2]:.1f}) cm · "
           f"올림 {plan['lift'] * 100:g} cm (원한 것 {drop_lift_m() * 100:g})")
    if plan["blocked"]:
        msg += f" · 더 못 올림: {plan['blocked']}"
    if not plan["above"]:
        msg += " · (위 5 cm 는 못 가서 바로 내려감)"
    if "travel_steps" in plan:
        msg += (f" · 높이 유지 이동 {plan['travel_steps']}걸음" if plan["travel_steps"]
                else " · ⚠ 높이 유지 이동 못 함 (한 번에 감)")
    return msg


def go_wait(bot, speed=MOVE_SPEED) -> None:
    """기본 자세로 바로 (토크 확인은 common.go_wait)"""
    import common
    common.go_wait(bot, speed)


# ── 높이 유지 이동 (차를 퍼올리지 않게) ───────────────────────────────────────
# wait → 바구니 위를 서보 값으로 한 번에 옮기면 관절 5개가 각자 같은 속도로 돌아서(도착 시간이 제각각),
# 중간에 손끝이 아래로 처졌다가 올라간다 (삽으로 퍼올리는 모양 → 그리퍼가 차를 밀어냄, 2026-11-11 실물).
# 그래서 손끝 길을 직접 정해 짧게 나눠 옮긴다. 기울기는 바구니 '위 높은 곳' 에서 미리 맞추고 내려갈 때는 그대로:
#   ① 지금 자리에서 똑바로 위로  ② 그 높이로 옆으로  ③ 그 자리에서 그리퍼 기울기 맞추기  ④ 똑바로 아래로 (놓는 자세까지)
# 걸음마다 관절 속도를 '움직일 양' 에 맞춰 나눠 줘서 모든 관절이 같이 도착 → 걸음 안에서도 손끝이 거의 곧게 간다.
# 걸음 사이에 멈추지 않는다: 거의 도착하면(LOOKAHEAD_DEG) 다음 걸음을 보낸다. 마지막 걸음만 끝까지 기다린다.
TRAVEL_STEP_M = 0.02            # 길을 2 cm 씩 촘촘히 계산 → 그중 처지지 않는 만큼 합쳐서 움직인다 (merge_steps)
TRAVEL_TURN_DEG = 10            # 옆으로 갈 거리가 없을 때만: 그 자리에서 기울기를 10° 씩
TRAVEL_CLEAR_M = 0.03           # 지나가는 높이 = 출발 · 도착 손끝 중 높은 쪽보다 3 cm 더 위 (못 가면 2 · 1 · 0 cm)
TRAVEL_SPEED = 300              # 높이 유지 이동의 가장 빠른 관절 속도 (틱/초 ≈ 26°/s, run.py FAST 와 같음).
                                # data/mission.json 의 travel_speed 로 바꾼다. 빠르면 12V 가 순간 모자라 토크가 꺼질 수 있다
LOOKAHEAD_DEG = 8.0             # 가장 늦은 관절이 목표 8° 안이면 다음 걸음 (멈췄다 가지 않게 — 한 번에 쭉 가는 느낌)
FINAL_FIX_TICKS = 15            # 마지막 걸음과 계획한 놓는 자세가 이만큼(≈1.3°) 안이면 고치는 움직임을 안 한다
MIN_JOINT_SPEED = 20            # 조금만 움직이는 관절도 이 속도는 준다 (0 = 서보에서 '최고 속도' 라 위험)
TRAVEL_PITCH_FLEX_DEG = (5, -5, 10, -10, 20, -20, 30, -30)


SPEED_SCALE = 1.0               # 팔 속도 배수 (run.py --speed · data/mission.json speed_scale 이 정한다). 길 · 자세는 그대로


def travel_speed() -> int:
    """높이 유지 이동의 가장 빠른 관절 속도 = travel_speed (기본 300) × SPEED_SCALE"""
    return int(load_settings().get("travel_speed", TRAVEL_SPEED) * SPEED_SCALE)


def _line(a, b, step):
    """a → b 를 step 이하 간격으로 나눈 점들 (a 는 빼고 b 는 넣는다). 거의 같은 자리면 빈 목록"""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = float(np.linalg.norm(b - a))
    if d < 1e-4:
        return []
    n = max(1, math.ceil(d / step))
    return [a + (b - a) * k / n for k in range(1, n + 1)]


def _turns(a, b, step_rad):
    """기울기 a → b 를 step 이하로 나눈 값들 (a 는 빼고 b 는 넣는다)"""
    d = abs(b - a)
    if d < math.radians(0.5):
        return []
    n = max(1, math.ceil(d / step_rad))
    return [a + (b - a) * k / n for k in range(1, n + 1)]


FLEX_ITERS = 30                 # 걸음은 짧아서 맞는 답은 몇 번 만에 나온다. 안 되는 기울기는 일찍 포기 (Pi 에서 계산이 느림)


def _solve_flex(p, pitch, q, first=0.0):
    """손끝 자리 p 는 꼭 지키고, 기울기는 못 맞추면 조금씩 양보한다 (지나가는 길에선 자리가 중요 — 차에 닿느냐).
    first: 바로 앞 걸음에서 통한 양보(도)를 먼저 해 본다 → 실패 계산이 줄어 빠르다. (관절 각도, 쓴 양보) 를 돌려준다"""
    err = None
    for d in dict.fromkeys((first, 0.0) + TRAVEL_PITCH_FLEX_DEG):
        try:
            return solve(p, pitch + math.radians(d), q, iters=FLEX_ITERS), d
        except Unreachable as e:
            err = err or e
    raise err


def travel_path(q_from, tip_to, pitch_to, roll_from, roll_to, clear=TRAVEL_CLEAR_M, step=TRAVEL_STEP_M) -> list:
    """관절 각도 q_from (도) 의 손끝 → tip_to (m, 기울기 pitch_to) 를 '위로 → 옆으로 → 기울기 맞추기 → 아래로' 가는
    서보 값 {1..5} 목록 (마지막 = tip_to). 손목 회전(5)은 옆으로 가는 동안 조금씩 바꾼다.
    wait 가 팔이 닿는 끝 근처로 높으면 clear 만큼 더 못 올라간다 → 3 · 2 · 1 · 0 cm 차례로 줄여 본다
    (0 cm = 출발 · 도착 중 높은 쪽 높이 그대로 옆으로 — 그래도 둘보다 아래로는 안 내려간다). 다 안 되면 Unreachable"""
    tip0, pitch0 = tip_and_pitch(q_from)
    tip0, tip_to = np.asarray(tip0, float), np.asarray(tip_to, float)
    q0 = np.asarray(q_from, float)
    err = None
    for c in (clear, clear * 2 / 3, clear / 3, 0.0):
        top = max(tip0[2], tip_to[2]) + c
        try:                                                    # 먼저 가장 높은 두 점만 빨리 확인 (안 되면 낮춰서)
            _solve_flex(np.array([tip0[0], tip0[1], top]), pitch0, q0)
            return _travel_path(q0, tip0, pitch0, tip_to, pitch_to, roll_from, roll_to, top, step)
        except Unreachable as e:
            err = e
    raise err


def _travel_path(q0, tip0, pitch0, tip_to, pitch_to, roll_from, roll_to, z, step) -> list:
    up, over = np.array([tip0[0], tip0[1], z]), np.array([tip_to[0], tip_to[1], z])
    pts = [(p, pitch0, 0.0) for p in _line(tip0, up, step)]                       # ① 위로 (기울기 그대로)
    side = _line(up, over, step)
    # ② 높은 곳에서 옆으로 가며 기울기 · 손목을 조금씩 목표로 (바구니 위에 도착하면 이미 놓는 기울기 → 그 자리에서 또 안 움직임)
    pts += [(p, pitch0 + (pitch_to - pitch0) * (k + 1) / len(side), (k + 1) / len(side)) for k, p in enumerate(side)]
    if not side:                                                # 옆으로 갈 거리가 없으면 그 자리에서 기울기만
        pts += [(over, pt, 1.0) for pt in _turns(pitch0, pitch_to, math.radians(TRAVEL_TURN_DEG))]
    pts += [(p, pitch_to, 1.0) for p in _line(over, tip_to, step)]               # ③ 똑바로 아래로
    q, qs, rolls, d = q0, [], [], 0.0
    for p, pt, f in pts:
        q, d = _solve_flex(p, pt, q, d)                         # 바로 앞 점에서 출발 → 조금만 바뀐다
        qs.append(q)
        rolls.append(int(round(roll_from + (roll_to - roll_from) * f)))
    keep = merge_steps(q0, qs)                                  # 처지지 않는 만큼 걸음을 합쳐 움직이는 횟수를 줄인다
    path = []
    for k in keep:
        pos = {sid: rad_to_position(sid, math.radians(qs[k][sid - 1])) for sid in range(1, 5)}
        pos[5] = rolls[k]
        path.append(pos)
    return path


MERGE_DEV_M = 0.01              # 걸음을 합칠 때: 손끝이 원래 정한 길에서 1 cm 넘게 벗어나면 안 합친다
MERGE_DROP_M = 0.002            # · 그 구간의 가장 낮은 점보다 2 mm 넘게 아래로 처지면 안 합친다 (차를 퍼올리지 않게)
MERGE_SAMPLES = 12


def _dist_to_polyline(p, line) -> float:
    best = math.inf
    for a, b in zip(line, line[1:]):
        ab = b - a
        t = 0.0 if float(ab @ ab) < 1e-12 else min(1.0, max(0.0, float((p - a) @ ab / (ab @ ab))))
        best = min(best, float(np.linalg.norm(p - (a + t * ab))))
    return best if len(line) > 1 else float(np.linalg.norm(p - line[0]))


def _segment_ok(qa, qb, line) -> bool:
    """관절 속도를 맞춰 qa → qb 로 한 번에 가면 (관절이 같이 = 관절 각도가 곧게) 손끝이 line(원래 정한 길) 을
    벗어나지 않고 그 길의 가장 낮은 점보다 아래로 안 처지나"""
    floor = min(float(t[2]) for t in line) - MERGE_DROP_M
    for k in range(1, MERGE_SAMPLES):
        tip = np.asarray(tip_and_pitch(qa + (qb - qa) * k / MERGE_SAMPLES)[0], float)
        if tip[2] < floor or _dist_to_polyline(tip, line) > MERGE_DEV_M:
            return False
    return True


def merge_steps(q0, qs) -> list:
    """촘촘한 걸음들(qs) 중 남길 번호. 지금 자리에서 '한 번에 가도 길에서 안 벗어나는' 가장 먼 걸음으로 건너뛴다.
    → 똑바로 길게 가도 되는 곳은 한 번에, 휘어지는 곳(위로 → 옆으로 꺾이는 곳 등)만 나눠서. 마지막 걸음은 늘 남긴다"""
    if not qs:
        return []
    tips = [np.asarray(tip_and_pitch(q)[0], float) for q in qs]
    keep, i, cur, cur_tip = [], -1, np.asarray(q0, float), np.asarray(tip_and_pitch(q0)[0], float)
    while i < len(qs) - 1:
        j = i + 1
        for cand in range(len(qs) - 1, i + 1, -1):              # 가장 먼 것부터
            if _segment_ok(cur, np.asarray(qs[cand], float), [cur_tip] + tips[i + 1:cand + 1]):
                j = cand
                break
        keep.append(j)
        i, cur, cur_tip = j, np.asarray(qs[j], float), tips[j]
    return keep


def sync_speeds(cur: dict, goal: dict, top: int) -> dict:
    """관절마다 속도를 '움직일 양' 에 비례해서 → 모든 관절이 같이 도착 (가장 많이 움직이는 관절 = top)"""
    moves = {sid: abs(int(goal[sid]) - int(cur.get(sid) or goal[sid])) for sid in goal}
    biggest = max(moves.values()) or 1
    return {sid: max(MIN_JOINT_SPEED, int(round(top * m / biggest))) for sid, m in moves.items()}


def _send(bot, goal: dict, speeds: dict) -> None:
    """서보 값 goal 을 관절마다 다른 속도로 보낸다 (Robot._move_positions 는 모든 관절이 같은 속도).
    팔 Pi 의 soarm 이 달라 관절별 속도를 못 쓰면 예전처럼 한 속도로 (가장 빠른 관절 속도)"""
    if not all(hasattr(bot, a) for a in ("_require_locked", "_set_speed", "_clamp", "driver")):
        bot._move_positions(goal, max(speeds.values()))
        return
    bot._require_locked(list(goal))
    for sid, sp in speeds.items():
        bot._set_speed(sid, sp)
    goals = {sid: bot._clamp(sid, p) for sid, p in goal.items()}
    bot._goals = goals
    bot.driver.set_all_positions(goals)


def _close_enough(bot, goal, tol_deg, timeout=3.0):
    """모든 관절이 목표 tol_deg 안이면 None. timeout 이 지나면 가장 늦은 관절 (번호, 남은 도)"""
    tol = tol_deg / 360.0 * 4095
    end = time.time() + timeout
    while True:
        pos = bot.positions()
        far = {s: abs(pos[s] - g) for s, g in goal.items() if pos.get(s) is not None}
        if far and all(v <= tol for v in far.values()):
            return None
        if time.time() >= end:
            s = max(far, key=far.get) if far else None
            return (s, far[s] / 4095 * 360) if s else (None, 0.0)
        time.sleep(0.01)


def _follow(bot, path, top_speed, on_step=None) -> None:
    """걸음들을 이어서: 관절 속도를 맞춰 보내고, 거의 도착하면 다음 걸음. 마지막 걸음은 끝까지 기다린다
    on_step(goal): 걸음마다 (거의) 도착한 뒤 부른다 — leave_drop 이 '충분히 올라갔나' 볼 때"""
    cur = bot.positions()
    for i, goal in enumerate(path):
        if i and on_step:                                       # 앞 걸음에 거의 도착 → 그 걸음 높이로 판단
            on_step(path[i - 1])
        t0 = time.time()
        _send(bot, goal, sync_speeds(cur, goal, top_speed))
        if i < len(path) - 1:
            late = _close_enough(bot, goal, LOOKAHEAD_DEG)
            if late:                                            # 걸음 사이에 멈칫하는 이유를 보이게
                say(f"    걸음 {i + 1}: 3초 안에 도착 못 함 — 관절 {late[0]} 이 {late[1]:.0f}° 남음")
        else:
            bot.wait_until_settled(timeout=10)
        say(f"    걸음 {i + 1}/{len(path)}: {time.time() - t0:.1f}초")
        cur = goal
    if path and on_step:
        on_step(path[-1])


def _travel(bot, tip_to, pitch_to, roll_to, what, on_step=None) -> list:
    """지금 자세에서 tip_to 까지 높이 유지 이동. 길을 못 만들면 알리고 빈 목록 (예전처럼 한 번에 가게)"""
    pos = bot.positions()
    t0 = time.time()
    try:
        path = travel_path(positions_to_q(pos), tip_to, pitch_to, int(pos[5]), int(roll_to))
    except Unreachable as e:
        say(f"  ⚠ {what}: 높이 유지 이동 길을 못 만들어 한 번에 갑니다 ({e})")
        return []
    say(f"  {what}: 계산 {time.time() - t0:.1f}초 · 손끝 길 (cm) " + " → ".join(
        _cm(tip_and_pitch(q)[0]) for q in [positions_to_q(pos)] + [positions_to_q(p) for p in path]))
    _follow(bot, path, travel_speed(), on_step)
    return path


def _cm(tip) -> str:
    x, y, z = (float(v) * 100 for v in tip)
    return f"({x:.0f},{y:.0f},{z:.0f})"


def go_drop(bot, samples, px, speed=None, need_path=False) -> dict:
    """화면 위치 px 의 바구니 위로: 높이 유지 이동 (위 → 옆 → 기울기 → 아래) 으로 떨어뜨리는 자세까지.
    쓴 계획(drop_plan)을 돌려준다. plan['home'] = 출발한 자세 → leave_drop 이 같은 길로 돌아갈 때. 못 가면 Unreachable
    need_path: 높이 유지 길을 못 만들면 움직이지 않고 Unreachable (공 받침대에서 바로 갈 때 — 한 번에 휘두르면 차를 칠 수 있음)"""
    from soarm.safety import ensure_locked
    plan = drop_plan(samples, px)
    ensure_locked(bot, [1, 2, 3, 4, 5])                         # 그 사이 토크가 꺼졌으면 다시 켜고 알려 준다
    start = bot.positions()
    tip0, pitch0 = tip_and_pitch(positions_to_q(start))
    plan["home"] = {"tip": np.asarray(tip0, float), "pitch": float(pitch0), "roll": int(start[5]),
                    "pos": {sid: int(start[sid]) for sid in range(1, 6)}}
    path = _travel(bot, plan["tip"], plan["pitch"], plan["drop"][5], "바구니로")   # 놓는 자세까지 곧게 내려감
    if need_path and not path:                                  # _travel 은 길을 못 만들면 움직이지 않고 [] → 여기서 멈춤
        raise Unreachable("높이 유지 길을 못 만듦 (바로 가지 않음)")
    plan["path"] = path                                        # leave_drop 이 거꾸로 따라 돌아간다
    plan["travel_steps"] = len(path)
    if not path and plan["above"]:                              # 길을 못 만들었을 때만 예전처럼 (위 5 cm → 놓는 자세)
        bot._move_positions(plan["above"], speed)
        bot.wait_until_settled(timeout=10)
    ensure_locked(bot, [1, 2, 3, 4, 5])
    now = bot.positions()
    off = max(abs(int(now[sid]) - int(plan["drop"][sid])) for sid in range(1, 6))
    if path and off <= FINAL_FIX_TICKS:                         # 마지막 걸음이 이미 놓는 자세 → 더 안 움직임
        pass
    elif path:                                                  # 계획한 서보 값 그대로 (조금 · 같이 도착)
        _send(bot, plan["drop"], sync_speeds(now, plan["drop"], travel_speed()))
    else:
        bot._move_positions(plan["drop"], speed)
    bot.wait_until_settled(timeout=10)
    return plan


def pose_positions(bot, name) -> dict:
    """저장한 자세 name 의 서보 값 1~5 (그리퍼 6 은 빼고)"""
    from soarm.robot import deg_to_pos
    a = bot.poses()[name]["angles"]
    return {sid: int(deg_to_pos(a[sid] if sid in a else a[str(sid)])) for sid in range(1, 6)}


def raised_pose(bot, name, dz_m) -> dict:
    """저장한 자세 name 에서 그리퍼 끝만 dz_m 만큼 위(+)/아래(-)로 옮긴 서보 값 1~5 (기울기 · 손목 그대로).
    1 mm 처럼 손으로 맞추기 힘든 높이를 다시 가르치지 않고 고칠 때. 못 가면 Unreachable"""
    pos = pose_positions(bot, name)
    q = positions_to_q(pos)
    tip, pitch = tip_and_pitch(q)
    q2 = solve(np.asarray(tip, float) + np.array([0, 0, dz_m]), pitch, q)
    out = {sid: rad_to_position(sid, math.radians(q2[sid - 1])) for sid in range(1, 5)}
    out[5] = pos[5]
    return out


def go_pose_raised(bot, name, dz_m, speed=None) -> None:
    """저장한 자세 name 으로 가되 그리퍼 끝을 dz_m 만큼 위로. dz 가 0 이거나 계산이 안 되면 저장한 자세 그대로"""
    if abs(dz_m) < 1e-5:
        bot.go_pose(name, speed)
        return
    try:
        goal = raised_pose(bot, name, dz_m)
    except Unreachable as e:
        say(f"  ⚠ {name} 를 {dz_m * 1000:+.0f} mm 옮길 수 없어 저장한 자세 그대로 ({e})")
        bot.go_pose(name, speed)
        return
    bot._move_positions(goal, speed)
    bot.wait_until_settled(timeout=10)


def travel_to_pose(bot, name, speed=None) -> list:
    """저장한 자세 name 으로 높이 유지 이동 (위로 → 그 높이로 옆으로 → 아래로) 한 뒤 그 자세 그대로.
    wait ↔ above_red · above_blue 처럼 먼 이동에서 중간에 팔이 처져 차 · 공 받침대에 닿지 않게 (2026-11-11 실물).
    길을 못 만들면 알리고 예전처럼 go_pose 한 번 (멈추지 않음). 그리퍼는 그대로 둔다"""
    from soarm.safety import ensure_locked
    ensure_locked(bot, [1, 2, 3, 4, 5])
    goal = pose_positions(bot, name)
    tip, pitch = tip_and_pitch(positions_to_q(goal))
    path = _travel(bot, tip, pitch, goal[5], name)
    bot.go_pose(name, speed or travel_speed())                  # 마지막 걸음 → 저장한 자세 그대로 (보통 아주 조금)
    return path


GO_CLEAR_CM = 3.0               # 공을 놓은 자리보다 이만큼 위로 빠지면 차에 먼저 go (run.py go_early). data/mission.json go_clear_cm


def go_clear_m() -> float:
    return float(load_settings().get("go_clear_cm", GO_CLEAR_CM)) / 100


def leave_drop(bot, plan, speed=None, on_clear=None) -> None:
    """공을 놓은 뒤: 똑바로 위로 → 기울기 → 그 높이로 출발한 자리 위까지 → 내려가서 wait.
    (그냥 go_wait 면 오는 길에 또 처져 차를 침)
    on_clear(): 놓은 자리보다 go_clear_cm 위로 올라간 걸음에서 한 번 부른다 (차에 먼저 go — 팔이 wait 로 가는 동안 차가 출발).
                높이를 못 재거나 그만큼 안 올라가면 wait 에 도착한 뒤 부른다 (예전과 같은 때)"""
    from soarm.safety import ensure_locked
    fired = [on_clear is None]

    def fire():
        if not fired[0]:
            fired[0] = True
            on_clear()

    z0 = float(np.asarray((plan or {}).get("tip", [0, 0, 0]), float)[2]) if plan and "tip" in plan else None

    def on_step(goal):
        if fired[0] or z0 is None:
            return
        try:
            z = float(tip_and_pitch(positions_to_q(goal))[0][2])
        except Exception:                                       # 못 재면 예전처럼 wait 에서
            return
        if z - z0 >= go_clear_m() - 1e-6:
            say(f"  공 놓은 자리보다 {(z - z0) * 100:.1f} cm 위 → 차에 먼저 go")
            fire()

    home = (plan or {}).get("home")
    if home is not None and plan.get("back_to"):
        # 공 받침대에서 바로 왔음 (run.py direct_place) → 온 길(받침대 쪽)이 아니라 저장한 자세(wait)로 높이 유지 이동.
        # 길의 처음이 '똑바로 위로' 라 on_step 이 go_clear_cm 에서 차에 먼저 go
        ensure_locked(bot, [1, 2, 3, 4, 5])
        goal = pose_positions(bot, plan["back_to"])
        tip, pitch = tip_and_pitch(positions_to_q(goal))
        _travel(bot, tip, pitch, goal[5], f"{plan['back_to']} 로", on_step)
    elif home is not None:
        ensure_locked(bot, [1, 2, 3, 4, 5])
        if plan.get("path"):                                    # 온 길을 거꾸로 (계산 없이 바로 — 빠르다)
            say("  wait 로: 온 길을 거꾸로")
            _follow(bot, list(reversed(plan["path"][:-1])) + [home["pos"]], travel_speed(), on_step)
        else:
            _travel(bot, home["tip"], home["pitch"], home["roll"], "wait 로", on_step)
    go_wait(bot, max(speed or MOVE_SPEED, travel_speed()) if home is not None else (speed or MOVE_SPEED))
    fire()


# ── 가르치기 ─────────────────────────────────────────────────────────────
def learn_photos(cap, keep=False):
    """창에서 바구니 모양을 여러 장 배운다 → 모양 목록

    a      지금 화면을 멈추고 바구니를 마우스로 감싸 Enter → 한 장 추가
    d      마지막 한 장 지우기
    Enter  끝 (한 장 이상 있어야)
    지금까지 배운 사진으로 찾은 상자 · 점수가 계속 보인다 (초록 = 찾음, 빨강 = 못 찾음 → 그 자리에서 한 장 더)
    """
    import cv2
    tmpls = list(get_templates()) if keep else []
    say("바구니 사진 배우기: 바구니를 여기저기 · 돌려서 · 공 있을 때 · 없을 때 놓아 가며 a 로 한 장씩. "
        "빨간 상자(못 찾음)가 뜨는 자리일수록 한 장 더. 다 했으면 Enter")
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 800, 450)
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            set_templates(tmpls)                                # 지금까지 배운 사진으로 찾아 보기
            view = draw_found(frame, live_locate(frame))
            cv2.putText(view, f"photos {len(tmpls)}   a=add  d=undo  Enter=done", (10, view.shape[0] - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            show(WIN, view)
            key = cv2.waitKey(30) & 0xFF
            if key == ord("a"):
                box = cv2.selectROI(WIN, frame, showCrosshair=True)
                if box[2] >= 10 and box[3] >= 10:
                    tmpls.append(cut_template(frame, box))
                    say(f"  {len(tmpls)}번째 사진 ({box[2]}x{box[3]} 픽셀)")
            elif key == ord("d") and tmpls:
                tmpls.pop()
                say(f"  지움 → {len(tmpls)}장")
            elif key in (13, 10) and tmpls:
                break
    finally:
        cv2.destroyWindow(WIN)
    return tmpls


def confirm_basket(cap, n_done=0):
    """창에서 바구니를 확인받는다 → dict(cx, cy, box, how) · 'quit' (그만)

    바구니를 놓으면 창에 찾은 상자가 계속 보인다.
      Enter   상자가 바구니에 딱 맞으면 → 그 자리로 (몇 장의 가운데값)
      m       틀렸으면 → 화면이 멈추고 마우스로 바구니를 감싸 Enter → 그 상자 가운데를 쓴다.
              그 모양은 바구니 사진에도 더한다 (다음부터 잘 찾게)
      q       가르치기 끝
    """
    import cv2
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 800, 450)
    say(f"[{n_done + 1}번째] 바구니를 새 자리에 놓고 창에서: 상자가 맞으면 Enter, 틀리면 m (마우스로 지정), 그만 q"
        f"  (지금 {n_done}개 · 3개 이상)")
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        v = draw_found(frame, live_locate(frame))
        cv2.putText(v, "Enter=OK  m=mark by mouse  u=undo last  q=finish", (10, v.shape[0] - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        show(WIN, v)
        key = cv2.waitKey(30) & 0xFF
        if key == ord("q"):
            return "quit"
        if key == ord("u"):                                     # 마지막 예시 지우기
            return "undo"
        if key in (13, 10, 32):
            found = see_basket(cap)
            if found is None:
                say("  YOLO 가 바구니를 못 찾았습니다 → 바구니를 조금 옮겨 초록 상자가 뜨면 Enter" if get_detector()
                    else "  바구니가 안 보입니다 → m 으로 직접 지정하세요")
                continue
            return found
        if key == ord("m") and get_detector() is not None:
            say("  YOLO 로 가르칠 때는 직접 지정을 쓰지 않습니다 (미션 때도 YOLO 상자로만 찾으므로). "
                "초록 상자가 바구니에 맞을 때 Enter")
            continue
        if key == ord("m"):
            box = cv2.selectROI(WIN, frame, showCrosshair=True)
            if box[2] < 10 or box[3] < 10:
                continue
            x, y, w, h = [int(v) for v in box]
            if get_detector() is None:                          # 사진 비교 방식이면 이 모양도 배운다
                save_templates(get_templates() + [cut_template(frame, box)])
                say(f"  직접 지정 (바구니 사진에도 추가 → {len(get_templates())}장)")
            else:
                say("  직접 지정 (YOLO 가 틀린 자리 — 이런 사진을 모아 다음 학습에 넣으면 좋다)")
            return {"cx": x + w / 2, "cy": y + h / 2, "box": (x, y, w, h), "how": "hand"}


def confirm_terminal(cap, n_done=0, ask=input):
    """창 없이 (VNC 가 멈출 때): 터미널에서 Enter → 바구니를 찾아 화면 위치를 알려 준다. q = 끝, u = 마지막 예시 지우기"""
    a = ask(f"\n[{n_done + 1}번째] 바구니(안에 공)를 새 자리에 놓고 Enter "
            f"(그만: q, 마지막 것 지우기: u, 지금 {n_done}개 · 3개 이상) > ")
    if a.strip().lower() == "q":
        return "quit"
    if a.strip().lower() == "u":
        return "undo"
    time.sleep(0.5)
    found = see_basket(cap)
    if found is None:
        say("  바구니(공)가 화면에 안 보입니다 → 자리를 옮겨 다시")
        return confirm_terminal(cap, n_done, ask)
    return found


def teach_samples(bot, cap, keep=True, ask=input, confirm=confirm_basket) -> list:
    """바구니를 놓을 때마다: wait 에서 바구니 확인 → 손으로 떨어뜨리는 자세 → **바로 저장** (data/mission.json).
    keep=True (기본): 예전에 저장한 예시에 이어서 더한다 → 중간에 꺼지거나 멈춰도 저장한 것은 남고, 다시 켜면 이어서"""
    from soarm.safety import ensure_locked
    samples = list(load_settings().get("basket_samples") or []) if keep else []
    if samples:
        say(f"저장된 예시 {len(samples)}개에 이어서 합니다 (처음부터: --new)")
    while True:
        go_wait(bot)
        found = confirm(cap, len(samples))
        if found == "quit" or found is None:
            break
        if found == "undo":
            if samples:
                samples.pop()
                save_settings(basket_samples=samples)
                say(f"  마지막 예시를 지웠습니다 ({len(samples)}개 남음)")
            continue
        if get_detector() is not None and found.get("how") != "yolo":   # 미션 때와 같은 기준만 저장
            say("  YOLO 바구니 상자가 아니라 저장하지 않습니다 → 다시")
            continue
        say(f"  바구니: 화면 ({found['cx']:.0f}, {found['cy']:.0f})"
            + {"basket": "", "ball": "  (공 자리로)", "hand": "  (직접 지정)"}.get(found.get("how"), ""))
        n, d = nearest_sample(samples, (found["cx"], found["cy"]))
        if n is not None:                                       # 촘촘하게 가르칠 때 겹치는지 보이게
            near = " — 같은 자리를 또 가르치는 셈 (괜찮지만, 옮겨서 빈 곳을 채우면 더 좋음)" if d <= snap_px() / 3 else ""
            say(f"  가장 가까운 예시: {n}번, 화면 {d:.0f} px (가르친 자세 그대로 쓰는 기준 {snap_px():g} px){near}")
        ask("  팔을 받치고 Enter → 토크가 풀립니다 > ")
        bot.torque(False)
        ask("  그리퍼를 바구니 한가운데, 테두리 바로 위 (공을 떨어뜨릴 자리) 에 두고 Enter > ")
        pos = {sid: p for sid, p in bot.positions().items() if sid <= 5}
        bot.torque(True)                                        # 일부러 풀었던 토크 → 다시 켬 (경고 없이)
        ensure_locked(bot)
        samples.append({"px": [round(found["cx"], 1), round(found["cy"], 1)], "pos": pos, "how": found.get("how")})
        save_settings(basket_samples=samples)
        say(f"  저장 ({len(samples)}개)")
    return samples


# ── 카메라 계속 보기 ─────────────────────────────────────────────────────
def view(bot, cap, free=False) -> None:
    """카메라 화면 + 바구니 찾기 결과를 계속 띄운다. q · Esc · 창 닫기로 끝

    free: 토크를 풀어 손으로 팔을 옮기며 본다 → s 로 지금 자세를 wait 로 저장
          (wait 가 바뀌면 화면 속 바구니 위치도 바뀌므로 떨어뜨리는 자리 예시는 지운다 → teach 다시)
    """
    import cv2
    if free:
        say("3초 뒤 토크를 풉니다. 팔을 받치세요...")
        time.sleep(3)
        bot.torque(False)
        say("손으로 팔을 옮겨 바구니가 화면에 잘 보이게 → s = wait 로 저장, q = 끝")
    else:
        say("q = 끝")
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 800, 450)
    t0, n, fps = time.time(), 0, 0.0
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        n += 1
        if time.time() - t0 >= 1.0:
            fps, t0, n = n / (time.time() - t0), time.time(), 0
        v = draw_found(frame, live_locate(frame))                       # 바구니 (YOLO 는 0.33초마다)
        h, w = v.shape[:2]
        cv2.line(v, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)          # 화면 가운데 십자 (바구니를 가운데쯤에)
        cv2.line(v, (0, h // 2), (w, h // 2), (255, 255, 255), 1)
        keys = "s=save wait  q=quit" if free else "q=quit"
        cv2.putText(v, f"{w}x{h} {fps:.0f}fps   {keys}", (10, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        show(WIN, v)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27) or window_closed(WIN):
            break
        if key == ord("s") and free:
            bot.save_pose("wait")
            had = bool(load_settings().get("basket_samples"))
            save_settings(basket_samples=None)
            say("wait 저장" + ("  (예전 떨어뜨리는 자리 예시는 지웠습니다 → python3 mission/basket.py teach)" if had else ""))
    cv2.destroyWindow(WIN)


# ── 실행 ─────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description="차 바구니: 사진 배우기 · 떨어뜨리는 자리 가르치기 · 확인")
    ap.add_argument("step", choices=["view", "learn", "teach", "test", "check", "zone"],
                    help="view=카메라 계속 보기, learn=바구니 사진 배우기, teach=떨어뜨리는 자리 예시, test=확인, "
                         "check=저장한 예시만 점검 (팔 · 카메라 안 씀), zone=차를 세울 정지 구역 정하기")
    ap.add_argument("port", nargs="?", help="팔 포트. 빼면 SOARM_PORT · 꽂힌 보드")
    ap.add_argument("--camera", help="카메라 번호 · /dev/videoN (기본: project/color.json)")
    ap.add_argument("--more", action="store_true", help="learn: 예전 사진은 두고 더 추가 (teach 는 늘 이어서 한다)")
    ap.add_argument("--lift", type=float, metavar="CM",
                    help=f"test: 가르친 높이보다 몇 cm 위에서 놓을지 정해 저장 (기본 {DROP_LIFT_CM:g}, run.py 도 씀)")
    ap.add_argument("--snap", type=float, metavar="PX",
                    help=f"test · check: 화면에서 가르친 예시와 이만큼(px) 안이면 그 자세 그대로 (기본 {SNAP_PX}, 저장 · run.py 도 씀)")
    ap.add_argument("--remove", type=int, nargs="+", metavar="N", help="check: 이 번호 예시를 지우고 다시 점검 (예: --remove 2 5)")
    ap.add_argument("--new", action="store_true", help="teach: 저장된 예시를 지우고 처음부터")
    ap.add_argument("--free", action="store_true", help="view: 토크를 풀어 손으로 팔을 옮기며 보기")
    ap.add_argument("--no-window", action="store_true", help="teach · test: 카메라 창 없이 터미널만 (VNC 가 멈출 때)")
    args = ap.parse_args()
    if args.step == "check":                                    # 팔 · 카메라 없이 저장한 예시만
        samples = samples_or_exit()
        if args.remove:
            samples = remove_samples(args.remove)
        if args.snap is not None:
            save_settings(snap_px=args.snap)
        print_check(samples)
        return

    import cv2

    from soarm import Robot, RobotError
    from soarm.safety import release
    try:
        cap = open_camera(args.camera)
    except RuntimeError as e:
        sys.exit(str(e))

    def show_now(view):
        show(WIN, view)                                         # 작게 · 드물게 (VNC 가 멈추지 않게)
        cv2.waitKey(1)

    bot = Robot(args.port)
    try:
        if "wait" not in bot.poses():
            sys.exit("wait 자세가 없습니다:  python3 scripts/cam_view.py --arm --free --name wait")
        bot.torque(True)
        say("기본 자세(wait)로 갑니다")
        go_wait(bot)
        if args.step == "view":
            view(bot, cap, free=args.free)
            return
        if args.step == "zone":
            zone_setup(cap)
            return
        if args.step == "learn":
            if args.more:
                check_size(cap)
            tmpls = learn_photos(cap, keep=args.more)
            save_templates(tmpls)
            save_settings(basket_cam_size=[int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))])
            say(f"바구니 사진 {len(tmpls)}장 저장 → {TEMPLATE_DIR}.  다음: python3 mission/basket.py teach")
        elif args.step == "teach":
            want = "yolo"                                       # 늘 YOLO 바구니 상자 가운데 기준
            old = load_settings().get("basket_samples") or []
            if args.new and old:
                if input(f"저장된 예시 {len(old)}개를 지우고 처음부터 합니다. 맞으면 yes > ").strip().lower() != "yes":
                    sys.exit("취소했습니다 (예시는 그대로)")
                save_settings(basket_samples=[])
                old = []
            if old and target_mode() != want:
                sys.exit(f"저장된 예시 {len(old)}개는 예전 '공 색' 방식 (공 위치 기준) 입니다. 섞으면 틀리니 "
                         "YOLO 바구니로 처음부터:  python3 mission/basket.py teach --new")
            if get_detector() is None:
                sys.exit("YOLO 모델을 쓸 수 없습니다 (data/models/best.onnx · onnxruntime 확인)")
            save_settings(basket_target=want)
            say("바구니 자리 = YOLO 바구니 상자 가운데 (초록 상자)")
            if old:                                             # 예전 예시에 이어 하면 해상도가 같아야
                check_size(cap)
            if not ready():
                sys.exit("바구니를 찾을 수 없습니다: data/models/best.onnx (YOLO) 를 넣거나, python3 mission/basket.py learn")
            save_settings(basket_cam_size=[int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))])
            samples = teach_samples(bot, cap, keep=True,
                                    confirm=confirm_terminal if args.no_window else confirm_basket)
            problems = check_samples(samples)
            say("⚠ " + " / ".join(problems) if problems else
                f"예시 {len(samples)}개 저장.  다음: python3 mission/basket.py test")
        else:
            check_size(cap)
            samples = samples_or_exit()
            if args.lift is not None:
                save_settings(drop_lift_cm=args.lift)
            if args.snap is not None:
                save_settings(snap_px=args.snap)
            say(f"떨어뜨리는 높이: 가르친 것보다 {drop_lift_m() * 100:g} cm 위 (바꾸기: test --lift 5)")
            say(f"가르친 자세 그대로 쓰는 기준: 화면에서 예시와 {snap_px():g} px 안 (바꾸기: test --snap 40)")
            problems = check_samples(samples)
            if problems:
                sys.exit("⚠ " + " / ".join(problems) + "  → python3 mission/basket.py teach --more")
            while True:
                input("\n바구니를 놓고 Enter (끝내기 Ctrl+C) > ")
                found = see_basket(cap, show=None if args.no_window else show_now)
                if found is None:
                    say("바구니가 안 보입니다")
                    continue
                say(f"바구니: 화면 ({found['cx']:.0f}, {found['cy']:.0f}) → 떨어뜨리는 자세로")
                try:
                    plan = go_drop(bot, samples, (found["cx"], found["cy"]), MOVE_SPEED)
                    say(describe_plan(plan))
                    time.sleep(1.0)
                    leave_drop(bot, plan, MOVE_SPEED)               # 위로 → 옆으로 → wait (오는 길에 차를 안 치게)
                except Unreachable as e:
                    say(f"  팔이 못 갑니다: {e}")
                    go_wait(bot)
        go_wait(bot)
    except KeyboardInterrupt:
        bot.stop()
        say("멈춤")
    except RobotError as e:
        bot.stop()
        say(f"오류: {e}")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        release(bot)
        bot.close()


if __name__ == "__main__":
    main()
