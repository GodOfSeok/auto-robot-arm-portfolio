"""떨어뜨리는 자리 가르치기를 '노트북 브라우저로 보면서' — VNC 없이.

basket.py teach (또는 test) 를 창 없이(--no-window) 그대로 켜고, 옆에서 팔 카메라 화면을 웹으로 보여 준다.
화면에는: YOLO 가 찾은 바구니(초록 상자 · 십자) · 차 · 공, 정지 구역(노란 네모), 지금까지 가르친 자리(번호 점 +
'그 자세 그대로' 기준 원). → 바구니를 어디까지 놓아야 화면을 다 덮는지 보면서 가르칠 수 있다.
basket.py · common.py 는 한 글자도 안 고친다 (팔 Pi 의 그 버전 그대로 감싼다).

  🦾 팔 Pi 터미널 (VS Code SSH 도 됨 — 창이 필요 없음):
    python3 scripts/teach_web.py teach          = python3 mission/basket.py teach --no-window  + 웹 화면
    python3 scripts/teach_web.py teach --new    basket.py 옵션은 그대로 뒤에
    python3 scripts/teach_web.py test           가르친 자리로 가 보기 (+ 웹 화면)
  💻 노트북 브라우저:  http://<팔 Pi 주소>:8090   (같은 와이파이)
  가르치기 순서는 basket.py teach --no-window 와 같다 (전부 터미널에서 Enter)

⚠ 카메라는 한 프로그램만 → run.py · arm_view.py · yolo_view.py 와 동시에 켜지 않기
"""
from __future__ import annotations

import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "mission"))

PORT = 8090
WIDTH = 800             # 브라우저로 보낼 폭 (원본 1280 → 800)
FRAME_EVERY = 0.2       # 화면은 초당 5장
YOLO_EVERY = 0.5        # YOLO 는 0.5초에 한 번 (가르치기 쪽 계산 · Pi CPU 가 버티게)
STEPS = ("teach", "test")

PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>팔 카메라 · 가르치기</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:system-ui,'Malgun Gothic',sans-serif}
header{padding:10px 14px;font-size:15px}img{display:block;width:100%;max-width:1100px;margin:0 auto;background:#000}
p{max-width:1100px;margin:8px auto;padding:0 14px;font-size:13px;color:#9aa3ae;line-height:1.6}</style></head>
<body><header>🦾 팔 카메라 · 떨어뜨리는 자리 가르치기 <span id="t" style="color:#6b7280"></span></header>
<img id="v" src="/stream" alt="팔 카메라 화면">
<p>초록 상자 · 십자 = YOLO 가 찾은 바구니 (가르칠 때 쓰는 자리) · 노란 네모 = 정지 구역 ·
하늘색 점 + 번호 = 가르친 자리, 둘레 원 = 그 안이면 가르친 자세 그대로.
원 밖의 빈 곳에 바구니를 놓고 가르치면 덮이는 곳이 넓어진다. 입력은 팔 Pi 터미널에서 (Enter).</p>
<script>const v=document.getElementById('v');v.onerror=()=>setTimeout(()=>{v.src='/stream?'+Date.now()},1500);
setInterval(()=>{document.getElementById('t').textContent=new Date().toLocaleTimeString()},1000)</script>
</body></html>"""


# ── 화면 만들기 (카메라 · 팔 없이 시험 가능) ───────────────────────────────
def build_args(argv: list[str]) -> list[str]:
    """teach_web 명령줄 → basket.py 가 볼 명령줄. 창은 웹으로 보니 --no-window 를 붙인다"""
    if not argv or argv[0] not in STEPS:
        raise SystemExit(f"쓰는 법: python3 scripts/teach_web.py {{{' | '.join(STEPS)}}} [basket.py 옵션]")
    rest = list(argv)
    if "--no-window" not in rest:
        rest.append("--no-window")
    return ["basket.py", *rest]


def peek(cap):
    """카메라의 가장 최근 화면을 '가르치기 쪽 몫을 빼앗지 않고' 본다 (LatestFrame 이면 들고 있는 장을 복사)"""
    cond = getattr(cap, "_cond", None)
    if cond is not None and hasattr(cap, "_frame"):
        with cond:
            f = cap._frame
            return None if f is None else f.copy()
    ok, f = cap.read()
    return f if ok else None


def draw_view(frame, dets, zone, samples, snap, note=""):
    """웹에 보낼 그림: YOLO 가 찾은 것 · 바구니(초록) · 정지 구역(노랑, 바구니가 안이면 빨강) · 가르친 자리(점 + 원)"""
    import cv2
    v = frame.copy()
    basket = None
    for d in dets:
        if d.name == "basket":
            if basket is None or d.conf > basket.conf:
                basket = d
            continue
        x, y, w, h = [int(t) for t in d.box]
        cv2.rectangle(v, (x, y), (x + w, y + h), (255, 160, 0), 2)
        cv2.putText(v, f"{d.name} {d.conf:.2f}", (x + 4, max(18, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 160, 0), 2)
    inside = False
    if zone:
        zx, zy, zw, zh = [int(t) for t in zone]
        inside = basket is not None and zx <= basket.cx <= zx + zw and zy <= basket.cy <= zy + zh
        color = (0, 0, 255) if inside else (0, 220, 255)
        cv2.rectangle(v, (zx, zy), (zx + zw, zy + zh), color, 2)
        cv2.putText(v, "STOP ZONE", (zx + 4, zy + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
    for i, s in enumerate(samples, 1):
        x, y = int(s["px"][0]), int(s["px"][1])
        cv2.circle(v, (x, y), max(int(snap), 1), (255, 200, 0), 1)
        cv2.circle(v, (x, y), 6, (255, 200, 0), -1)
        cv2.putText(v, str(i), (x + 8, y - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 200, 0), 2)
    if basket is not None:
        x, y, w, h = [int(t) for t in basket.box]
        cv2.rectangle(v, (x, y), (x + w, y + h), (0, 255, 0), 3)
        cv2.drawMarker(v, (int(basket.cx), int(basket.cy)), (0, 255, 0), cv2.MARKER_CROSS, 30, 3)
        top = f"basket {basket.conf:.2f}  ({basket.cx:.0f}, {basket.cy:.0f})" + ("  IN ZONE" if inside else "")
        top_color = (0, 255, 0)
    else:
        top, top_color = "no basket", (160, 160, 160)
    cv2.rectangle(v, (0, 0), (v.shape[1], 44), (0, 0, 0), -1)
    cv2.putText(v, top, (10, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.9, top_color, 2)
    cv2.putText(v, f"taught {len(samples)}  {note}", (10, v.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    return v


def to_jpeg(img, width=WIDTH) -> bytes | None:
    import cv2
    h, w = img.shape[:2]
    if w > width:
        img = cv2.resize(img, (width, int(h * width / w)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
    return buf.tobytes() if ok else None


# ── 웹 ────────────────────────────────────────────────────────────────────
class Latest:
    """가장 최근 jpeg 한 장 (화면 만드는 스레드 → 웹 스레드들)"""

    def __init__(self):
        self.lock = threading.Lock()
        self.jpg, self.stamp = None, 0.0

    def put(self, jpg):
        with self.lock:
            self.jpg, self.stamp = jpg, time.time()

    def get(self):
        with self.lock:
            return self.jpg, self.stamp


def make_server(latest: Latest, port=PORT) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):           # 접속마다 터미널에 찍지 않기 (가르치기 안내가 묻힘)
            pass

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                body = PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif path == "/snapshot.jpg":
                jpg, _ = latest.get()
                if jpg is None:
                    self.send_error(503, "no frame yet")
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpg)))
                self.end_headers()
                self.wfile.write(jpg)
            elif path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                last = 0.0
                try:
                    while True:
                        jpg, stamp = latest.get()
                        if jpg is not None and stamp != last:
                            last = stamp
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                             + f"Content-Length: {len(jpg)}\r\n\r\n".encode() + jpg + b"\r\n")
                        time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass
            else:
                self.send_error(404)

    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    server.daemon_threads = True
    return server


def my_ip() -> str:
    """같은 와이파이에서 보이는 이 Pi 의 주소 (못 찾으면 '<팔 Pi 주소>')"""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("192.168.0.1", 80))          # 실제로 보내지는 않음 (어느 랜카드로 나가는지만)
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "<팔 Pi 주소>"


def viewer_loop(cap, latest: Latest, basket, stop: threading.Event) -> None:
    """뒤에서: 최근 화면 → (0.5초마다) YOLO → 그림 → jpeg. 오류가 나도 가르치기는 계속"""
    dets, t_yolo, t_set, zone, samples, snap = [], 0.0, 0.0, None, [], 30.0
    while not stop.is_set():
        try:
            frame = peek(cap)
            if frame is None:
                time.sleep(FRAME_EVERY)
                continue
            now = time.time()
            if now - t_yolo >= YOLO_EVERY:
                det = basket.get_detector()
                dets = det(frame) if det is not None else []
                t_yolo = now
            if now - t_set >= 1.0:                         # 가르친 자리 · 정지 구역은 1초마다 다시 읽음
                zone = basket.get_zone(frame.shape) if hasattr(basket, "get_zone") else None
                samples = list(basket.load_settings().get("basket_samples") or [])
                snap = float(basket.snap_px()) if hasattr(basket, "snap_px") else snap
                t_set = now
            jpg = to_jpeg(draw_view(frame, dets, zone, samples, snap, time.strftime("%H:%M:%S")))
            if jpg:
                latest.put(jpg)
        except Exception as e:                             # 화면 만들기 실패 → 잠깐 쉬고 다시 (가르치기는 영향 없음)
            print(f"[웹 화면] {e}", flush=True)
            time.sleep(1.0)
        time.sleep(FRAME_EVERY)


def main():
    args = build_args(sys.argv[1:])
    import basket

    latest, stop = Latest(), threading.Event()
    try:
        server = make_server(latest)
    except OSError as e:
        sys.exit(f"{PORT}번을 쓸 수 없습니다 ({e}). teach_web 이 이미 켜져 있나요?  pgrep -af teach_web")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"💻 노트북 브라우저:  http://{my_ip()}:{PORT}   (같은 와이파이)", flush=True)

    original = basket.open_camera

    def open_camera_and_view(*a, **k):                     # basket.py 가 카메라를 열면 그 카메라로 웹 화면도
        cap = original(*a, **k)
        threading.Thread(target=viewer_loop, args=(cap, latest, basket, stop), daemon=True).start()
        return cap

    basket.open_camera = open_camera_and_view
    sys.argv = args
    try:
        basket.main()
    finally:
        stop.set()
        server.shutdown()


if __name__ == "__main__":
    main()
