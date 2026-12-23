"""YOLO 확인 창 — 그리퍼 카메라 화면에 찾은 차 · 바구니 · 공을 네모로 그리고, 초당 몇 장 처리되는지 보여 준다.

    python3 mission/yolo_view.py                팔을 wait 자세로 옮긴 뒤 (미션과 같은 시점)
    python3 mission/yolo_view.py --no-arm       팔 없이 카메라만
    python3 mission/yolo_view.py --images 폴더   카메라 대신 사진 폴더 (PC 에서 시험, 아무 키 = 다음 장)
    python3 mission/yolo_view.py --conf 0.3     점수 기준 바꾸기 (기본 0.4)

창: 색 네모 = car(주황) · basket(초록) · red_ball(빨강) · blue_ball(파랑), 위 글자 = 처리 속도 · 찾은 것
q · Esc 로 끝. 끝날 때 찾은 횟수를 요약해 준다.
"""
from __future__ import annotations

import argparse
import sys
import time
from collections import Counter
from pathlib import Path

from common import go_wait, say, show, window_closed
from detector import MODEL_FILE, Detector, draw

WIN = "yolo"


def header(img, text) -> None:
    import cv2
    cv2.rectangle(img, (0, 0), (img.shape[1], 34), (0, 0, 0), -1)
    cv2.putText(img, text, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)


def run_images(det, folder) -> None:
    import cv2
    files = sorted(p for p in Path(folder).iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
    if not files:
        sys.exit(f"{folder} 에 사진이 없습니다")
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    for f in files:
        img = cv2.imread(str(f))
        t = time.time()
        found = det(img)
        ms = (time.time() - t) * 1000
        draw(img, found)
        header(img, f"{f.name}  {ms:.0f} ms  " + " ".join(f"{d.name}{d.conf:.2f}" for d in found))
        cv2.imshow(WIN, img)
        if (cv2.waitKey(0) & 0xFF) in (ord("q"), 27):
            break
    cv2.destroyAllWindows()


def run_camera(det, cap) -> Counter:
    """카메라 화면을 계속 보며 찾기. 찾은 횟수(이름별)를 돌려준다"""
    import cv2
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 800, 450)
    seen, frames, t0, fps = Counter(), 0, time.time(), 0.0
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        t = time.time()
        found = det(frame)
        ms = (time.time() - t) * 1000
        frames += 1
        seen.update({d.name for d in found})
        if time.time() - t0 >= 1.0:
            fps, t0, frames = frames / (time.time() - t0), time.time(), 0
        draw(frame, found)
        header(frame, f"{fps:.1f} fps  ({ms:.0f} ms)   " + "  ".join(f"{d.name} {d.conf:.2f}" for d in found))
        show(WIN, frame)
        if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27) or window_closed(WIN):
            break
    cv2.destroyAllWindows()
    return seen


def main():
    ap = argparse.ArgumentParser(description="YOLO 확인 창")
    ap.add_argument("port", nargs="?", help="팔 포트. 빼면 SOARM_PORT · 꽂힌 보드")
    ap.add_argument("--model", default=str(MODEL_FILE), help="모델 파일 (기본 data/models/best.onnx)")
    ap.add_argument("--conf", type=float, default=0.4, help="점수 기준 (0~1)")
    ap.add_argument("--images", help="카메라 대신 이 폴더의 사진")
    ap.add_argument("--no-arm", action="store_true", help="팔 없이 카메라만")
    args = ap.parse_args()

    if not Path(args.model).exists():
        sys.exit(f"모델이 없습니다: {args.model}  (PC 에서 scp 로 data/models/best.onnx 에 넣으세요)")
    try:
        det = Detector(args.model, conf=args.conf)
    except ImportError:
        sys.exit("onnxruntime 이 없습니다:  pip3 install --break-system-packages onnxruntime")
    say(f"모델: {args.model}  클래스 {list(det.names.values())}  기준 {args.conf}")
    if args.images:
        run_images(det, args.images)
        return

    from basket import open_camera

    from soarm import Robot, RobotError
    from soarm.safety import release
    try:
        cap = open_camera()                                     # 미션과 같은 1280x720 · 늘 최신 화면
    except RuntimeError as e:
        sys.exit(str(e))
    bot = None
    try:
        if not args.no_arm:
            bot = Robot(args.port)
            bot.torque(True)
            if "wait" in bot.poses():
                say("wait 자세로 갑니다")
                go_wait(bot, 200)
        seen = run_camera(det, cap)
        say("찾은 장수: " + (", ".join(f"{k} {v}" for k, v in seen.most_common()) or "없음"))
    except KeyboardInterrupt:
        say("멈춤")
    except RobotError as e:
        say(f"오류: {e}")
    finally:
        cap.release()
        release(bot)
        if bot:
            bot.close()


if __name__ == "__main__":
    main()
