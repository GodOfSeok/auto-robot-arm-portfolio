"""YOLO 학습용 사진 모으기 — 그리퍼 카메라로 찍어 data/dataset/raw/ 에 저장한다.

    python3 mission/collect.py              팔을 wait 자세로 옮긴 뒤 시작, 키로 저장 (미션 때와 같은 시점)
    python3 mission/collect.py --free       토크를 풀어 손으로 팔을 조금씩 옮기며 찍기 (시점을 다양하게)
    python3 mission/collect.py --no-arm     팔 없이 카메라만

자동으로 알아서 찍기 (키를 안 눌러도 켜자마자 일정 간격으로 저장)
    python3 mission/collect.py --auto --out left_road              1초마다, 장면이 바뀐 화면만 저장
    python3 mission/collect.py --auto --out left_road --max 300    300장 찍으면 스스로 끝
    python3 mission/collect.py --auto --every 2 --no-window        창 없이 (SSH · VNC 가 버벅일 때)
    → 사람은 바구니 · 차 · 공을 천천히 옮기기만 하면 된다. 그대로 두면 같은 사진이라 안 찍는다 (--min-change)

창에서
    Space / s   지금 화면 한 장 저장 (--auto 중에도 됨)
    a           자동 저장 켜기 · 끄기
    q · Esc     끝   (창 없이 돌릴 때는 Ctrl+C 또는 --max)

저장: data/dataset/raw/[--out]/20261110_153012_123.jpg (1280x720, 화면에 그린 글자 · 상자 없이 원본)
찍을 것 (300~500장): 바구니 여러 자리 · 돌려서 · 화면 가장자리에 걸치게 / 빨간 공 · 파란 공 · 공 없음 /
                    차 위 · 차 없이 / 밝게 · 어둡게 / 바구니가 아예 없는 화면도 조금 (헷갈리지 않게)
"""
from __future__ import annotations

import argparse
import sys
import time
from datetime import datetime

from common import go_wait, ROOT, say, show, window_closed

OUT_DIR = ROOT / "data" / "dataset" / "raw"
AUTO_EVERY = 0.7                # 키 모드에서 a 를 눌렀을 때 자동 저장 간격 (초)
AUTO_EVERY_DEFAULT = 1.0        # --auto 기본 간격 (초)
MIN_CHANGE_DEFAULT = 3.0        # --auto 에서 '바뀌었다' 고 볼 최소 밝기 차 (0~255 평균). 0 이면 다 저장
MAX_MISSES = 5                  # 카메라가 이만큼 연달아 화면을 못 주면 (약 10초) 끝낸다
WIN = "collect"


def save_frame(frame, out_dir=OUT_DIR) -> str:
    """원본 화면을 날짜_시각_밀리초.jpg 로 저장하고 경로를 돌려준다"""
    import cv2
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
    path, k = out_dir / f"{stem}.jpg", 1
    while path.exists():                                        # 같은 밀리초에 두 장이면 _1, _2 …
        path, k = out_dir / f"{stem}_{k}.jpg", k + 1
    cv2.imwrite(str(path), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
    return str(path)


def count(out_dir=OUT_DIR) -> int:
    return len(list(out_dir.glob("*.jpg"))) if out_dir.exists() else 0


def thumb(frame):
    """비교용 작은 흑백 사본 (64x36). 작게 줄이면 카메라 잡음은 뭉개지고 물건이 옮겨진 것만 남는다"""
    import cv2
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    return cv2.resize(gray, (64, 36), interpolation=cv2.INTER_AREA)


def change(a, b) -> float:
    """두 썸네일의 평균 밝기 차 (0 = 똑같음, 255 = 완전히 다름)"""
    import cv2
    import numpy as np
    return float(np.mean(cv2.absdiff(a, b)))


def overlay(frame, n, auto, skipped=0):
    """보여 주기용 사본에 장수 · 자동 저장 상태 (저장하는 원본에는 안 그린다)"""
    import cv2
    v = frame.copy()
    h = v.shape[0]
    color = (0, 0, 255) if auto else (255, 255, 255)
    text = f"saved {n}   {'AUTO ON' if auto else 'auto off'}"
    if skipped:
        text += f"  same {skipped}"
    text += "   space=save  a=auto  q=quit"
    cv2.putText(v, text, (10, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
    cv2.putText(v, text, (10, h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
    return v


def loop(cap, out_dir=OUT_DIR, keys=None, window=True, auto=False, every=AUTO_EVERY,
         limit=0, min_change=0.0, clock=None) -> int:
    """화면을 읽으며 저장. 이번에 저장한 장수를 돌려준다

    auto        처음부터 자동 저장 켠 채로 시작 (키를 하나도 안 눌러도 찍힘)
    every       자동 저장 간격 (초)
    limit       이만큼 저장하면 스스로 끝 (0 = 끝없이)
    min_change  자동 저장 때, 마지막으로 저장한 화면과 이만큼도 안 달라졌으면 건너뜀 (0 = 다 저장)
    window      False 면 창 없이 (키도 못 받음 → Ctrl+C · limit 으로 끝)
    keys        시험용 — 키 목록을 주면 그 순서대로 누른 것으로 친다 (다 쓰면 q)"""
    import cv2
    clock = clock or time.time
    if window:
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WIN, 800, 450)
    keys = iter(keys) if keys is not None else None
    saved, skipped, misses, last, last_thumb = 0, 0, 0, None, None
    total = count(out_dir)                                      # 화면 글자용. 매번 폴더를 세면 Pi 가 느려진다
    try:
        while True:
            ok, frame = cap.read()                              # LatestFrame: 새 화면이 올 때까지 기다림
            if not ok:
                misses += 1
                if misses >= MAX_MISSES:
                    say("카메라가 화면을 안 줍니다. 끝냅니다 (USB 를 확인하세요)")
                    break
                continue
            misses = 0
            if window:
                show(WIN, overlay(frame, total, auto, skipped))
            if keys is not None:
                key = next(keys, ord("q"))
            elif window:
                key = cv2.waitKey(1) & 0xFF
            else:
                key = 255                                       # 창이 없으면 키도 없다
            if key in (ord("q"), 27) or (window and window_closed(WIN)):
                break
            if key == ord("a"):
                auto = not auto
                say("자동 저장 " + ("켬 (바구니 · 공을 천천히 옮기세요)" if auto else "끔"))
            now = clock()
            want = key in (ord(" "), ord("s"))                  # 손으로 누른 저장은 늘 저장
            if not want and auto and (last is None or now - last >= every):
                t = thumb(frame)
                if last_thumb is not None and min_change > 0 and change(t, last_thumb) < min_change:
                    skipped += 1                                # 아까와 같은 장면 → 건너뜀
                    last = now                                  # 다음 검사도 every 초 뒤에 (매 화면 검사 안 함)
                else:
                    want = True
            if want:
                path = save_frame(frame, out_dir)
                saved, total, last, last_thumb = saved + 1, total + 1, now, thumb(frame)
                if not window:
                    say(f"[{saved}] {path}")                    # 창이 없으면 글로라도 알려 준다
                if limit and saved >= limit:
                    say(f"{limit}장 다 찍었습니다")
                    break
    finally:
        if window:
            cv2.destroyWindow(WIN)
    if skipped:
        say(f"장면이 안 바뀌어 건너뛴 것 {skipped}번")
    return saved


def main():
    ap = argparse.ArgumentParser(description="YOLO 학습용 사진 모으기")
    ap.add_argument("port", nargs="?", help="팔 포트. 빼면 SOARM_PORT · 꽂힌 보드")
    ap.add_argument("--camera", help="카메라 번호 · /dev/videoN")
    ap.add_argument("--free", action="store_true", help="토크를 풀어 손으로 팔을 옮기며 찍기")
    ap.add_argument("--no-arm", action="store_true", help="팔 없이 카메라만")
    ap.add_argument("--auto", action="store_true", help="켜자마자 자동으로 계속 찍기 (키 안 눌러도 됨)")
    ap.add_argument("--every", type=float, default=None,
                    help=f"자동 저장 간격 초 (기본 --auto {AUTO_EVERY_DEFAULT}, a 키 {AUTO_EVERY})")
    ap.add_argument("--max", type=int, default=0, help="이만큼 찍으면 끝 (기본 0 = Ctrl+C · q 까지)")
    ap.add_argument("--min-change", type=float, default=None,
                    help=f"장면이 이만큼은 바뀌어야 자동 저장 (기본 --auto {MIN_CHANGE_DEFAULT}, 0 = 다 저장)")
    ap.add_argument("--out", default="", help="raw 아래 하위 폴더 이름 (예: left_road). 빼면 raw 바로 아래")
    ap.add_argument("--start-delay", type=float, default=3.0, help="--auto 시작 전 기다릴 초 (손 뺄 시간)")
    ap.add_argument("--no-window", action="store_true", help="창 없이 (SSH 로 돌릴 때)")
    args = ap.parse_args()

    out_dir = OUT_DIR / args.out if args.out else OUT_DIR
    every = args.every if args.every is not None else (AUTO_EVERY_DEFAULT if args.auto else AUTO_EVERY)
    min_change = args.min_change if args.min_change is not None else (MIN_CHANGE_DEFAULT if args.auto else 0.0)
    if args.no_window and not args.auto:
        sys.exit("--no-window 는 키를 못 받으니 --auto 와 같이 쓰세요")

    from basket import open_camera

    from soarm import Robot, RobotError
    from soarm.safety import release
    try:
        cap = open_camera(args.camera)                          # 미션과 같은 1280x720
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
            if args.free:
                say("3초 뒤 토크를 풉니다. 팔을 받치세요...")
                time.sleep(3)
                bot.torque(False)
        say(f"지금까지 {count(out_dir)}장. 저장 폴더: {out_dir}")
        if args.auto:
            say(f"{args.start_delay:g}초 뒤 자동 저장 시작 — {every:g}초마다, "
                + (f"{args.max}장까지" if args.max else "Ctrl+C · q 로 끝"))
            time.sleep(args.start_delay)
        n = loop(cap, out_dir, window=not args.no_window, auto=args.auto, every=every,
                 limit=args.max, min_change=min_change)
        say(f"이번에 {n}장 저장, 모두 {count(out_dir)}장 ({out_dir})")
    except KeyboardInterrupt:
        say(f"멈춤 — 모두 {count(out_dir)}장 ({out_dir})")
    except RobotError as e:
        say(f"오류: {e}")
    finally:
        cap.release()
        release(bot)
        if bot:
            bot.close()


if __name__ == "__main__":
    main()
