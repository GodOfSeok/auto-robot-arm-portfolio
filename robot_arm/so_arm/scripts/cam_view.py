"""팔 카메라 실시간 보기 — 창으로 (PC, 또는 VNC 로 본 라즈베리파이 화면).

    python scripts/cam_view.py                                  카메라만
    python scripts/cam_view.py --arm /dev/ttyACM0               + 관절 각도 표시 · 자세 저장
    python scripts/cam_view.py --arm /dev/ttyACM0 --free        + 토크를 풀어 손으로 움직이기 (팔을 받치고!)
    python scripts/cam_view.py --camera data/color_test.mp4     영상 파일로 시험 (끝나면 처음부터)

창에서 누르는 키
    s   지금 자세를 저장 (이름은 --name, 기본 wait → data/poses.json, lessons/06 과 같은 파일)
    p   지금 화면을 사진으로 (data/cam_YYYYmmdd_HHMMSS.jpg)
    r   빨강 따라가기 · b 파랑 따라가기 · a 아무 색 (가장 큰 것)
    t   따라가는 물체의 지금 중심을 '목표 자리'로 저장 (project/vision.json)
    q   끝내기 (Esc 도)

팔을 손으로 움직이면서 카메라가 어디까지 보이는지, 그때 관절 각도가 몇 도인지 본다.
빨강 · 파랑 물체를 찾아 원으로 표시하고, 따라가는 물체가 목표 자리(노란 십자)에서
몇 픽셀 벗어났는지(dx, dy) 보여 준다. 목표 자리 = 공이 집게 사이에 올 때 화면에서 공이 보이는 곳.
ROS2 의 camera_node 와 동시에 쓰지 않는다 (카메라는 한 프로그램만 열 수 있다).
"""
import argparse
import os
import re
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 설치(pip install -e) 안 해도 soarm 을 찾게
from soarm import Robot
from soarm.color import CONFIG_FILE, ColorConfig
from soarm.safety import release
from soarm.vision import BGR, VISION_FILE, biggest, draw_objects, find_objects, load_vision, open_cam, update_vision

ROOT = Path(__file__).resolve().parent.parent
JOINTS = ["base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "gripper"]
WINDOW = "arm camera  (s pose  p photo  r/b/a track  t target  q quit)"


def parse_camera(text):
    """'0' → 0 (번호),  '/dev/video2' · 'a.mp4' → 그대로 (경로)"""
    return int(text) if text.isdigit() else text


def load_target(w, h):
    """저장한 목표 자리 (지금 해상도로 비례해서). 없으면 화면 가운데"""
    data = load_vision()
    try:
        (tx, ty), (sw, sh) = data["target"], data["target_size"]
        return tx * w / sw, ty * h / sh
    except (KeyError, TypeError, ValueError):
        return w / 2, h / 2


def save_target(target, w, h):
    """목표 자리만 바꾼다 (같은 파일의 픽셀/cm 값은 그대로)"""
    return update_vision(target=[round(target[0], 1), round(target[1], 1)], target_size=[w, h])


def overlay(frame, angles, fps, roi, target, note=""):
    """화면에 3등분 선 · 목표 십자 · ROI · 해상도 · fps · 관절 각도 (cv2 글자는 영어만 된다)"""
    h, w = frame.shape[:2]
    gray = (200, 200, 200)
    for i in (1, 2):                                             # 3등분 선: 화면 어디쯤인지 가늠
        cv2.line(frame, (w * i // 3, 0), (w * i // 3, h), gray, 1)
        cv2.line(frame, (0, h * i // 3), (w, h * i // 3), gray, 1)
    cv2.drawMarker(frame, (int(target[0]), int(target[1])), (0, 255, 255), cv2.MARKER_CROSS, 30, 2)   # 목표 자리
    if roi:
        x, y, rw, rh = [int(v) for v in roi]
        cv2.rectangle(frame, (x, y), (x + rw, y + rh), (0, 255, 0), 2)
    lines = [f"{w}x{h}  {fps:.0f} fps"]
    lines += [f"{name:<11} {angles[i + 1]:7.1f}" for i, name in enumerate(JOINTS)
              if angles.get(i + 1) is not None]
    if note:
        lines.extend(note.split("\n"))                          # 여러 줄 알림
    font, scale = cv2.FONT_HERSHEY_SIMPLEX, 0.6
    box_w = max(cv2.getTextSize(t, font, scale, 1)[0][0] for t in lines) + 12
    cv2.rectangle(frame, (0, 0), (box_w, 10 + 22 * len(lines)), (0, 0, 0), -1)   # 검은 바탕 → 어느 배경에서도 보임
    for k, text in enumerate(lines):
        cv2.putText(frame, text, (6, 24 + k * 22), font, scale, (255, 255, 255), 1, cv2.LINE_AA)


def save_photo(frame) -> Path:
    out = ROOT / "data" / f"cam_{datetime.now():%Y%m%d_%H%M%S}.jpg"
    ok, buf = cv2.imencode(".jpg", frame)                        # imwrite 는 한글 경로에서 실패한다
    out.write_bytes(buf.tobytes())
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", help="카메라 번호(0) · /dev/videoN · 영상 파일. 기본은 project/color.json 의 값")
    ap.add_argument("--arm", nargs="?", const="auto", default=os.environ.get("SOARM_PORT"),
                    help="팔 포트. --arm 만 쓰면 SOARM_PORT · 꽂힌 보드 (기본: SOARM_PORT 가 있으면 그 팔)")
    ap.add_argument("--free", action="store_true", help="토크를 풀어 손으로 움직이게 (팔을 받치고 실행)")
    ap.add_argument("--name", default="wait", help="s 키로 저장할 자세 이름 (영문 · 숫자 · _ · -)")
    ap.add_argument("--size", help="해상도 시험, 예: 1280x720 · 1920x1080 (기본은 project/color.json 의 값)")
    args = ap.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,32}", args.name):     # 자세 이름은 코드에서 go_pose("wait") 처럼 쓴다
        sys.exit("--name 은 영문 · 숫자 · _ · - 만")

    cfg = ColorConfig.load()
    source = parse_camera(args.camera) if args.camera else cfg.camera
    is_file = isinstance(source, str) and os.path.isfile(source)
    w, h = (int(v) for v in args.size.lower().split("x")) if args.size else (cfg.width, cfg.height)
    try:
        cap = open_cam(source, w, h, mjpg=bool(args.size))
    except RuntimeError as e:
        sys.exit(str(e))
    got = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    print(f"해상도: 요청 {w}x{h} → 실제 {got[0]}x{got[1]} (카메라가 못 하는 크기면 가까운 크기로 바뀐다)")
    if got[0] <= 0 or got[1] <= 0:
        sys.exit("카메라가 영상 크기를 알려 주지 않습니다. --size 없이, 또는 다른 크기로 해 보세요")
    roi = cfg.roi if CONFIG_FILE.exists() else None              # p1 로 ROI 를 정한 뒤에만 초록 상자
    target = load_target(*got)
    min_area = 150 * got[0] * got[1] / (640 * 480)               # 잡음 기준도 해상도에 비례 (640x480 에서 150)
    track = None                                                 # 따라갈 색: None = 아무 색(가장 큰 것)

    bot = None
    if args.arm:
        bot = Robot(None if args.arm == "auto" else args.arm)
        if args.free:
            print("3초 뒤 토크를 풉니다. 팔이 처지지 않게 손으로 받치세요...")
            time.sleep(3)
            bot.torque(False)
            print("토크 꺼짐: 손으로 움직이세요")

    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)                   # 창 크기를 마우스로 바꿀 수 있게 (큰 해상도용)
    cv2.resizeWindow(WINDOW, min(got[0], 960), int(min(got[0], 960) * got[1] / got[0]))
    print(f"카메라 {source}. 창에서 s 저장 · p 사진 · q 끝")
    angles, last_read = {}, 0.0
    t0, frames, fps = time.time(), 0, 0.0
    note, note_until = "", 0.0                                   # 저장했다는 알림을 2초 동안 보여 준다
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                if is_file:                                      # 영상 파일 끝 → 처음부터
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                print("카메라에서 영상을 받지 못했습니다. 다시 시도...", file=sys.stderr)
                time.sleep(0.5)
                continue
            now = time.time()
            if bot and now - last_read > 0.2:                    # 각도는 초당 5번이면 충분
                try:
                    angles = bot.angles()
                except Exception as e:                           # 선이 잠깐 빠져도 영상은 계속
                    print("각도 읽기 실패:", e, file=sys.stderr)
                last_read = now
            frames += 1
            if now - t0 >= 1:
                fps, frames, t0 = frames / (now - t0), 0, now

            clean = frame.copy()                                 # 사진 · 물체 찾기는 글자 · 선 없는 원본으로
            blobs = find_objects(clean, min_area=min_area)
            draw_objects(frame, blobs)
            tracked = biggest(blobs, track)
            if tracked:                                          # 목표 자리 → 물체 중심 선, 벗어난 픽셀
                dx, dy = tracked.cx - target[0], tracked.cy - target[1]
                cv2.line(frame, (int(target[0]), int(target[1])), (int(tracked.cx), int(tracked.cy)),
                         BGR[tracked.color], 1, cv2.LINE_AA)
                info = f"track {track or 'any'}: {tracked.color} dx {dx:+.0f} dy {dy:+.0f}"
            else:
                info = f"track {track or 'any'}: not found"
            shown = note if now < note_until else ""
            overlay(frame, angles, fps, roi, target, info + ("\n" + shown if shown else ""))
            cv2.imshow(WINDOW, frame)

            key = cv2.waitKey(33 if is_file else 1) & 0xFF       # 파일은 약 30 fps 로 · 창을 그리려면 꼭 필요
            if key in (ord("q"), 27):                            # 27 = Esc
                break
            if key in (ord("r"), ord("b"), ord("a")):
                track = {"r": "red", "b": "blue", "a": None}[chr(key)]
            if key == ord("t"):
                if tracked:
                    target = (tracked.cx, tracked.cy)
                    save_target(target, *got)
                    note = f"target ({target[0]:.0f}, {target[1]:.0f}) saved"
                    print(f"목표 자리 저장: {target} → {VISION_FILE}")
                else:
                    note = "no object to set target"
                note_until = now + 2
            if key == ord("p"):
                note, note_until = "photo saved", now + 2
                print("사진:", save_photo(clean))
            if key == ord("s"):
                if bot is None:
                    note = "no arm (--arm)"
                else:
                    bot.save_pose(args.name)
                    note = f"pose '{args.name}' saved"
                    print(f"자세 저장: {args.name}  {angles}")
                note_until = now + 2
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:   # 창의 X 를 눌러도 끝
                break
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        cv2.destroyAllWindows()
        if bot:
            release(bot)                                         # 3초 세고 토크 풀기 (이미 풀려 있으면 그냥 끝)
            bot.close()


if __name__ == "__main__":
    main()
