"""카메라로 팔 움직임 자동 검사 + '1 cm 움직이면 화면에서 몇 픽셀' 재기 (자 없이).

    python3 scripts/cam_check.py /dev/ttyACM0
    python3 scripts/cam_check.py /dev/ttyACM0 --color blue --size 640x360

준비: 책상에 빨간 공(또는 빨간 물건) 하나. VNC 터미널에서 실행 (카메라 창이 뜬다).
1. 팔을 손으로 공 위 10 cm 쯤, 그리퍼가 바닥을 보게 두고 Enter → 잠긴다
2. 팔이 앞뒤(x) · 좌우(y) · 위아래(z) 로 1 cm 씩 갔다가 돌아온다. 그때마다 공이 화면에서 어디로
   몇 픽셀 움직였는지 잰다 (12번 움직임, 1분쯤)
3. 결과를 합격 · 불합격으로 보여 준다. 다 합격이면 '1 cm = 몇 픽셀' 을 project/vision.json 에 저장
   → 다음 단계(공을 보고 따라가기)가 이 값을 쓴다

검사하는 것
    앞뒤 · 좌우로 움직이면 공이 화면에서 움직인다        (팔이 계산대로 움직이는가)
    앞뒤와 좌우가 화면에서 서로 수직인 방향이다          (방향이 섞이지 않는가)
    +1 cm 와 -1 cm 가 비슷한 거리다                     (한쪽만 덜 가지 않는가)
    위아래로 움직이면 공이 거의 제자리에서 크기만 바뀐다  (그리퍼가 비스듬히 오르내리지 않는가 — 집기에 중요)
    갔다가 돌아오면 공이 원래 자리로 온다 (3 mm 안)      (되돌아오는 정확도)
"""
import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 설치(pip install -e) 안 해도 soarm 을 찾게
import cv2  # noqa: E402
import numpy as np  # noqa: E402

from soarm import Robot  # noqa: E402
from soarm.cartesian import Jogger, Unreachable  # noqa: E402
from soarm.safety import release  # noqa: E402
from soarm.vision import biggest, draw_objects, find_objects, open_cam, update_vision  # noqa: E402

STEP_CM = 1.0
SPEED = 100                      # 서보 속도 (틱/초) — 천천히
WINDOW = "cam check"
AXES = {"x": "앞뒤", "y": "좌우", "z": "위아래"}


def measure(cap, color, min_area, frames=7, show=True):
    """공의 화면 위치 (cx, cy, 반지름) — 여러 장의 가운데값 (한두 장 흔들려도 괜찮게)"""
    for _ in range(4):                     # 카메라 안에 쌓여 있던 '움직이기 전' 사진을 버린다
        cap.read()
    pts = []
    for _ in range(frames):
        ok, frame = cap.read()
        if not ok:
            continue
        blobs = find_objects(frame, min_area=min_area)
        b = biggest(blobs, color)
        if b:
            pts.append((b.cx, b.cy, b.radius))
        if show:
            draw_objects(frame, blobs)
            cv2.imshow(WINDOW, frame)
            cv2.waitKey(1)
    if len(pts) < frames // 2 + 1:
        raise LookupError(f"{color} 물체가 화면에 안 보입니다 (공이 화면 안에 있는지, 색이 잡히는지 cam_view 로 확인)")
    return np.median(np.array(pts), axis=0)


def run_moves(jog, look, step_cm=STEP_CM, settle=0.5, log=print):
    """축마다 +step · -step 으로 갔다가 돌아오며 화면 변화를 잰다.

    look() → (cx, cy, r).  반환: {"x": {"plus": (dx, dy, dr), "minus": ..., "back": 픽셀}, ...}
    """
    out = {}
    for axis in ("x", "y", "z"):
        base = look()
        rec = {"back": 0.0}
        for name, sign in (("plus", 1), ("minus", -1)):
            d = {"x": 0.0, "y": 0.0, "z": 0.0}
            d[axis] = sign * step_cm / 100
            log(f"  {axis} {sign * step_cm:+.0f} cm ({AXES[axis]})...")
            jog.execute(jog.plan(d["x"], d["y"], d["z"]))
            time.sleep(settle)                                  # 팔 · 카메라 흔들림이 멎을 때까지
            moved = look()
            rec[name] = tuple(moved - base)
            jog.execute(jog.plan(-d["x"], -d["y"], -d["z"]))    # 원래 자리로
            time.sleep(settle)
            back = look()
            rec["back"] = max(rec["back"], float(np.hypot(*(back - base)[:2])))
        out[axis] = rec
    return out


def evaluate(res, step_cm=STEP_CM):
    """측정값 → (검사 목록 [(합격?, 설명)], 1 cm 당 화면 이동 {"x": (px, py), ...})"""
    per_cm = {a: (np.array(r["plus"][:2]) - np.array(r["minus"][:2])) / (2 * step_cm) for a, r in res.items()}
    size = {a: float(np.hypot(*v)) for a, v in per_cm.items()}
    checks = []

    for a in ("x", "y"):
        checks.append((size[a] >= 3, f"{AXES[a]}({a}) 1 cm → 화면 {size[a]:.1f} 픽셀 움직임 (3 픽셀 이상이어야)"))

    if size["x"] >= 3 and size["y"] >= 3:
        cos = per_cm["x"] @ per_cm["y"] / (size["x"] * size["y"])
        ang = math.degrees(math.acos(max(-1.0, min(1.0, cos))))
        checks.append((70 <= ang <= 110, f"앞뒤와 좌우가 화면에서 {ang:.0f}° 차이 (90° 근처여야: 방향이 안 섞임)"))

    for a in ("x", "y"):
        p, m = np.hypot(*res[a]["plus"][:2]), np.hypot(*res[a]["minus"][:2])
        ratio = p / m if m > 0 else float("inf")
        checks.append((0.6 <= ratio <= 1.6, f"{AXES[a]} +1 cm {p:.1f} 픽셀 / -1 cm {m:.1f} 픽셀 (비슷해야)"))

    side = (size["x"] + size["y"]) / 2
    zr = size["z"] / side if side > 0 else float("inf")
    checks.append((zr <= 0.35, f"위아래 1 cm 에 공이 옆으로 {size['z']:.1f} 픽셀 밀림 = 앞뒤·좌우의 {zr * 100:.0f}% "
                               "(35% 이하여야: 그리퍼가 똑바로 오르내림)"))
    r_up, r_down = res["z"]["plus"][2], res["z"]["minus"][2]
    checks.append((r_down > r_up, f"내려가면 공이 커짐 (반지름 변화 위 {r_up:+.1f} / 아래 {r_down:+.1f} 픽셀)"))

    back = max(r["back"] for r in res.values())
    back_mm = back / side * 10 if side > 0 else float("inf")    # 픽셀 → mm (1 cm 당 픽셀로 나눠서)
    checks.append((back_mm <= 3, f"갔다가 돌아오면 원래 자리에서 {back:.1f} 픽셀 ≈ {back_mm:.1f} mm 어긋남 "
                                 "(3 mm 이하여야. 다음 단계에서 다시 보고 고치므로 이 정도면 충분)"))
    return checks, {a: [round(float(v[0]), 2), round(float(v[1]), 2)] for a, v in per_cm.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", help="팔 포트 (예: /dev/ttyACM0). 빼면 SOARM_PORT · 꽂힌 보드")
    ap.add_argument("--camera", default="0", help="카메라 번호 · /dev/videoN")
    ap.add_argument("--size", default="640x480", help="해상도 (cam_view 와 같게)")
    ap.add_argument("--color", default="red", choices=["red", "blue"])
    args = ap.parse_args()

    w, h = (int(v) for v in args.size.lower().split("x"))
    try:
        cap = open_cam(int(args.camera) if args.camera.isdigit() else args.camera, w, h, mjpg=(w * h > 640 * 480))
    except RuntimeError as e:
        sys.exit(str(e))
    got = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    min_area = 150 * got[0] * got[1] / (640 * 480)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)

    bot = Robot(args.port, speed=SPEED)
    try:
        check(bot, cap, args, min_area, got)
    finally:
        cap.release()
        cv2.destroyAllWindows()
        release(bot)                                            # 3초 세고 토크 풀기
        bot.close()


def check(bot, cap, args, min_area, got):
    if not bot.is_locked():
        input(f"팔을 손으로 {args.color} 공 위 10 cm 쯤, 그리퍼가 바닥을 보게 두고 Enter (잠급니다)...")
    bot.torque(True)
    jog = Jogger(bot)

    def look():
        return measure(cap, args.color, min_area)

    try:
        start = look()
        print(f"공 찾음: 화면 ({start[0]:.0f}, {start[1]:.0f}), 반지름 {start[2]:.0f} 픽셀. "
              f"손끝 높이 {jog.tip()[2] * 1000:.0f} mm. 움직입니다 (멈추려면 Ctrl+C)")
        res = run_moves(jog, look)
    except LookupError as e:
        sys.exit(str(e))
    except Unreachable as e:
        sys.exit(f"팔이 그쪽으로 못 갑니다: {e}. 팔을 조금 더 가운데 · 높은 자세에서 다시 해 보세요")
    except KeyboardInterrupt:
        bot.stop()
        print("\n멈춤")
        return

    checks, per_cm = evaluate(res)
    print("\n결과")
    for ok, text in checks:
        print(("  ✅ " if ok else "  ❌ ") + text)
    if all(ok for ok, _ in checks):
        path = update_vision(px_per_cm=per_cm, calib_size=list(got), calib_tip_z_mm=round(float(jog.tip()[2] * 1000), 1))
        print(f"\n모두 합격. 1 cm 당 화면 이동 {per_cm} 저장 → {path}")
    else:
        print("\n불합격이 있습니다. 이 화면을 캡처해서 보여 주세요 (저장하지 않음)")


if __name__ == "__main__":
    main()
