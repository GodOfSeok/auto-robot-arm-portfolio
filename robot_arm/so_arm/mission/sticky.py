"""차 바구니 포스트잇 색 배우기 · 확인 — 분홍 → 빨간 공, 파랑 → 파란 공.

    python3 mission/sticky.py --arm                  팔을 wait 자세로 옮긴 뒤 시작 (끝나면 토크 풀기)
    python3 mission/sticky.py                        팔 없이 카메라만

창(VNC)에서
    마우스 클릭   배울 자리 고르기 (포스트잇 한가운데를 클릭. 기본 = 화면 가운데)
    k            그 자리 = 분홍 포스트잇으로 배우기
    b            그 자리 = 파랑 포스트잇으로 배우기
    o            바구니 영역(ROI) 다시 정하기: 마우스로 끌고 Enter (이 영역 안에서만 찾는다)
    s            저장 (색 → data/mission.json, 영역 → project/color.json)
    q · Esc      끝내기

배우지 않아도 기본 범위로 찾는다. 화면 위쪽 글자가 '분홍 → 빨간 공 (5/5)' 처럼 바뀌는지 보고,
잘 안 잡히거나 다른 것이 잡히면 그 포스트잇을 클릭하고 k · b 로 배운다.
조명이 바뀌면 (낮 · 밤, 대회장) 다시 배우는 게 좋다.
"""
import argparse
import sys

from common import go_wait, STICKY_TO_BALL, learn_range, load_settings, save_settings, say, sticky_ranges, window_closed

from soarm.safety import release

WIN = "sticky"
PATCH = 10                                  # 클릭한 자리 둘레 ±10 px (21x21) 를 배운다
STABLE = 5                                  # run.py 와 같이: 같은 색이 5장 연속이어야 확정
NAMES = {"pink": "분홍", "blue": "파랑"}


def text(img, msg, org, color=(255, 255, 255), scale=0.6):
    """검은 바탕 위에 글자 (어떤 배경에서도 보이게)"""
    import cv2
    (tw, th), _ = cv2.getTextSize(msg, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    x, y = org
    cv2.rectangle(img, (x - 3, y - th - 5), (x + tw + 3, y + 5), (0, 0, 0), -1)
    cv2.putText(img, msg, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def patch_hsv(frame, point):
    """point 둘레 조각을 HSV 로 (흐리게 해서 픽셀 잡음을 줄인다)"""
    import cv2
    x, y = point
    h, w = frame.shape[:2]
    x0, x1 = max(0, x - PATCH), min(w, x + PATCH + 1)
    y0, y1 = max(0, y - PATCH), min(h, y + PATCH + 1)
    blur = cv2.GaussianBlur(frame, (5, 5), 0)
    return cv2.cvtColor(blur[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)


def overlap(ranges, hsv_patch) -> float:
    """hsv_patch 픽셀 중 ranges 에 드는 비율 (0~1). 분홍 범위가 파랑 조각을 잡으면 안 된다"""
    import cv2

    from soarm.vision import color_mask
    mask = color_mask(hsv_patch, ranges)
    return cv2.countNonZero(mask) / max(1, mask.size)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", nargs="?", const="auto", help="주면 wait 자세로 옮긴 뒤 시작. 포트는 빼도 된다 (SOARM_PORT · 꽂힌 보드)")
    ap.add_argument("--camera", help="카메라 번호 · /dev/videoN (기본: project/color.json)")
    args = ap.parse_args()

    bot = None
    try:
        if args.arm:
            from soarm import Robot
            bot = Robot(None if args.arm == "auto" else args.arm)
            if "wait" not in bot.poses():
                sys.exit("wait 자세가 없습니다:  python3 scripts/cam_view.py --arm " + args.arm + " --free --name wait")
            bot.torque(True)
            say("wait 자세로 갑니다")
            go_wait(bot, 200)
            bot.wait_until_settled(timeout=10)
        loop(args)
    finally:
        release(bot)                                            # 팔을 썼으면 3초 세고 토크 풀기
        if bot:
            bot.close()


def loop(args):
    import cv2

    from soarm.color import CONFIG_FILE, ColorConfig
    from soarm.vision import biggest, draw_objects, find_objects, open_cam

    cfg = ColorConfig.load()
    roi = list(cfg.roi) if CONFIG_FILE.exists() else None       # 저장한 바구니 영역이 없으면 화면 전체
    source = args.camera if args.camera else cfg.camera
    source = int(source) if isinstance(source, str) and source.isdigit() else source
    try:
        cap = open_cam(source, cfg.width, cfg.height)
    except RuntimeError as e:
        sys.exit(str(e))

    st = load_settings()
    learned = dict(st.get("sticky") or {})                      # 이번에 배운 것 + 예전에 저장한 것
    samples = {}                                                # 이번에 배운 조각 (겹침 검사용)
    point = None                                                # 클릭한 자리 (None = 화면 가운데)
    last, count, dirty = None, 0, False

    def on_mouse(event, x, y, flags, param):
        nonlocal point
        if event == cv2.EVENT_LBUTTONDOWN:
            point = (x, y)

    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 960, 720)
    cv2.setMouseCallback(WIN, on_mouse)
    say("창에서: 클릭 = 자리 · k 분홍 · b 파랑 · o 영역 · s 저장 · q 끝")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            h, w = frame.shape[:2]
            p = point or (w // 2, h // 2)
            min_area = 300 * (w * h) / (640 * 480)              # 해상도가 커지면 같은 크기도 픽셀이 많다
            ranges = {**sticky_ranges(st), **learned}
            blobs = find_objects(frame, ranges=ranges, min_area=min_area, roi=roi)
            b = biggest(blobs)
            color = b.color if b else None
            count = count + 1 if color == last else 1           # run.py 의 read_color 와 같은 '연속 n장' 판정
            last = color

            view = frame.copy()
            draw_objects(view, blobs)
            if roi:
                x, y, rw, rh = [int(v) for v in roi]
                cv2.rectangle(view, (x, y), (x + rw, y + rh), (0, 255, 0), 2)
            cv2.rectangle(view, (p[0] - PATCH, p[1] - PATCH), (p[0] + PATCH, p[1] + PATCH), (0, 255, 255), 2)
            if color:
                sure = "확정" if count >= STABLE else f"{min(count, STABLE)}/{STABLE}"
                msg, col = f"{color} -> {STICKY_TO_BALL[color]} ball ({sure})", (0, 255, 0) if count >= STABLE else (0, 255, 255)
            else:
                msg, col = "no sticky", (200, 200, 200)
            text(view, msg, (10, 30), col, 0.8)
            text(view, "click=spot  k=pink  b=blue  o=area  s=save  q=quit" + ("  *unsaved" if dirty else ""), (10, h - 12))
            cv2.imshow(WIN, view)

            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), 27) or window_closed(WIN):
                break
            if key in (ord("k"), ord("b")):
                name = "pink" if key == ord("k") else "blue"
                hsv = patch_hsv(frame, p)
                learned[name] = learn_range(hsv)
                samples[name] = hsv
                dirty = True
                med = [int(v) for v in hsv.reshape(-1, 3).mean(axis=0)]
                say(f"{NAMES[name]} 배움: 평균 HSV {med} → 범위 {learned[name]}")
                if med[1] < 50:
                    say("  ⚠ 색이 옅게 찍혔습니다 (S < 50). 흰 바구니 · 그림자와 헷갈릴 수 있으니 포스트잇 한가운데를 클릭했는지 확인")
                other = "blue" if name == "pink" else "pink"
                cur = {**sticky_ranges(st), **learned}
                for a, bb in ((name, other), (other, name)):    # 한 색 범위가 다른 색 조각을 잡으면 헷갈린다
                    if bb in samples and overlap(cur[a], samples[bb]) > 0.05:
                        say(f"  ⚠ {NAMES[a]} 범위가 {NAMES[bb]} 포스트잇도 잡습니다. 두 색을 다시 배워 보세요")
            if key == ord("o"):
                r = cv2.selectROI(WIN, frame, showCrosshair=True)
                if r[2] > 0 and r[3] > 0:
                    roi = [int(v) for v in r]
                    dirty = True
                    say(f"바구니 영역 {roi}")
                cv2.setMouseCallback(WIN, on_mouse)             # selectROI 가 마우스를 가져갔다 → 돌려받기
            if key == ord("s"):
                path = save_settings(sticky=learned) if learned else None
                if roi:
                    cfg.roi = roi
                    cfg.save()
                dirty = False
                say(f"저장: 색 {sorted(learned) or '기본값'} → {path or '(배운 색 없음)'}, 영역 {roi or '화면 전체'}")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        if dirty:
            say("저장하지 않고 끝냈습니다 (s 를 눌러야 저장)")


if __name__ == "__main__":
    main()
