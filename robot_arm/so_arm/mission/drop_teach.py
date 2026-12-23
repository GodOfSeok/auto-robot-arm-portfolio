"""공 놓는 자리 외우기 (새 방식) — 카메라로 바구니 자리를 확인하고, 사람이 팔을 직접 옮겨 둔 자세를 그대로 외운다.

    python3 mission/drop_teach.py teach          1) 바구니를 놓을 때마다: 창에서 초록 상자 확인 → Enter → 팔을 손으로 옮겨 Enter → 저장
    python3 mission/drop_teach.py list           2) 외운 자리 목록 (팔 · 카메라 안 씀)
    python3 mission/drop_teach.py remove 3 7     그 번호 자리를 지움
    python3 mission/drop_teach.py test           3) 바구니를 놓고 Enter → 가장 가까운 외운 자리의 자세로 → wait
    python3 mission/drop_teach.py test --open    그 자리에서 그리퍼도 연다 (공을 쥐고 시험할 때)
    --near 40                                    teach · test · list: '가까운 자리' 기준(px)을 바꿔 저장

예전 방식(mission/basket.py teach, data/mission.json 의 basket_samples)은 건드리지 않는다.
이 파일은 data/drop_spots.json 하나에만 저장한다 → 잘 되면 예전 것은 지워도 된다.

원리 (계산 없음)
  · 바구니 자리 = wait 자세 카메라 화면에서 YOLO(data/models/best.onnx) 가 찾은 basket 상자의 가운데 (px)
  · 외우기: (바구니 화면 자리 px, 그때 사람이 팔을 둔 서보 값 1~5) 한 쌍을 그대로 저장
  · 가기: 지금 바구니 화면 자리와 가장 가까운 외운 자리 → near_px 안이면 **그 서보 값 그대로**.
          멀면 가지 않고 "여기를 teach 로 외우세요" 라고 알려 준다 (역기구학 · 각도 · 기울기 제한 없음)
  · 서보가 갈 수 있는 범위는 data/calibration.json (캘리브레이션) 뿐이다
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

from common import ROOT, go_wait, grip, load_settings, say, show, window_closed

SPOTS_FILE = ROOT / "data" / "drop_spots.json"   # 이 방식의 저장 파일 (예전 data/mission.json 과 따로)
NEAR_PX = 40                    # 기본: 외운 자리와 화면에서 40 px 안이면 그 자세로 간다
CAM_SIZE = (1280, 720)          # 그리퍼 카메라 가장 넓은 모드 (MJPG 1280x720)
YOLO_CONF = 0.4                 # YOLO 점수 기준
SEE_FRAMES = 10                 # 자리를 잴 때 몇 장을 보나 (가운데값)
SEE_SPREAD_PX = 8               # 그 장들의 바구니 가운데가 이보다 흔들리면 '확실하지 않음'
SPEED = 150                     # 팔 속도 (틱/초 ≈ 13°/s). 빠르면 12V 가 순간 모자라 토크가 꺼질 수 있다
LIVE_EVERY = 0.33               # 창에서는 YOLO 를 0.33초에 한 번만 (Pi CPU · VNC 가 버티게)
WIN = "drop_teach"

_detector = "unset"             # YOLO. 처음 쓸 때 한 번 불러온다 (시험: set_detector)


# ── 저장 파일 ─────────────────────────────────────────────────────────────
def load() -> dict:
    """data/drop_spots.json → {"spots": [...], "near_px": .., "cam_size": [w, h]} (없으면 빈 것)"""
    try:
        data = json.loads(SPOTS_FILE.read_text(encoding="utf-8"))
    except (FileNotFoundError, ValueError):
        data = {}
    data.setdefault("spots", [])
    data.setdefault("removed", [])
    return data


def save(data: dict) -> None:
    """임시 파일에 다 쓴 뒤 바꿔 끼운다 → 쓰는 도중 꺼져도 파일이 반쯤 깨지지 않는다"""
    SPOTS_FILE.parent.mkdir(parents=True, exist_ok=True)
    tmp = SPOTS_FILE.with_name(SPOTS_FILE.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(json.dumps(data, indent=2, ensure_ascii=False))
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, SPOTS_FILE)


def near_px(data=None) -> float:
    data = load() if data is None else data
    return float(data.get("near_px") or NEAR_PX)


def spot_positions(spot) -> dict:
    """외운 서보 값 1~5 (파일에서 읽으면 번호가 글자라 둘 다 받는다)"""
    pos = spot["pos"]
    return {sid: int(pos[sid] if sid in pos else pos[str(sid)]) for sid in range(1, 6)}


def nearest(spots, px):
    """화면 자리 px 와 가장 가까운 외운 자리 → (번호 1부터, 화면 거리 px). 없으면 (None, inf)"""
    if not spots:
        return None, math.inf
    d = [math.hypot(s["px"][0] - px[0], s["px"][1] - px[1]) for s in spots]
    i = int(np.argmin(d))
    return i + 1, float(d[i])


# ── 카메라 · YOLO ─────────────────────────────────────────────────────────
def set_detector(det) -> None:
    global _detector
    _detector = det


def get_detector():
    """data/models/best.onnx 로 만든 YOLO. 못 쓰면 멈춘다 (이 방식은 YOLO 바구니 상자만 쓴다)"""
    global _detector
    if _detector == "unset":
        try:
            from detector import MODEL_FILE, Detector
        except ImportError:
            sys.exit("onnxruntime 이 없습니다:  pip3 install --break-system-packages onnxruntime")
        if not MODEL_FILE.exists():
            sys.exit(f"YOLO 모델이 없습니다: {MODEL_FILE}")
        _detector = Detector(MODEL_FILE, conf=YOLO_CONF)
    return _detector


def open_camera(camera=None):
    """그리퍼 카메라를 MJPG 1280x720 으로 열고, 늘 최신 화면을 주게 감싼다"""
    import cv2

    from soarm.color import ColorConfig
    from soarm.vision import LatestFrame, open_cam
    source = camera if camera else ColorConfig.load().camera
    source = int(source) if isinstance(source, str) and source.isdigit() else source
    cap = open_cam(source, CAM_SIZE[0], CAM_SIZE[1], mjpg=True)
    got = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    if got != CAM_SIZE:
        say(f"⚠ 카메라가 {CAM_SIZE[0]}x{CAM_SIZE[1]} 대신 {got[0]}x{got[1]} 로 열렸습니다")
    return LatestFrame(cap)


def cam_size(cap) -> list:
    import cv2
    return [int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))]


def check_cam_size(cap, data) -> None:
    """외운 해상도와 지금 카메라 해상도가 다르면 멈춘다 (화면 자리 px 가 다 달라짐)"""
    got, had = cam_size(cap), data.get("cam_size")
    if data["spots"] and had and list(had) != got:
        sys.exit(f"{had[0]}x{had[1]} 화면으로 외웠는데 지금은 {got[0]}x{got[1]} 입니다 (카메라 확인)")


def find_basket(frame):
    """한 장에서 YOLO basket 상자 (점수 1등) → Det(cx, cy, box, conf) 또는 None. 그 화면에서 찾은 것 전부도 같이"""
    det = get_detector()
    found = det(frame)
    return det.best(found, "basket"), found


def measure(cap, frames=SEE_FRAMES):
    """바구니 자리를 여러 장으로 잰다 → dict(cx, cy, box, conf, seen, spread) 또는 None (반 넘게 못 찾음).
    spread = 장마다 가운데가 흔들린 정도 (px). 크면 YOLO 상자가 불안정한 것"""
    for _ in range(3):                                          # 쌓여 있던 예전 화면 버리기
        cap.read()
    hits = []
    for _ in range(frames):
        ok, frame = cap.read()
        if not ok:
            continue
        b, _ = find_basket(frame)
        if b is not None:
            hits.append(b)
    if len(hits) <= frames // 2:
        return None
    cx = float(np.median([h.cx for h in hits]))
    cy = float(np.median([h.cy for h in hits]))
    spread = float(max(math.hypot(h.cx - cx, h.cy - cy) for h in hits))
    mid = min(hits, key=lambda h: math.hypot(h.cx - cx, h.cy - cy))
    return {"cx": cx, "cy": cy, "box": [int(v) for v in mid.box], "conf": round(float(np.median([h.conf for h in hits])), 2),
            "seen": f"{len(hits)}/{frames}", "spread": spread}


def draw(frame, basket, found, spots, limit, text):
    """창 그림: YOLO 가 찾은 것 · 바구니 (초록) · 외운 자리들 (점, 기준 안이면 노란 원) · 아래 안내"""
    import cv2
    from detector import draw as draw_dets
    v = frame.copy()
    draw_dets(v, [d for d in found if d.name != "basket"])
    for i, s in enumerate(spots, 1):                            # 외운 자리 = 작은 하늘색 점 + 번호
        x, y = int(s["px"][0]), int(s["px"][1])
        cv2.circle(v, (x, y), 4, (255, 200, 0), -1)
        cv2.putText(v, str(i), (x + 5, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 200, 0), 1)
    if basket is not None:
        x, y, w, h = [int(t) for t in basket.box]
        cv2.rectangle(v, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.drawMarker(v, (int(basket.cx), int(basket.cy)), (0, 255, 0), cv2.MARKER_CROSS, 20, 2)
        n, d = nearest(spots, (basket.cx, basket.cy))
        top = f"basket {basket.conf:.2f}  ({basket.cx:.0f}, {basket.cy:.0f})"
        if n is not None:
            top += f"  nearest #{n} {d:.0f}px" + ("  (taught)" if d <= limit else "")
            if d <= limit:
                s = spots[n - 1]
                cv2.circle(v, (int(s["px"][0]), int(s["px"][1])), int(limit), (0, 220, 255), 1)
        cv2.putText(v, top, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    else:
        cv2.putText(v, "no basket", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (160, 160, 160), 2)
    cv2.putText(v, text, (10, v.shape[0] - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return v


def watch(cap, spots, limit, text, keys):
    """창에 카메라 + 바구니를 계속 보여 주다가 keys 중 하나가 눌리면 그 글자를 돌려준다 (창을 닫으면 'q')"""
    import cv2
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 800, 450)
    last_t, basket, found = 0.0, None, []
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        if time.time() - last_t >= LIVE_EVERY:
            last_t = time.time()
            basket, found = find_basket(frame)
        show(WIN, draw(frame, basket, found, spots, limit, text))
        key = cv2.waitKey(30) & 0xFF
        if key in (13, 10):
            key = ord("\n")
        if chr(key) in keys:
            return chr(key)
        if key == 27 or window_closed(WIN):
            return "q"


# ── 팔 ───────────────────────────────────────────────────────────────────
def go_spot(bot, spot, speed=SPEED) -> None:
    """외운 서보 값 1~5 그대로 (계산 없음). 그리퍼(6)는 그대로 둔다"""
    from soarm.safety import ensure_locked
    ensure_locked(bot, [1, 2, 3, 4, 5])
    bot._move_positions(spot_positions(spot), speed)
    bot.wait_until_settled(timeout=10)


def plan(spots, px, limit):
    """화면 자리 px → (외운 자리 dict 또는 None, 번호, 거리 px). 기준보다 멀면 자리 None"""
    n, d = nearest(spots, px)
    if n is None or d > limit:
        return None, n, d
    return spots[n - 1], n, d


# ── 단계 ─────────────────────────────────────────────────────────────────
def teach(bot, cap, ask=input, choose=None) -> list:
    """바구니를 놓을 때마다: wait 에서 창으로 바구니 확인 (Enter) → 여러 장으로 자리 재기 →
    토크 풀고 사람이 팔을 공 놓을 자리에 → Enter → 서보 값 1~5 저장 (한 자리마다 바로 파일에).
    u = 마지막 자리 지우기, q = 끝. choose: 시험용 (창 대신 키를 돌려주는 함수)"""
    from soarm.safety import ensure_locked
    data = load()
    data["cam_size"] = cam_size(cap) if data.get("cam_size") is None else data["cam_size"]
    limit = near_px(data)
    say(f"외운 자리 {len(data['spots'])}개 (파일: {SPOTS_FILE.name}, 가까운 자리 기준 {limit:g} px)")
    while True:
        go_wait(bot, SPEED)
        say(f"[{len(data['spots']) + 1}번째] 바구니를 새 자리에 놓고 → 창에서 초록 상자가 바구니에 맞으면 Enter "
            "(u = 마지막 것 지우기, q = 끝)")
        key = (choose or watch)(cap, data["spots"], limit, "Enter=use this spot  u=undo last  q=quit", "\nuq")
        if key == "q":
            break
        if key == "u":
            if data["spots"]:
                data["removed"].append(data["spots"].pop())
                save(data)
                say(f"  마지막 자리를 지웠습니다 ({len(data['spots'])}개 남음)")
            continue
        m = measure(cap)
        if m is None:
            say("  YOLO 가 바구니를 절반 넘게 못 찾았습니다 → 바구니를 조금 옮겨 다시")
            continue
        if m["spread"] > SEE_SPREAD_PX:
            say(f"  바구니 상자가 {m['spread']:.0f} px 흔들립니다 (기준 {SEE_SPREAD_PX}) → 바구니 · 조명 확인 후 다시")
            continue
        n, d = nearest(data["spots"], (m["cx"], m["cy"]))
        say(f"  바구니: 화면 ({m['cx']:.0f}, {m['cy']:.0f}), 점수 {m['conf']}, {m['seen']}장에서 찾음, 흔들림 {m['spread']:.1f} px"
            + ("" if n is None else f" · 가장 가까운 외운 자리 {n}번까지 {d:.0f} px"))
        ask("  팔을 받치고 Enter → 토크가 풀립니다 > ")
        bot.torque(False)
        ask("  그리퍼를 공 놓을 자리 (바구니 한가운데 위) 에 손으로 두고 Enter > ")
        pos = {sid: int(p) for sid, p in bot.positions().items() if sid <= 5}
        bot.torque(True)                                        # 일부러 풀었던 토크 → 지금 자리에서 다시 켬
        ensure_locked(bot, [1, 2, 3, 4, 5])
        data["spots"].append({"px": [round(m["cx"], 1), round(m["cy"], 1)], "box": m["box"], "conf": m["conf"],
                              "pos": pos, "saved": time.strftime("%Y-%m-%d %H:%M:%S")})
        save(data)
        say(f"  저장 → {len(data['spots'])}번 자리  서보 {pos}")
    return data["spots"]


def print_list(data) -> None:
    spots, limit = data["spots"], near_px(data)
    if not spots:
        say("외운 자리가 없습니다:  python3 mission/drop_teach.py teach")
        return
    say(f"외운 자리 {len(spots)}개 · 화면 {data.get('cam_size')} · 가까운 자리 기준 {limit:g} px")
    say("  번호  화면(px)          서보 1~5")
    for i, s in enumerate(spots, 1):
        p = spot_positions(s)
        say(f"  {i:>3}  {str([int(v) for v in s['px']]):<16}  {[p[k] for k in range(1, 6)]}")
    xs, ys = [s["px"][0] for s in spots], [s["px"][1] for s in spots]
    say(f"  화면 범위: 가로 {min(xs):.0f}~{max(xs):.0f}, 세로 {min(ys):.0f}~{max(ys):.0f}")
    for i in range(len(spots)):                                 # 거의 같은 자리를 두 번 외운 것
        for j in range(i + 1, len(spots)):
            d = math.hypot(spots[i]["px"][0] - spots[j]["px"][0], spots[i]["px"][1] - spots[j]["px"][1])
            if d <= limit / 3:
                a, b = spot_positions(spots[i]), spot_positions(spots[j])
                diff = max(abs(a[k] - b[k]) for k in range(1, 6))
                say(f"  {i + 1}번 · {j + 1}번: 화면 {d:.0f} px 차이, 서보 최대 {diff} 차이"
                    + ("  ⚠ 같은 자리인데 자세가 많이 다름 (remove 로 하나 지우기)" if diff > 100 else ""))


def remove(numbers) -> None:
    data = load()
    bad = [n for n in numbers if not 1 <= n <= len(data["spots"])]
    if bad:
        sys.exit(f"없는 번호: {bad} (1~{len(data['spots'])}번)")
    drop = set(numbers)
    data["removed"] += [s for i, s in enumerate(data["spots"], 1) if i in drop]
    data["spots"] = [s for i, s in enumerate(data["spots"], 1) if i not in drop]
    save(data)
    say(f"{sorted(drop)}번을 지웠습니다 → {len(data['spots'])}개 (번호가 새로 매겨집니다)")


def test(bot, cap, open_grip=False, ask=input) -> None:
    """바구니를 놓고 Enter → wait 에서 자리를 재고 → 가장 가까운 외운 자리가 기준 안이면 그 자세로 → 잠깐 → wait"""
    data = load()
    limit = near_px(data)
    if not data["spots"]:
        sys.exit("외운 자리가 없습니다:  python3 mission/drop_teach.py teach")
    say(f"외운 자리 {len(data['spots'])}개, 가까운 자리 기준 {limit:g} px")
    while True:
        if ask("\n바구니를 놓고 Enter (끝: q) > ").strip().lower() == "q":
            return
        go_wait(bot, SPEED)
        m = measure(cap)
        if m is None:
            say("바구니가 안 보입니다")
            continue
        spot, n, d = plan(data["spots"], (m["cx"], m["cy"]), limit)
        if spot is None:
            say(f"바구니 화면 ({m['cx']:.0f}, {m['cy']:.0f}): 가장 가까운 {n}번이 {d:.0f} px — 기준 {limit:g} px 보다 멀어 가지 않습니다 "
                "→ 이 자리를 teach 로 외우세요")
            continue
        say(f"바구니 화면 ({m['cx']:.0f}, {m['cy']:.0f}) → {n}번 자리 ({d:.0f} px) 의 자세 그대로  서보 {spot_positions(spot)}")
        go_spot(bot, spot)
        if open_grip:
            grip(bot, load_settings()["open"])
        time.sleep(1.0)
        go_wait(bot, SPEED)


# ── 실행 ─────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description="공 놓는 자리 외우기 (카메라 확인 → 팔을 손으로 → 그대로 저장)")
    ap.add_argument("step", choices=["teach", "test", "list", "remove"])
    ap.add_argument("nums", nargs="*", help="remove: 지울 번호들 · 그 밖: 팔 포트 (빼면 SOARM_PORT · 꽂힌 보드)")
    ap.add_argument("--camera", help="카메라 번호 · /dev/videoN (기본: project/color.json)")
    ap.add_argument("--near", type=float, metavar="PX", help=f"가까운 자리 기준 (기본 {NEAR_PX} px) 을 바꿔 저장")
    ap.add_argument("--open", action="store_true", help="test: 외운 자리에서 그리퍼를 연다")
    args = ap.parse_args()
    if args.near is not None:
        data = load()
        data["near_px"] = args.near
        save(data)
    if args.step == "list":
        print_list(load())
        return
    if args.step == "remove":
        if not args.nums:
            sys.exit("지울 번호를 주세요:  python3 mission/drop_teach.py remove 3 7")
        remove([int(n) for n in args.nums])
        print_list(load())
        return

    import cv2

    from soarm import Robot, RobotError
    from soarm.safety import release
    get_detector()                                              # 모델이 없으면 팔을 켜기 전에 멈춘다
    try:
        cap = open_camera(args.camera)
    except RuntimeError as e:
        sys.exit(str(e))
    check_cam_size(cap, load())
    bot = Robot(args.nums[0] if args.nums else None)
    try:
        if "wait" not in bot.poses():
            sys.exit("wait 자세가 없습니다:  python3 scripts/cam_view.py --arm --free --name wait")
        bot.torque(True)
        if args.step == "teach":
            spots = teach(bot, cap)
            say(f"외운 자리 {len(spots)}개 → {SPOTS_FILE}.  확인: python3 mission/drop_teach.py test")
        else:
            test(bot, cap, open_grip=args.open)
        go_wait(bot, SPEED)
    except KeyboardInterrupt:
        bot.stop()
        say("멈춤")
    except RobotError as e:
        bot.stop()
        say(f"오류: {e}")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        release(bot)                                            # 3초 세고 토크 풀기
        bot.close()


if __name__ == "__main__":
    main()
