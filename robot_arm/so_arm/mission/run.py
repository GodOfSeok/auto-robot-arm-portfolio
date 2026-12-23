"""배송 미션 실행 — 팔 카메라(YOLO)가 차를 보고 세우고, 바구니 안 공 색과 같은 공을 넣고, 차를 보낸다.

    python3 mission/run.py                   계속 (차가 올 때마다)
    python3 mission/run.py --once            한 번만 하고 끝
    python3 mission/run.py --no-car          차에 신호를 보내지 않음 (화면에만 찍음 — 차 없이 시험)
    python3 mission/run.py --look            바구니 · 색만 보고 말해 준다 (팔은 wait 에서 안 움직임, 차 신호 없음)
    python3 mission/run.py --enter           카메라로 기다리지 않고 Enter 로 시작 (slow · stop 없이, 결과는 보냄)

먼저 한 번: data/models/best.onnx (YOLO), python3 mission/basket.py teach (떨어뜨리는 자리), zone (정지 구역)
차 신호는 mission/car_link.py (ROS2 /arm/command). ROS2 가 없으면 자동으로 화면에만 찍는다.

흐름 (상태 기계)
    WATCH   wait 자세에서 카메라로 본다 (YOLO)
              · (car_slow: true 일 때만) car 가 처음 보이면 → 차에 slow (바로 한 번, 기다리지 않음)
              · basket 가운데가 정지 구역(basket.py zone)에 들어오면 (1장) → 바로 차에 stop
                (움직이는 속도로 stop_lead_sec 초 뒤 자리를 예측해서, 들어올 자리면 미리 stop)
    SETTLE  1초 기다림 (차가 완전히 서게) → 바구니 자리를 다시 본다 (5장 가운데값)
    READ    바구니 상자 안에서 공 색 (빨강 → 빨간 공, 파랑 → 파란 공). 5장 연속 같은 색이어야 확정.
            5초 안에 못 정하면 넣지 않음 → fail (다른 색을 넣으면 -20 → 모르면 안 넣는다)
    PICK    above_<색> → 열기 → <색> → 닫기 → above_<색>  (--check-grip 이면 잡았나 보고 3번까지)
    BACK    wait 자세로 돌아온다 (공을 든 채)
    LOOK    wait 카메라로 바구니 자리를 다시 본다 (지금 자리)
    PLACE   그 화면 자리에 맞는 떨어뜨리는 자세 (basket.py teach 예시로 계산) → 위 5 cm 를 거쳐 내려가 → 열기 → wait
    REPORT  넣었으면 차에 go, 아니면 fail → 바구니가 화면에서 사라질 때까지 (차가 떠날 때까지) 기다림 → WATCH
Ctrl+C: 그 자리에서 멈춘다. 끝낼 때는 3초 세고 토크를 푼다 (팔을 받치세요).
"""
import argparse
import sys
import time

import basket
from common import show as show_win
from common import STICKY_TO_BALL, go_wait, grip, is_holding, load_settings, read_color, say, sticky_ranges

from car_link import CarLink

from soarm import Robot, RobotError  # noqa: E402
from soarm.cartesian import Unreachable  # noqa: E402
from soarm.safety import ensure_locked, release  # noqa: E402

BASE_FAST, BASE_SLOW = 300, 150  # 기본 속도 (--speed 1). set_speed 가 배수를 곱해 FAST · SLOW 를 정한다
FAST, SLOW = 300, 150            # 서보 속도 (틱/초, 4096틱 = 한 바퀴). 300 ≈ 26°/s, 150 ≈ 13°/s (공 근처)
                                 # 450 에서 팔 전체 토크가 한꺼번에 꺼진 적이 있어 낮춤 (12V 전원 순간 부족 의심)
MAX_TRIES = 3


def set_speed(scale: float) -> None:
    """팔 속도만 scale 배로: FAST · SLOW (저장한 자세로 갈 때 · 공 집을 때) 와
    basket.travel_speed (높이 유지 이동 — wait ↔ 공 위 ↔ 바구니). 가는 길 · 자세 · 순서는 그대로"""
    global FAST, SLOW
    scale = float(scale)
    if scale <= 0:
        sys.exit("--speed 는 0 보다 커야 합니다 (예: 1.5)")
    FAST, SLOW = int(round(BASE_FAST * scale)), int(round(BASE_SLOW * scale))
    basket.SPEED_SCALE = scale
    if scale != 1:
        say(f"팔 속도 {scale:g}배: FAST {FAST} · SLOW {SLOW} · 높이 유지 이동 {basket.travel_speed()} (틱/초)")
    if FAST > 450:
        say("  ⚠ 예전에 450 에서 팔 전체 토크가 한꺼번에 꺼진 적이 있습니다 (12V 순간 부족). 꺼지면 배수를 낮추세요")


DROP_WAIT = 0.5                  # 그리퍼를 연 뒤 공이 떨어질 때까지 (초)
DIRECT_PLACE = True              # 공을 집은 뒤 wait 에 들르지 않고 받침대에서 바로 바구니로. data/mission.json direct_place: false 로 예전처럼
LOOK_RETRY_SEC = 5.0            # stop 뒤 바구니가 안 보이면 이 시간까지 다시 본다 (그래도 없으면 fail). data/mission.json look_retry_sec
GO_EARLY = True                  # 공이 그리퍼에서 떨어진 걸 카메라로 확인하면, 팔이 wait 로 돌아가기 전에 (위로 go_clear_cm 빠진 뒤) 차에 go.
                                 # 확인이 안 되면 예전처럼 wait 에 돌아온 뒤 go. data/mission.json go_early: false 로 끈다
RELEASE_RATIO = 0.6              # 놓은 뒤 그 색 넓이가 놓기 전의 이 비율보다 작아지면 '공이 떨어짐' (든 공은 카메라 바로 앞이라 크다).
                                 # 바구니에 같은 색 공이 이미 있어 놓은 뒤에도 절반쯤 남음 (11-16 시연: 92714 → 46612 = 50%).
                                 # 공이 그리퍼에 끼면 거의 100% 그대로. data/mission.json release_ratio
MIN_HELD_AREA = 5000             # 놓기 전 그 색 넓이가 이보다 작으면 든 공이 화면에 안 보이는 것 → 판단 안 함 (1280x720 기준 px²)


def held_area(cap, color, frames=3) -> float:
    """화면에서 color 공 덩어리 중 가장 큰 넓이 (frames 장의 가운데값, px²). 그리퍼에 든 공은 카메라 바로 앞이라 아주 크다"""
    from soarm.vision import biggest, find_objects
    areas = []
    for _ in range(frames):
        ok, frame = cap.read()
        if not ok:
            continue
        b = biggest(find_objects(frame, min_area=300), color)
        areas.append(b.area if b else 0.0)
    return float(sorted(areas)[len(areas) // 2]) if areas else 0.0


def released(before: float, after: float, ratio: float = RELEASE_RATIO) -> bool:
    """놓기 전 · 후 넓이로 '공이 그리퍼에서 떨어졌나'. 놓기 전에 든 공이 안 보였으면 False (모름 → 예전처럼)"""
    return before >= MIN_HELD_AREA and after < ratio * before


def set_waits(bot, st) -> None:
    """동작 사이 기다리는 시간 (data/mission.json, 없으면 지금까지와 같음). --speed 와 따로 — 움직이는 속도가 아니라 '멈칫' 을 줄인다
      settle_still_sec  목표 바로 앞에서 이만큼 멈춰 있으면 '도착' (기본 0.5). 0.3 이 무난, 0.2 아래는 출발 직후를 도착으로 착각할 수 있음
      settle_tol_deg    목표에서 이 각도 안이면 '도착' (기본 0.5)
      stop_settle_sec   stop 뒤 차가 완전히 설 때까지 (기본 1.0)
      drop_wait_sec     공을 놓은 뒤 (기본 0.5)"""
    global STOP_SETTLE, DROP_WAIT
    STOP_SETTLE = float(st.get("stop_settle_sec", STOP_SETTLE))
    DROP_WAIT = float(st.get("drop_wait_sec", DROP_WAIT))
    if "settle_still_sec" in st and hasattr(bot, "settle_still_sec"):
        bot.settle_still_sec = float(st["settle_still_sec"])
    if "settle_tol_deg" in st and hasattr(bot, "settle_tol_deg"):
        bot.settle_tol_deg = float(st["settle_tol_deg"])
    keys = ("settle_still_sec", "settle_tol_deg", "stop_settle_sec", "drop_wait_sec")
    if any(k in st for k in keys):
        say(f"기다림: 도착 {getattr(bot, 'settle_tol_deg', 0.5)}° · 멈칫 {getattr(bot, 'settle_still_sec', 0.5)}초 · "
            f"stop 뒤 {STOP_SETTLE}초 · 공 놓은 뒤 {DROP_WAIT}초")
GRAB_RAISE_MM = {"red": 0.0, "blue": 0.0}   # 기본 0 = 가르친 높이 그대로. 공 잡는 높이를 가르친 자세보다 이만큼(mm) 위로 (손으로 1 mm 는 맞추기 힘듦).
                                 # data/mission.json 의 "grab_raise_mm": {"blue": 1.5} 처럼 바꾼다 (− 면 아래로)
STOP_FRAMES = 1                  # 바구니 가운데가 정지 구역에 이만큼 연속이면 stop. 2026-11-11 실물: 2장 연속을 기다리는 사이
                                 # 차가 구역을 지나감 (YOLO 가 1초에 2~3장) → 1장이면 바로 stop
DRAW_EVERY = 0.2                 # 차를 지켜볼 때 창 그림은 0.2초에 한 번만 (그리는 시간까지 YOLO 에 쓰게)
STOP_LEAD_SEC = 0.5              # 예측 정지: 바구니가 '이 시간 뒤' 에 정지 구역 안일 자리면 지금 stop.
                                 # 사진 한 장 (YOLO) + stop 이 차에 닿아 바퀴가 서는 시간만큼 미리 → 빠른 차도 덜 지나침.
                                 # data/mission.json 의 stop_lead_sec 로 바꾼다 (0 = 예측 안 함, 지금 자리만)
MAX_BASKET_SPEED_PX = 3000       # 화면에서 1초에 이보다 빨리 움직였다면 잘못 찾은 것 → 예측에 안 씀
CAR_SLOW = False                 # 기본 끔: 팔 카메라가 보는 범위가 짧아, 차가 처음 보일 때 이미 정지 구역 바로 앞이라
                                 # slow 가 줄일 틈이 없음 (2026-11-11 실물 판단). 켜면 차가 처음 보일 때 slow 를 바로 한 번
                                 # (관문이 arm_slow_speed 까지 줄임). data/mission.json 의 car_slow: true 로 켠다
RATE_EVERY = 5.0                 # 이 초마다 '1초에 몇 장 보는 중' 을 찍는다
STOP_SETTLE = 1.0                # stop 뒤 차가 완전히 설 때까지 (초)
LOOK_FRAMES = 15                 # 차가 선 뒤 바구니 자리를 볼 때 몇 장의 가운데값 (이 자리를 기억해 두고 넣는다)
NEEDED = ["wait", "above_red", "red", "above_blue", "blue"]


# ── 차와 주고받기 (ROS2, mission/car_link.py) ─────────────────────────────
def report(link, result: str, color=None, tries=0, early=False):
    """result: 'done' → 차에 go, 'fail' · 'no_color' → 차에 fail (공 없이 출발)
    early: go 를 이미 먼저 보냈음 (place 의 놓기 확인) → 대답 확인 겸 한 번 더 (같은 신호라 관문은 그대로)"""
    say(f"REPORT {result}  (색 {color}, 시도 {tries}번)" + ("  (go 는 먼저 보냄 → 대답 확인)" if early else ""))
    if result == "done":
        link.go()
    else:
        link.fail()
    return result


def predict(prev, cur, lead):
    """바구니 가운데 두 번 (t, cx, cy) → lead 초 뒤 자리 (cx, cy). 못 하면(한 번뿐 · 너무 빠름 · 시간 같음) None"""
    if prev is None or cur is None or lead <= 0:
        return None
    dt = cur[0] - prev[0]
    if dt <= 0 or dt > 1.0:                                     # 1초 넘게 끊겼으면 예전 자리는 안 씀
        return None
    vx, vy = (cur[1] - prev[1]) / dt, (cur[2] - prev[2]) / dt
    if (vx * vx + vy * vy) ** 0.5 > MAX_BASKET_SPEED_PX:
        return None
    return cur[1] + vx * lead, cur[2] + vy * lead


def send_now(link, word) -> None:
    """신호를 기다리지 않고 바로 (대답 기다리기 · 3번 사이 쉬기 없이 두 번). 지켜보기를 멈추지 않게 — slow 용"""
    text = link.p["words"].get(word) if hasattr(link, "p") else word
    if text is None:
        return
    pub = getattr(link, "_publish", None)
    if pub is None:                                             # 시험용 가짜 연결 등
        getattr(link, word)()
        return
    pub(text)
    pub(text)


def watch_car(cap, link, show=None, timeout=None):
    """wait 자세에서 차를 지켜본다 → 바구니가 정지 구역에 들어오면 (또는 STOP_LEAD_SEC 초 뒤 들어올 자리면) **바로 stop**.
    car_slow 를 켜면 차가 처음 보일 때 slow 를 바로 한 번 (기다리지 않음 — 지켜보기를 안 멈춤). 기본은 끔.
    빠르게: 쉬지 않고 YOLO 가 끝나면 바로 다음 장, 창 그림은 DRAW_EVERY 초에 한 번만, stop 은 글자 찍기보다 먼저.
    stop 을 보냈으면 True, timeout 초가 지나면 False"""
    st = load_settings()
    lead = float(st.get("stop_lead_sec", STOP_LEAD_SEC))
    slow_on = bool(st.get("car_slow", CAR_SLOW))
    zone_n, n, seen_car, prev = 0, 0, False, None
    t_rate = t_draw = time.time()
    t_end = None if timeout is None else time.time() + timeout
    while t_end is None or time.time() < t_end:
        ok, frame = cap.read()                                  # 늘 최신 화면 (LatestFrame)
        if not ok:
            continue
        t_shot = time.time()                                    # 이 사진을 받은 때 (YOLO 전)
        f = basket.locate(frame)                                 # 바구니 (YOLO 가 차 · 공도 같이 찾아 둔다)
        zone = basket.get_zone(frame.shape)
        cur = (t_shot, f["cx"], f["cy"]) if f is not None else None
        ahead = predict(prev, cur, lead)
        prev = cur
        inside = f is not None and (basket.in_zone(zone, f["cx"], f["cy"])
                                    or (ahead is not None and basket.in_zone(zone, *ahead)))
        zone_n = zone_n + 1 if inside else 0
        n += 1
        if zone_n >= STOP_FRAMES:
            link.stop()                                         # 먼저 보내고 (한 장이라도 빨리)
            how = "" if basket.in_zone(zone, f["cx"], f["cy"]) else f" · {lead:g}초 뒤 ({ahead[0]:.0f}, {ahead[1]:.0f}) 예측"
            say(f"WATCH 바구니가 정지 구역 ({f['cx']:.0f}, {f['cy']:.0f}){how} → stop")
            return True
        if not seen_car and (f is not None or any(d.name == "car" for d in basket.last_detections())):
            seen_car = True
            if slow_on:
                send_now(link, "slow")
            say("WATCH 차가 보입니다" + (" → slow (바로)" if slow_on else "") + " · 정지 구역에 들어오면 바로 stop")
        now = time.time()
        if show and now - t_draw >= DRAW_EVERY:
            t_draw = now
            v = basket.draw_found(frame, f, "  watching")
            basket.draw_zone(v, zone, inside)
            show(v)
        if now - t_rate >= RATE_EVERY:                          # 카메라 · YOLO 가 1초에 몇 장 보는지 (빠를수록 덜 지나침)
            say(f"WATCH 1초에 {n / (now - t_rate):.1f}장 보는 중")
            n, t_rate = 0, now
    return False


# ── 색 읽기 ───────────────────────────────────────────────────────────────
def inner(box, shrink=0.15):
    """바구니 상자에서 테두리를 조금 깎은 안쪽 (공만 보게)"""
    x, y, w, h = box
    dx, dy = int(w * shrink), int(h * shrink)
    return (x + dx, y + dy, max(1, w - 2 * dx), max(1, h - 2 * dy))


def read_ball(cap, box, st, sticky=False, on_frame=None):
    """바구니 상자 안의 표시 → 집을 공 색 ('red' · 'blue'), 모르면 None
    기본: 공 → 색 그대로. sticky: 포스트잇 → 분홍이면 red, 파랑이면 blue"""
    roi = inner(box)
    if not sticky:
        color = read_color(cap, roi=roi, on_frame=on_frame)
        say(f"  바구니 안 공: {color}")
        return color
    seen = read_color(cap, roi=roi, on_frame=on_frame, ranges=sticky_ranges(st))
    color = STICKY_TO_BALL.get(seen)
    say(f"  포스트잇 {seen} → {color} 공")
    return color


# ── 동작 ──────────────────────────────────────────────────────────────────
def grab_raise_m(st, color) -> float:
    """색마다 공 잡는 높이를 얼마나 올릴지 (m). 설정 grab_raise_mm 이 있으면 그것, 없으면 GRAB_RAISE_MM"""
    mm = {**GRAB_RAISE_MM, **(st.get("grab_raise_mm") or {})}
    return float(mm.get(color, 0.0)) / 1000


def pick(bot, color, st) -> int:
    """공 집기. 성공하면 시도 횟수(1~3), 3번 다 실패하면 0"""
    for k in range(1, MAX_TRIES + 1):
        say(f"PICK {color} {k}/{MAX_TRIES}")
        ensure_locked(bot)                                      # 서보가 스스로 꺼졌으면 다시 켠다
        if k == 1:                                              # wait → 공 위: 위로 → 옆으로 → 아래로 (차에 안 닿게)
            basket.travel_to_pose(bot, f"above_{color}", FAST)
        else:                                                   # 다시 시도: 이미 공 바로 위 근처
            bot.go_pose(f"above_{color}", FAST)
        grip(bot, st["open"])
        basket.go_pose_raised(bot, color, grab_raise_m(st, color), SLOW)   # 가르친 높이 + grab_raise_mm
        pct = grip(bot, st["close"])
        if not st.get("check_grip"):                            # 기본: 판정 안 함 (말랑한 공은 꽉 쥐면 빈손처럼 닫힌다)
            say(f"  닫음 → 그리퍼 {pct}% (잡았다고 봄)")
            bot.go_pose(f"above_{color}", SLOW)
            return k
        held = is_holding(pct, st)
        say(f"  닫음 → 그리퍼 {pct}% ({'잡음' if held else '빈손'})")
        bot.go_pose(f"above_{color}", SLOW)
        if held:
            pct = bot.gripper_percent()                         # 들어 올리다 놓쳤는지 한 번 더
            if is_holding(pct, st):
                return k
            say(f"  들어 올리다 놓침 (그리퍼 {pct}%)")
        grip(bot, st["open"])
    return 0


def place(bot, st, samples, cap, show=None, before=None, color=None, on_released=None) -> bool:
    """공을 든 채: wait 에서 바구니를 다시 보고 → 그 자리에 맞는 떨어뜨리는 자세로 → 열기 → wait.
    before: 집기 전에 (차가 선 뒤) 본 바구니 자리. 공을 든 그리퍼가 카메라를 가려 지금 못 보면 이 자리로
    (차는 서 있으므로 그동안 바구니는 그대로다). 그것도 없거나 팔이 못 가면 False (공은 든 채 wait)
    color · on_released: 열기 전 · 후 그 색 넓이로 공이 떨어졌는지 보고, 떨어졌으면 팔이 위로 빠진 뒤 on_released() (차에 먼저 go)"""
    ensure_locked(bot)
    direct = before is not None and bool(st.get("direct_place", DIRECT_PLACE))
    if direct:
        # 바구니 자리는 이미 알고 있음 → wait 에 들르지 않고 공 받침대에서 바로 바구니로 (높이 유지 이동). 한 구간(약 7초)을 뺀다
        say("BACK 생략: 공 받침대에서 바로 바구니로")
    else:
        say("BACK 기본 자세로")
        basket.travel_to_pose(bot, "wait", FAST)                # 공 위 → wait: 위로 → 옆으로 → 아래로 (차에 안 닿게)
    if before is not None:
        # 차는 서 있어 바구니는 그대로 → 집기 전에 본 자리로 (다시 보지 않음).
        # 공을 든 뒤에 다시 보면 든 공이 카메라 앞을 가려 바구니 자리가 틀어진다 (2026-11-16 빨간 공 빗나감 — 아침 버전으로 되돌림)
        found = before
        say("  색을 읽을 때 본 바구니 자리로 (다시 보지 않음)")
    else:
        found = basket.see_basket(cap, show=show)               # LOOK: 지금 바구니 자리 (pick_test 등)
    if found is None:
        say("  바구니가 안 보입니다 → 넣지 않음")
        return False
    say(f"PLACE 바구니: 화면 ({found['cx']:.0f}, {found['cy']:.0f})")
    try:
        try:
            plan = basket.go_drop(bot, samples, (found["cx"], found["cy"]), FAST, need_path=direct)
        except Unreachable as e:
            if not direct:
                raise
            say(f"  받침대에서 바로 가는 길이 없음 ({e}) → wait 에 들렀다가 (예전처럼)")
            basket.travel_to_pose(bot, "wait", FAST)
            direct = False
            plan = basket.go_drop(bot, samples, (found["cx"], found["cy"]), FAST)
        plan["back_to"] = "wait" if direct else None            # 받침대에서 왔으면 돌아갈 때 받침대가 아니라 wait 로
        say(basket.describe_plan(plan))                         # 가르친 자세 그대로(snap)인지 · 계산인지
    except Unreachable as e:
        say(f"  팔이 못 갑니다: {e} → 넣지 않음")
        go_wait(bot, FAST)
        return False
    check = bool(color and on_released)
    area0 = held_area(cap, color) if check else 0.0             # 놓기 전: 든 공 (카메라 바로 앞 → 크다)
    grip(bot, st["open"])
    time.sleep(DROP_WAIT)                                       # 공이 떨어질 시간
    on_clear = None
    if check:
        area1 = held_area(cap, color)                           # 놓은 뒤: 든 공이 사라짐 (바구니 안 공은 멀어서 작다)
        ok = released(area0, area1, float(st.get("release_ratio", RELEASE_RATIO)))
        say(f"  놓기 확인: {color} 넓이 {area0:.0f} → {area1:.0f} px² ({area1 / max(area0, 1):.0%}) → "
            + ("공이 떨어짐 ✅ 위로 빠지면 차에 먼저 go" if ok else "확실하지 않음 → 예전처럼 wait 에 돌아온 뒤 go"))
        on_clear = on_released if ok else None
    basket.leave_drop(bot, plan, FAST, on_clear=on_clear)       # 위로 → 그 높이로 → wait (오는 길에 차를 안 치게)
    return True


def put_back(bot, color, st):
    """넣지 못한 공을 원래 자리에 내려놓는다 (오가는 길은 높이 유지 이동 — 차에 안 닿게)"""
    basket.travel_to_pose(bot, f"above_{color}", FAST)
    basket.go_pose_raised(bot, color, grab_raise_m(st, color), SLOW)   # 잡았던 높이 그대로 내려놓기
    grip(bot, st["open"])
    bot.go_pose(f"above_{color}", SLOW)
    basket.travel_to_pose(bot, "wait", FAST)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", help="팔 포트 (/dev/ttyACM0 · fake). 빼면 SOARM_PORT · 꽂힌 보드")
    ap.add_argument("--camera", help="카메라 번호 · /dev/videoN (기본: project/color.json)")
    ap.add_argument("--once", action="store_true", help="한 번만 하고 끝")
    ap.add_argument("--speed", type=float, metavar="배수",
                    help="팔 속도 배수 (예: 1.5 = 1.5배 빠르게). 동작 · 위치는 그대로, 속도만. "
                         "빼면 data/mission.json 의 speed_scale (없으면 1)")
    ap.add_argument("--look", action="store_true", help="바구니 · 색만 보고 말해 줌 (팔은 wait 에서 안 움직임)")
    ap.add_argument("--enter", action="store_true", help="카메라로 기다리지 않고 Enter 로 시작 (slow · stop 없이)")
    ap.add_argument("--no-car", action="store_true", help="차에 신호를 보내지 않음 (화면에만 찍음)")
    ap.add_argument("--sticky", action="store_true", help="차 바구니 표시가 포스트잇 (기본: 공)")
    ap.add_argument("--no-window", action="store_true", help="카메라 창 없이 (SSH)")
    ap.add_argument("--check-grip", action="store_true",
                    help="닫은 뒤 그리퍼 %% 로 잡았는지 보고, 못 잡았으면 다시 (3번까지). 기본은 한 번 닫으면 잡았다고 봄")
    args = ap.parse_args()

    import cv2

    from soarm.vision import draw_objects

    st = load_settings()
    set_speed(args.speed if args.speed else st.get("speed_scale", 1.0))
    if args.check_grip:
        st["check_grip"] = True
        if st["hold_min"] is None:
            sys.exit("집기 판정 기준이 없습니다. 먼저:  python3 mission/grip_test.py --motor")
    if not basket.ready():
        sys.exit("바구니를 찾을 수 없습니다: data/models/best.onnx (YOLO) 를 넣거나, python3 mission/basket.py learn")
    samples = basket.samples_or_exit()
    problems = basket.check_samples(samples)
    if problems and not args.look:
        sys.exit("떨어뜨리는 자리 예시: " + " / ".join(problems) + "\n  →  python3 mission/basket.py teach")
    try:
        cap = basket.open_camera(args.camera)
    except RuntimeError as e:
        sys.exit(str(e))
    basket.check_size(cap)
    window = not args.no_window

    def show(view):
        if window:
            show_win("mission", view)
            cv2.waitKey(1)
        if link is not None:
            link.view(view)                              # 차 web_ui 반반 화면에도 (창이 없어도 보냄)

    def show_blobs(frame, blobs):
        if window:
            draw_objects(frame, blobs)
            show(frame)

    link = None                                          # show() 가 쓰므로 먼저 이름만
    bot = Robot(args.port)
    missing = [n for n in NEEDED if n not in bot.poses()]
    if missing:
        sys.exit(f"아직 없는 자세: {missing}.  python3 mission/teach.py {' '.join(missing)}")
    set_waits(bot, st)                                   # 동작 사이 기다림 (data/mission.json, 없으면 예전 그대로)
    link = CarLink(use_ros=not (args.no_car or args.look))     # ROS2 가 없으면 스스로 '화면에만' 모드
    try:
        bot.torque(True)
        grip(bot, st["open"])
        go_wait(bot, FAST)                               # 켜면 기본 자세로
        grip_rule = f"그리퍼 {st['hold_min']}% 이상이면 잡음" if st.get("check_grip") else "한 번 닫으면 잡았다고 봄"
        say(f"준비 완료 ({grip_rule}, 떨어뜨리는 자리 예시 {len(samples)}개)")
        while True:
            if args.enter:
                input("\n바구니를 놓고 Enter > ")
            else:
                link.phase("watch")
                say(f"WATCH 차를 기다립니다 (정지 구역 {list(basket.get_zone())})")
                watch_car(cap, link, show=show)                 # 정지 구역에 들어오면 바로 stop
                time.sleep(STOP_SETTLE)                         # SETTLE: 차가 완전히 서게
            # 선 자리에서 바구니 보기 → 이 자리를 기억해 두었다가 공을 집은 뒤 그대로 넣는다 (place 의 before).
            # 한 번만 보므로 여러 장(15)의 가운데값으로 — YOLO 상자가 몇 장 흔들려도 자리가 튀지 않게
            found = basket.see_basket(cap, frames=LOOK_FRAMES, show=show)
            t_look = time.time() + float(st.get("look_retry_sec", LOOK_RETRY_SEC))
            while found is None and time.time() < t_look:       # 한 번 못 봤다고 바로 fail 하지 않고 더 본다 (공 넣기 전엔 출발 안 함)
                say("  바구니가 잘 안 보입니다 → 다시 봅니다")
                found = basket.see_basket(cap, show=show)
            if found is None:
                say("  바구니가 안 보입니다 → fail (차를 보냄)")
                if not args.enter:
                    report(link, "fail")
                    basket.wait_until_gone(cap, show=show)
                if args.once:
                    break
                continue
            say(f"  바구니: 화면 ({found['cx']:.0f}, {found['cy']:.0f})")
            link.phase("read")
            say("READ 바구니 안 색")                            # READ
            color = read_ball(cap, found["box"], st, args.sticky, show_blobs)
            if color is None:
                say("  색을 확실히 못 읽음 → 넣지 않음")
                report(link, "no_color")
            elif args.look:
                say(f"  → {color} 공 (above_{color}) 을 집으러 갈 것  [--look: 움직이지 않음]")
            else:
                link.phase("pick")
                sent_early = []                                 # early_go 가 불리면 [True]

                def early_go():
                    say("GO 공이 들어감 + 팔이 위로 빠짐 → 차에 go 먼저 (팔은 wait 로 돌아가는 중)")
                    send_now(link, "go")                        # 기다리지 않고 바로 (REPORT 에서 대답 확인 겸 한 번 더)
                    sent_early.append(True)

                tries = pick(bot, color, st)                    # PICK
                link.phase("place" if tries else "report")
                if not tries:
                    say(f"  {MAX_TRIES}번 모두 실패")
                    basket.travel_to_pose(bot, "wait", FAST)    # 공 위 → wait (차에 안 닿게)
                    report(link, "fail", color, MAX_TRIES)
                elif place(bot, st, samples, cap, show, before=found, color=color,
                           on_released=early_go if st.get("go_early", GO_EARLY) else None):   # BACK → LOOK → PLACE
                    report(link, "done", color, tries, early=bool(sent_early))   # REPORT → go
                else:
                    put_back(bot, color, st)
                    report(link, "fail", color, tries)
            if args.once:
                break
            if not args.enter:
                link.phase("leave")
                say("차가 떠나기를 기다립니다 (바구니가 화면에서 사라질 때까지)")
                if not basket.wait_until_gone(cap, show=show):
                    say("  60초가 지나도 바구니가 그대로 → 차에 결과를 한 번 더")
                    link.go() if link.sent and link.sent[-1] == link.p["words"]["go"] else link.fail()
    except KeyboardInterrupt:
        bot.stop()
        say("멈춤")
    except RobotError as e:                                     # 그리퍼가 안 움직임 · 토크 안 켜짐 등: 이유만 보여 주고 끝
        bot.stop()
        say(f"오류: {e}")
    finally:
        link.close()
        cap.release()
        if window:
            cv2.destroyAllWindows()
        release(bot)                                            # 3초 세고 토크 풀기
        bot.close()


if __name__ == "__main__":
    main()
