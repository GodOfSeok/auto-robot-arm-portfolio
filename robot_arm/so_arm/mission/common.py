"""배송 미션 공용: 자세 이름 · 그리퍼 설정 · 집기 성공 판정 · 차 바구니 색 읽기.

mission/ 의 스크립트들이 같이 쓴다. 설정은 data/mission.json (팔마다 다름, git 에 안 올림).
"""
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))                   # 설치(pip install -e) 안 해도 soarm 을 찾게

SETTINGS_FILE = ROOT / "data" / "mission.json"

# 티칭할 자세 (data/poses.json). 순서 = 티칭 순서
# 공 바구니는 고정: 빨강 = 한쪽(규정 그림은 왼쪽), 파랑 = 반대쪽. 팔은 가운데(차 바구니)를 본다
POSES = {
    "wait":         "대기 (가운데): 그리퍼 카메라가 차 바구니 자리를 위에서 내려다보는 자세",
    "above_red":    "빨강 공 바구니 (왼쪽) 위 5 cm (그리퍼 벌린 채)",
    "red":          "빨강 공 (왼쪽) 을 감싸는 높이 (그리퍼 벌린 채, 닫으면 공이 잡히는 자리)",
    "above_blue":   "파랑 공 바구니 (오른쪽) 위 5 cm",
    "blue":         "파랑 공 (오른쪽) 을 감싸는 높이",
}

DEFAULTS = {
    "open": 60,          # 그리퍼 열기 % (0 닫힘 ~ 100 열림)
    "close": 0,          # 닫기 명령 %. 공이 있으면 공에 막혀 그보다 덜 닫힌다
    "hold_min": None,    # 닫은 뒤 이 % 보다 열려 있으면 '공을 잡음'. grip_test.py 로 잰다
    "sticky": None,      # 포스트잇 색 범위 (HSV). sticky.py 로 카메라에서 배운다. None = 아래 기본값
}

# 차 바구니 포스트잇 색 → 집을 공
STICKY_TO_BALL = {"pink": "red", "blue": "blue"}

# 배우기 전 기본 포스트잇 범위 (OpenCV HSV: H 0~180, S · V 0~255). 분홍은 보라~빨강 끝, 0 근처까지 걸쳐 두 칸
DEFAULT_STICKY = {
    "pink": [[[140, 40, 90], [180, 255, 255]], [[0, 40, 90], [4, 255, 255]]],
    "blue": [[[95, 80, 50], [130, 255, 255]]],
}


def load_settings() -> dict:
    try:
        return {**DEFAULTS, **json.loads(SETTINGS_FILE.read_text(encoding="utf-8"))}
    except (FileNotFoundError, ValueError):
        return dict(DEFAULTS)


def save_settings(**fields) -> Path:
    """data/mission.json 에 fields 만 바꿔 저장. 임시 파일에 다 쓴 뒤 바꿔 끼운다 →
    쓰는 도중에 프로그램이 죽거나 Pi 가 멈춰도 파일이 반쯤 깨지지 않는다 (예전 내용 또는 새 내용 둘 중 하나)"""
    import os
    data = load_settings()
    data.update(fields)
    SETTINGS_FILE.parent.mkdir(parents=True, exist_ok=True)
    tmp = SETTINGS_FILE.with_name(SETTINGS_FILE.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(json.dumps(data, indent=2, ensure_ascii=False))
        f.flush()
        os.fsync(f.fileno())                                    # 디스크에 실제로 쓰일 때까지
    os.replace(tmp, SETTINGS_FILE)
    return SETTINGS_FILE


def sticky_ranges(settings) -> dict:
    """포스트잇 색 범위: 배운 값(data/mission.json 'sticky') 이 있으면 그것, 없는 색은 기본값"""
    return {**DEFAULT_STICKY, **(settings.get("sticky") or {})}


def learn_range(hsv_patch, h_margin=8, s_floor=30, v_floor=40) -> list:
    """카메라로 찍은 포스트잇 조각(HSV) → 그 색을 잡는 HSV 범위 [[lo, hi], ...]

    H(색상): 원형이라(179 다음이 0) 각도로 평균을 낸다. 평균 ± (95% 픽셀이 드는 폭 + 4, 최소 h_margin)
    S(진하기) · V(밝기): 아래쪽 5% 값에서 여유를 빼서 하한으로. 상한은 255 (더 진하고 밝은 건 같은 색)
    s_floor: S 하한의 최저값. 흰 바구니 · 회색 바닥(S 가 낮음)이 섞여 들어오지 않게
    범위가 0 또는 180 을 넘으면 두 칸으로 나눈다 (분홍 · 빨강이 그렇다)
    """
    import numpy as np
    px = np.asarray(hsv_patch, float).reshape(-1, 3)
    ang = px[:, 0] * np.pi / 90                                 # H 0~180 → 0~2π
    mean = (np.degrees(np.arctan2(np.sin(ang).mean(), np.cos(ang).mean())) / 2) % 180
    dev = (px[:, 0] - mean + 90) % 180 - 90                     # 평균에서 얼마나 떨어졌나 (-90~90)
    half = max(h_margin, float(np.percentile(np.abs(dev), 95)) + 4)
    s_lo = int(max(s_floor, np.percentile(px[:, 1], 5) - 25))
    v_lo = int(max(v_floor, np.percentile(px[:, 2], 5) - 40))
    lo, hi = int(round(mean - half)), int(round(mean + half))
    if lo < 0:
        return [[[0, s_lo, v_lo], [hi, 255, 255]], [[180 + lo, s_lo, v_lo], [180, 255, 255]]]
    if hi > 180:
        return [[[lo, s_lo, v_lo], [180, 255, 255]], [[0, s_lo, v_lo], [hi - 180, 255, 255]]]
    return [[[lo, s_lo, v_lo], [hi, 255, 255]]]


SHOW_WIDTH = 800               # 카메라 창에 보여 줄 폭 (원본 1280 → 800). VNC 로 보낼 그림이 작아진다
SHOW_FPS = 8                   # 창을 초당 몇 번까지 새로 그릴지. 30번 다 그리면 와이파이 VNC 가 멈춘다
_shown = {}


def show(win: str, img, width: int = SHOW_WIDTH, fps: float = SHOW_FPS, force: bool = False) -> bool:
    """카메라 창 그리기 — VNC 가 버티게 작게 · 드물게. 그렸으면 True (안 그린 때에도 cv2.waitKey 는 불러야 한다)

    원본 1280x720 을 초당 30번 VNC 로 보내면 와이파이가 못 따라가 화면이 멈춘 것처럼 보인다.
    → 폭 800 으로 줄이고 초당 8번까지만 새로 그린다 (계산은 원본 그대로, 보여 주기만 줄임)"""
    import cv2
    now = time.time()
    if not force and now - _shown.get(win, 0.0) < 1.0 / fps:
        return False
    _shown[win] = now
    h, w = img.shape[:2]
    if w > width:
        img = cv2.resize(img, (width, int(h * width / w)), interpolation=cv2.INTER_AREA)
    cv2.imshow(win, img)
    return True


_visible_once = set()


def window_closed(win: str) -> bool:
    """사용자가 창의 X 를 눌러 닫았나. 한 번이라도 보였던 창이 지금 안 보일 때만 True.
    (막 띄운 창은 몇 장 동안 '안 보임' 으로 나오는 환경이 있다 — 컨테이너 안 GTK 등. 그걸 닫은 것으로 보면 바로 꺼진다)"""
    import cv2
    try:
        visible = cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE)
    except cv2.error:
        visible = -1
    if visible >= 1:
        _visible_once.add(win)
        return False
    return win in _visible_once


def go_wait(bot, speed=None) -> None:
    """기본 자세(wait)로 바로 간다. 가기 전에 토크가 꺼져 있으면 다시 켜고 알려 준다"""
    from soarm.safety import ensure_locked
    ensure_locked(bot, [1, 2, 3, 4, 5])
    bot.go_pose("wait", speed)


LOG_DIR = ROOT / "logs"          # 화면에 찍는 글자를 날짜별 파일에도 (logs/arm_1116.log). 나중에 '왜 안 멈췄나' 보기


def say(msg: str) -> None:
    line = f"{time.strftime('%H:%M:%S')}  {msg}"
    print(line, flush=True)
    try:
        LOG_DIR.mkdir(exist_ok=True)
        with open(LOG_DIR / f"arm_{time.strftime('%m%d')}.log", "a", encoding="utf-8") as f:
            f.write(line + "\n")
    except OSError:
        pass                     # 기록을 못 남겨도 미션은 계속


def grip(bot, pct: float) -> float:
    """그리퍼를 pct 로 움직이고 멈춘 뒤 실제 % 를 돌려준다 (물체에 막히면 0.5초 멈춤으로 끝)

    10% 넘게 움직이라고 했는데 2% 도 안 움직였으면 RobotError. 그대로 두면 '안 닫힌 그리퍼' 를
    '공에 막혀 덜 닫힘' 으로 읽어 잡았다고 착각한다 (실측: 서보 각도 제한이 예전 범위라 73.7% 에 멈춤)
    """
    from soarm.robot import RobotError
    from soarm.safety import ensure_locked
    ensure_locked(bot, [6])                     # 그리퍼 서보가 스스로 토크를 껐으면 다시 켠다
    before = bot.gripper_percent()
    bot.gripper(pct, speed=300)
    bot.wait_until_settled(timeout=4)
    time.sleep(0.2)
    after = bot.gripper_percent()
    if before is not None and after is not None and abs(pct - before) >= 10 and abs(after - before) < 2:
        raise RobotError(f"그리퍼가 움직이지 않습니다 ({before}% → {pct}% 명령, 그대로 {after}%). "
                         "서보 각도 제한 확인:  python3 scripts/gripper_diag.py  → 고치기: python3 scripts/gripper_range.py --apply")
    return after


def is_holding(pct, settings) -> bool:
    """닫은 뒤 그리퍼 % 로 공을 잡았는지. 빈손이면 끝까지 닫히고, 공이 있으면 덜 닫힌다"""
    return pct is not None and settings["hold_min"] is not None and pct >= settings["hold_min"]


def read_color(cap, roi=None, min_area=300, stable=5, timeout=5.0, on_frame=None, ranges=None, with_pos=False):
    """카메라로 차 바구니 안 물건의 색. 같은 색이 stable 장 연속이면 확정, timeout 초 안에 못 정하면 None.

    ranges: 색 이름 → HSV 범위. 포스트잇이면 sticky_ranges(settings) → 'pink' · 'blue' 를 돌려준다.
            None 이면 공 색(soarm.color 의 red · blue)
    with_pos: True 면 (색, (cx, cy)) 를 돌려준다. (cx, cy) = 확정한 연속 사진들에서 그 물건 중심 픽셀의 가운데값
              → 차 바구니가 화면 어디에 있나 (mission/basket.py 가 cm 로 바꾼다). 못 정하면 (None, None)

    roi (x, y, w, h): 차 바구니가 보이는 영역 (project/color.json). None 이면 화면 전체
    가장 큰 빨강 · 파랑 덩어리의 색을 본다. 잘못 넣으면 -20점이라 확실할 때만 답한다
    """
    import numpy as np

    from soarm.vision import biggest, find_objects
    for _ in range(4):                          # 쌓여 있던 예전 사진 버리기
        cap.read()
    last, run, t_end = None, [], time.time() + timeout
    while time.time() < t_end:
        ok, frame = cap.read()
        if not ok:
            continue
        blobs = find_objects(frame, ranges=ranges, min_area=min_area, roi=roi)
        b = biggest(blobs)
        color = b.color if b else None
        if color != last:                       # 색이 바뀌면 연속 세기를 처음부터
            run = []
        last = color
        if b:
            run.append((b.cx, b.cy))
        if on_frame:
            on_frame(frame, blobs)
        if color and len(run) >= stable:
            pos = tuple(float(v) for v in np.median(run, axis=0))
            return (color, pos) if with_pos else color
    return (None, None) if with_pos else None
