# 🦾 run.py 에 차 통신 붙이기 — 팔 카메라가 보고 자동으로 stop / go (제안, 시험 전)

> ⚠️ **제안, 시험 전** — 노트북 가짜 시험만 통과했고 실물로 시험하지 않았습니다.
> `mission/run.py` 를 고치는 일이라, **공 위치로 넣기 작업을 하시는 팀원(로봇팔 담당)께 부탁**드리는 안내입니다.
> 아래 코드는 그대로 붙여도 되고, 공 위치 작업에 맞춰 바꾸셔도 됩니다.

## 한 줄 요약

지금 `run.py` 는 차에게 결과를 **화면에 글자로만** 알립니다 (`report()` — "나중에 ROS2 로 보냄").
이미 만들어 둔 **연결 담당 `CarLink`** 를 `run.py` 에 붙이면, 팔 카메라가 차를 보고 **자동으로** `slow` → `stop` → (공 넣기) → `go` / `fail` 을 보냅니다.

## 지금 되는 것 / 이 제안으로 되는 것

```
        🦾 팔 Pi                                      🚗 차 Pi
 카메라 → run.py ──(이 제안)──▶ car_link.py ──/arm/command──▶ 관문(arm_gate) ──▶ 바퀴
                                     ◀──────/car/state─────────
```

| 부분 | 상태 | 어디 |
| --- | --- | --- |
| 신호 보내기 `CarLink` (`slow()` · `stop()` · `go()` · `fail()`) | ✅ 만듦 | `mission/car_link.py` (브랜치 `arm/car-link`) |
| 차 쪽 관문 (신호대로 멈춤 · 감속 · 출발) | ✅ 만듦 | `common/arm_gate` (브랜치 `common/arm-gate`) |
| **카메라가 보고 자동으로 부르기** | ❌ **이 제안** | `mission/run.py` + 새 파일 `mission/car_zone.py` |

> 이 제안은 `car_link.py`(PR #11, 브랜치 `arm/car-link`)가 필요합니다. **#11 이 먼저 합쳐진 뒤** 작업하시면 됩니다. 차 쪽 관문은 PR #12.

## 바뀌는 흐름

```
지금:   WAIT 바구니가 5장 연속 보이면 → READ → PICK → PLACE → REPORT(글자만) → 차가 떠나길 기다림

제안:   WAIT 바구니(공)가 접근 구역에 오면 → slow
             정지 구역에 2장 연속 들어오면 → stop → 1초 기다림(완전히 멈춤) → 바구니 자리 다시 봄
        → READ → PICK → PLACE → wait 자세(위) → REPORT: 성공이면 go, 아니면 fail → 차가 떠나길 기다림
```

wait 카메라 화면 (차가 왼쪽에서 온다고 할 때):

```
   차 진행 방향 ──────────────────────────▶
   ┌───────────────────┬──────────────┐
   │  접근 구역 → slow   │ 정지 구역 → stop │      ← mission/car_zone.py set 으로 마우스로 정함
   └───────────────────┴──────────────┘         (data/mission.json 의 car_zones, Git 에 안 올라감)
```

## 할 일 (팀원께 부탁)

| 순서 | 할 일 | 크기 |
| --- | --- | --- |
| 1 | 새 파일 `mission/car_zone.py` 추가 (아래 코드 그대로) | 새 파일 |
| 2 | `mission/run.py` 수정 (아래 차이 그대로, 8군데) | +40줄 정도 |
| 3 | 새 시험 `tests/test_car_zone.py` 추가 (9개) | 새 파일 |
| 4 | 팔 Pi 에서 `python3 mission/car_zone.py set` 으로 접근 · 정지 구역 정하기 | 실물 |
| 5 | 실물 시험 (아래 "시험 순서") | 실물 |

**공 위치로 넣기 작업과 겹치는 곳**: `run.py` 의 WAIT 부분. 공 위치 작업으로 `basket.locate` 가 바뀌어도, 이 제안은 `locate(frame)` 이 `cx` · `cy` 를 돌려주기만 하면 그대로 동작합니다.

## 정한 것과 이유

- **팔이 위(wait)에 있을 때만 `go`**: `report()` 는 원래 팔이 wait 로 돌아온 뒤 불립니다 (성공 · 실패 · 색 못 읽음 모두). 팔이 바구니 위에 내려와 있는 채로 차가 출발하면 부딪히므로 순서를 그대로 둡니다
- **정지 구역 2장 연속**: 1장이면 순간 오인식에 멈추고, 많으면 늦게 멈춰 차가 지나칩니다. 실물에서는 코드 대신 `data/mission.json` 의 `car_zones.stop_frames` 로 조정 (아래 "정지 위치 맞추기")
- **`slow` 는 한 번만**, 접근 구역은 없어도 됨 (`set` 에서 c 로 건너뛰기)
- **멈춘 뒤 1초 기다리고 바구니 자리를 다시 봄**: 차가 미끄러진 만큼의 실제 자리로 넣기 위해
- **차를 세운 채 끝나면 `fail`**: Ctrl+C · 팔 오류로 끝나도 `finally` 에서 팔을 wait 로 올리고 `fail` → 차가 60초 기다리지 않음
- **바구니를 다시 못 보면 `fail`**: 차를 세웠는데 바구니를 놓치면 공을 안 넣고 보냄
- **`--look` · `--enter` 는 차를 세우지 않음** (시험용 모드라 `go` 를 안 보내므로)
- **`--no-car`**: 차 없이 시험할 때. 신호를 화면에만 찍음 (ROS2 가 없는 컴퓨터는 자동으로 이렇게 됨)

## 코드

<details>
<summary><b>1. 새 파일 <code>mission/car_zone.py</code></b></summary>

```python
"""차 다가오기 → slow / stop. wait 카메라에서 바구니(안의 공) 위치가 어느 구역에 있나로 정한다.

    python3 mission/car_zone.py set      구역 정하기: wait 화면에서 마우스로 '접근 구역' → '정지 구역' 을 차례로 감싸기

구역은 data/mission.json 의 car_zones (팔 · 카메라마다 다름, Git 에 안 올림). [x, y, 너비, 높이] 픽셀
    "car_zones": {"slow": [x, y, w, h], "stop": [x, y, w, h], "stop_frames": 2}
    stop_frames 는 없어도 됨 (기본 STOP_FRAMES). 실물 시험에서 정지 위치를 맞출 때 코드 대신 이 값을 바꾼다

정지 위치 맞추기 (카메라 30장/초 기준, 1장 ≈ 0.033초)
    - 차가 정지 구역을 지나쳐 멈춤 → 정지 구역을 차가 오는 쪽으로 당기거나(set 다시), stop_frames 를 1로
    - 차가 엉뚱한 때 멈춤(오인식)  → stop_frames 를 3 으로
    - 차 속도 v(m/s) × stop_frames × 0.033초 ≈ 판단하는 동안 더 가는 거리 (0.1 m/s, 2장 → 약 7 mm)
      여기에 신호 · 관문 · 바퀴가 멈추는 시간만큼 더 간다 → 실물로 재서 구역을 당긴다
"""
from __future__ import annotations

import time

STOP_FRAMES = 2       # 정지 구역에 이 장수 연속 → stop (적을수록 빨리 멈춤, 많을수록 오인식에 강함)


def in_box(pt, box) -> bool:
    if pt is None or box is None:
        return False
    x, y, w, h = box
    return x <= pt[0] <= x + w and y <= pt[1] <= y + h


class CarApproach:
    """한 장마다 바구니 위치를 넣으면 slow / stop 을 한 번씩만 보낸다"""

    def __init__(self, link, zones: dict, stop_frames: int | None = None):
        self.link = link
        self.slow_box = zones.get("slow")
        self.stop_box = zones["stop"]
        # 우선순위: 직접 넣은 값 → 설정(car_zones.stop_frames) → 기본 STOP_FRAMES
        self.stop_frames = int(stop_frames or zones.get("stop_frames") or STOP_FRAMES)
        self.slowed = False
        self.in_stop = 0

    def update(self, pos) -> bool:
        """pos = 바구니(공) 중심 (cx, cy) 또는 None. 차를 세웠으면 True"""
        if not self.slowed and in_box(pos, self.slow_box):
            self.link.slow()
            self.slowed = True
        self.in_stop = self.in_stop + 1 if in_box(pos, self.stop_box) else 0
        if self.in_stop >= self.stop_frames:
            self.link.stop()
            return True
        return False


def wait_for_car(cap, link, zones, locate, show=None, timeout=None):
    """WAIT 대신: 바구니가 정지 구역에 들어올 때까지 보고 slow → stop 을 보낸다.
    locate(frame) → dict(cx, cy, ...) 또는 None  (basket.locate). 세웠으면 True, timeout 이면 False"""
    car = CarApproach(link, zones)
    t_end = None if timeout is None else time.time() + timeout
    while t_end is None or time.time() < t_end:
        ok, frame = cap.read()
        if not ok:
            continue
        f = locate(frame)
        if show:
            show(frame, f)
        if car.update((f["cx"], f["cy"]) if f else None):
            return True
    return False


def _set_zones():
    import cv2

    import basket
    from common import save_settings, say
    cap = basket.open_camera()
    for _ in range(5):
        ok, frame = cap.read()
    cap.release()
    zones = {}
    for name, text in (("slow", "접근 구역 (여기 들어오면 slow)"), ("stop", "정지 구역 (여기 들어오면 stop)")):
        say(f"{text}: 마우스로 감싸고 Enter (건너뛰기: c)")
        x, y, w, h = cv2.selectROI(name, frame, showCrosshair=False)
        cv2.destroyWindow(name)
        if w and h:
            zones[name] = [int(x), int(y), int(w), int(h)]
    zones["stop_frames"] = STOP_FRAMES
    if "stop" not in zones:
        raise SystemExit("정지 구역은 꼭 정해야 합니다")
    say(f"저장: {save_settings(car_zones=zones)}  {zones}")


if __name__ == "__main__":
    import sys
    if sys.argv[1:2] == ["set"]:
        _set_zones()
    else:
        print(__doc__)
```
</details>

<details>
<summary><b>2. <code>mission/run.py</code> 수정 (차이, <code>-</code> 지우고 <code>+</code> 추가)</b></summary>

```diff
@@ -25,4 +25,6 @@ import time
 
 import basket
+from car_link import CarLink
+from car_zone import wait_for_car
 from common import STICKY_TO_BALL, grip, is_holding, load_settings, read_color, say, sticky_ranges
 
@@ -37,7 +39,16 @@ NEEDED = ["wait", "above_red", "red", "above_blue", "blue"]
 
 # ── 차와 주고받기 (나중에 ROS2 로 바꿀 곳) ─────────────────────────────────
+LINK = None                      # main() 에서 CarLink 를 넣는다
+
+
 def report(result: str, color=None, tries=0):
-    """result: 'done' · 'fail' · 'no_color'"""
-    say(f"REPORT → 차: {result}  (색 {color}, 시도 {tries}번)  [나중에 ROS2 로 보냄]")
+    """result: 'done' · 'fail' · 'no_color'. 팔이 wait(위)에 있을 때 부른다 → 차 출발해도 안 부딪힘"""
+    say(f"REPORT → 차: {result}  (색 {color}, 시도 {tries}번)")
+    if LINK is None:
+        return
+    if result == "done":
+        LINK.go()
+    else:
+        LINK.fail()
 
 
@@ -131,4 +142,5 @@ def main():
     ap.add_argument("--sticky", action="store_true", help="차 바구니 표시가 포스트잇 (기본: 공)")
     ap.add_argument("--no-window", action="store_true", help="카메라 창 없이 (SSH)")
+    ap.add_argument("--no-car", action="store_true", help="차와 통신 안 함 (신호를 화면에만 찍음)")
     ap.add_argument("--check-grip", action="store_true",
                     help="닫은 뒤 그리퍼 % 로 잡았는지 보고, 못 잡았으면 다시 (3번까지). 기본은 한 번 닫으면 잡았다고 봄")
@@ -150,4 +162,10 @@ def main():
     if problems and not args.look:
         sys.exit("떨어뜨리는 자리 예시: " + " / ".join(problems) + "\n  →  python3 mission/basket.py teach")
+    global LINK
+    zones = st.get("car_zones")
+    if not args.enter and not args.look and not zones:
+        sys.exit("차 정지 구역이 없습니다. 먼저:  python3 mission/car_zone.py set")
+    LINK = CarLink(use_ros=not args.no_car)
+    held = False                                                # stop 을 보냈고 아직 go / fail 전
     try:
         cap = basket.open_camera(args.camera)
@@ -182,8 +200,18 @@ def main():
                 found = basket.see_basket(cap, show=show)
             else:
-                say("WAIT 바구니(차)를 기다립니다")
-                found = basket.wait_for_basket(cap, show=show)
+                say("WAIT 차를 기다립니다 (접근 구역 → slow, 정지 구역 → stop)")
+                if zones and not args.look:                     # --look 은 차를 세우지 않음 (go 를 안 보내니까)
+                    wait_for_car(cap, LINK, zones, basket.locate,
+                                 show=lambda fr, f: show(basket.draw_found(fr, f)))
+                    held = True
+                    time.sleep(1.0)                             # 차가 완전히 멈출 때까지
+                    found = basket.see_basket(cap, show=show)
+                else:                                           # --look: 예전처럼 바구니만 기다림
+                    found = basket.wait_for_basket(cap, show=show)
             if found is None:
                 say("  바구니가 안 보입니다")
+                if held:
+                    report("fail")
+                    held = False
                 if args.once:
                     break
@@ -208,4 +236,5 @@ def main():
                     put_back(bot, color, st)
                     report("fail", color, tries)
+            held = False                                        # report 로 go / fail 을 보냄
             if args.once:
                 break
@@ -220,4 +249,12 @@ def main():
         say(f"오류: {e}")
     finally:
+        if held:
+            say("미션 중 멈춤 → 차에 fail (차가 60초 기다리지 않게)")
+            try:
+                bot.go_pose("wait", FAST)
+            except Exception:
+                pass
+            LINK.fail()
+        LINK.close()
         cap.release()
         if window:
```
</details>

<details>
<summary><b>3. 새 시험 <code>tests/test_car_zone.py</code></b></summary>

```python
"""mission/car_zone.py · run.py 통신 연결 시험 (실물 · ROS2 없이)"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "mission"))
import car_link  # noqa: E402
import car_zone  # noqa: E402

ZONES = {"slow": [0, 100, 200, 100], "stop": [200, 100, 100, 100]}   # 왼쪽 → 오른쪽으로 차가 옴


class Rec:
    def __init__(self):
        self.sent = []

    def slow(self):
        self.sent.append("slow")

    def stop(self):
        self.sent.append("stop")


def test_slow_once_then_stop():
    link = Rec()
    car = car_zone.CarApproach(link, ZONES, stop_frames=2)
    path = [None, (50, 150), (120, 150), (190, 150), (230, 150)]
    assert [car.update(p) for p in path] == [False] * 5          # 정지 구역 1장 → 아직
    assert car.update((240, 150)) is True                        # 2장 연속 → stop
    assert link.sent == ["slow", "stop"]


def test_one_flicker_frame_does_not_stop():
    link = Rec()
    car = car_zone.CarApproach(link, ZONES, stop_frames=2)
    car.update((230, 150))
    car.update(None)                                             # 한 장 놓침 → 다시 셈
    assert car.update((230, 150)) is False
    assert link.sent == []


def test_without_slow_zone():
    link = Rec()
    car = car_zone.CarApproach(link, {"stop": ZONES["stop"]}, stop_frames=1)
    assert car.update((250, 150)) is True
    assert link.sent == ["stop"]


def test_stop_frames_from_settings():
    """실물에서 맞출 때: 코드 대신 data/mission.json 의 car_zones.stop_frames 로 바꾼다"""
    link = Rec()
    car = car_zone.CarApproach(link, {**ZONES, "stop_frames": 3})
    assert [car.update((230, 150)) for _ in range(3)] == [False, False, True]


def test_default_stop_frames():
    car = car_zone.CarApproach(Rec(), ZONES)
    assert car.stop_frames == car_zone.STOP_FRAMES == 2


def test_wait_for_car_with_fake_camera():
    frames = iter([(10, 150), (100, 150), (220, 150), (240, 150)])

    class Cap:
        def read(self):
            return True, next(frames)

    link = Rec()
    assert car_zone.wait_for_car(Cap(), link, ZONES, lambda fr: {"cx": fr[0], "cy": fr[1]}) is True
    assert link.sent == ["slow", "stop"]


@pytest.mark.parametrize("result,word", [("done", "go"), ("fail", "fail"), ("no_color", "fail")])
def test_report_sends_go_or_fail(monkeypatch, result, word):
    pytest.importorskip("cv2")
    import run
    monkeypatch.setattr(car_link.time, "sleep", lambda s: None)
    cfg = car_link.load_config()
    cfg.update({"interval": 0.0, "ack_timeout": 0.0})
    monkeypatch.setattr(run, "LINK", car_link.CarLink(cfg, use_ros=False))
    run.report(result, "red", 1)
    assert run.LINK.sent == [word] * 3
```
</details>

## 확인한 것 (노트북, 가짜 시험)

`arm/car-link` 브랜치 복사본에 위 코드를 넣고 돌림:

- `python -m pytest -q` → **139개 모두 통과** (기존 130 + 새 9: slow 한 번 · 2장 연속 stop · 한 장 놓치면 다시 셈 · 접근 구역 없이 · 설정의 stop_frames · 기본 2장 · 가짜 카메라로 기다리기 · report → go / fail)
- `run.py` 문법 확인
- **못 한 것**: 실제 카메라 · 팔 · ROS2 로 `run.py` 전체 돌리기

## 정지 위치 맞추기 (실물 시험 때)

카메라는 1초에 약 30장 → 1장 ≈ 0.033초. **정지 구역에 2장 연속**이면 판단하는 데 약 0.07초가 걸리고,
차가 0.1 m/s 로 오면 그동안 **약 7 mm** 더 갑니다. 여기에 신호 · 관문 · 바퀴가 멈추는 시간만큼 더 미끄러집니다.

| 증상 | 고치는 법 (코드 안 고침) |
| --- | --- |
| 차가 정지 구역을 **지나쳐** 멈춤 | `python3 mission/car_zone.py set` 으로 정지 구역을 **차가 오는 쪽으로 당기기**, 또는 `data/mission.json` 의 `car_zones.stop_frames` 를 `1` 로 |
| 차가 **엉뚱한 때** 멈춤 (오인식) | `stop_frames` 를 `3` 으로 |
| 멈춘 위치가 매번 다름 | 접근 구역(`slow`)을 넓혀 더 일찍 천천히 오게 |

→ 실물 시험 6번(10번 반복)에서 **"stop 신호 뒤 더 간 거리"** 를 재서 정지 구역을 그만큼 당깁니다.

## 시험 순서 (실물)

| 순서 | 어디 | 할 일 | 확인 |
| --- | --- | --- | --- |
| 1 | 팔 Pi | `python3 mission/car_zone.py set` | 접근 · 정지 구역 저장 |
| 2 | 팔 Pi (터미널 2개) | `python3 scripts/fake_car.py` + `python3 mission/run.py --once` → 바구니를 손으로 밀어 구역에 넣기 | fake_car 에 slow → stop → go 순서 |
| 3 | 팔 Pi | 같은 시험에서 공을 일부러 못 넣게 (바구니 치우기) | `fail` 이 감 |
| 4 | 팔 Pi | 미션 중 Ctrl+C | `fail` 이 감, 팔이 wait 로 |
| 5 | 팔 Pi + 차 Pi | 차 Pi 에서 `ros2 launch arm_gate self_driving_with_arm.launch.py`, 팔 Pi 에서 `python3 mission/run.py` | 차가 정지 구역에 멈추고, 공을 넣으면 출발 |
| 6 | 둘 다 | 5를 10번 | 정지 위치 · 성공 횟수 기록 (계획 B 로 바꿀지 판단: 10번 중 8번) |
