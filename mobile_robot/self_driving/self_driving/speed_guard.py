#!/usr/bin/env python3
# encoding: utf-8
"""[우리 팀] 빠르게 달릴 때(0.3 · 0.4) 횡단보도 · 모서리에서만 속도를 낮추는 계산 (2026-11-16)

왜: 0.3 으로 달리니 횡단보도를 넘어서 서고, 모서리에서 더 크게 돎.
  - 횡단보도: YOLO 사진이 늦게 오고(약 0.5초) 바퀴가 바로 안 서서, 밀리는 거리가 속도에 비례해 커짐
  - 모서리: 0.3 그대로 모서리에 들어가서 0.2 로 줄어드는 동안 크게 돌고, 빠져나오며 노란선 핸들로 크게 흔들림
어떻게: 직선은 빠르게 그대로, 횡단보도 바로 앞 · 모서리 앞뒤만 '잘 맞춰 둔 속도'로 낮춤
  → 정지 위치 · 회전 반지름이 예전에 맞춘 속도(0.25 · 0.2)일 때와 같아짐
ROS 와 상관없는 순수 계산이라 노트북에서 시험할 수 있음 (test/test_speed_guard.py).
"""


def cross_speed_cap(remaining, slow_dist, slow_speed):
    """횡단보도 정지 자리까지 남은 거리(m)가 slow_dist 안이면 최대 속도 slow_speed. 아니면 None(제한 없음)
    remaining 이 None 이면 정지 계획이 아직 없음 → 제한 없음. slow_dist <= 0 이면 기능 끔"""
    if remaining is None or slow_dist <= 0:
        return None
    if remaining < slow_dist:
        return slow_speed
    return None


class RecentSpeed:
    """[우리 팀] 최근 window 초 동안 실제로 보낸 앞 속도의 최대값 (일찍 정지 brake_lead 계산용, 2026-11-16)
    왜: 예전엔 max(마지막 속도, 설정 속도 speed) 로 계산 → 0.6 주행에서 처음부터 0.25 로 다가간 ① 횡단보도도
      14cm 일찍 서서 떨어짐, 0.6 그대로 다가간 ③ 은 모자라 넘음. 사진이 늦게 오는 동안(약 0.4초) 실제로
      달린 속도만큼만 보정하도록 최근 속도를 기억"""

    def __init__(self, window=0.8):
        self.window = window
        self.hist = []   # [(시각, 속도)]

    def reset(self):
        self.hist = []

    def add(self, now, speed):
        self.hist.append((now, max(0.0, speed)))
        cut = now - max(self.window, 0.0)
        while self.hist and self.hist[0][0] < cut:
            self.hist.pop(0)

    def max(self, now):
        """최근 window 초 안의 최고 속도. 기록이 없으면 0"""
        cut = now - max(self.window, 0.0)
        return max((v for t, v in self.hist if t >= cut), default=0.0)


def brake_lead(speed, ref_speed, lead_sec):
    """맞춰 둔 속도(ref_speed)보다 빠르게 달리고 있으면, 빠른 만큼 미리 서기 시작할 거리(m)
    예) 0.4 로 달리는 중, 기준 0.25, 0.4초 → (0.4 - 0.25) × 0.4 = 6cm 일찍 정지 명령"""
    return max(0.0, speed - ref_speed) * max(0.0, lead_sec)


class CornerSlow:
    """모서리 앞(먼 띠가 꺾이는 걸 미리 봄) · 모서리 뒤(노란선 다시 맞추는 동안) 속도를 corner_speed 로 낮춤"""

    def __init__(self, far_threshold=170, exit_sec=0.6):
        self.far_threshold = far_threshold   # 먼 띠 노란선 x 가 이보다 크면 "앞에 모서리" (0 = 끔)
        self.exit_sec = exit_sec             # 모서리 꺾기가 끝난 뒤 이 초 동안 천천히 (0 = 끔)
        self.turning = False
        self.exit_until = 0.0

    def reset(self):
        self.turning = False
        self.exit_until = 0.0

    def update(self, now, turning, far_x):
        """매 주행 프레임. turning=지금 모서리 꺾기 중인지, far_x=먼 띠 노란선 x(-1 = 없음)
        → '앞' (모서리 앞 감속) / '뒤' (모서리 뒤 감속) / None (제한 없음)"""
        if self.turning and not turning and self.exit_sec > 0:
            self.exit_until = now + self.exit_sec     # 방금 꺾기가 끝남
        self.turning = turning
        if turning:
            return None   # 꺾는 동안은 원래대로 corner_speed
        if now < self.exit_until:
            return '뒤'
        if self.far_threshold > 0 and far_x is not None and far_x > self.far_threshold:
            return '앞'
        return None


class Smoother:
    """[우리 팀] 노란선 따라갈 때 속도 · 핸들을 부드럽게 (2026-11-16 웹 0.4 주행: '말 타듯 출렁임',
    '직진하다 자세 고치기' — 모서리를 빠져나오며 -1.2 → +0.3 으로 한 번에 반대로 꺾음, 직선 핸들 좌우 뒤집힘 12번)
    - 속도: 올릴 때 accel, 내릴 때 decel (m/s²) 만큼만 바꿈. **정지(0)는 바로** → 정지 위치는 그대로
    - 핸들: 노란선 PID 일 때만 매 화면 목표의 steer_alpha 만큼만 따라감. 모서리 꺾기(PID 아님)는 그대로,
      모서리가 끝나면 0 에서 다시 시작 → 반대로 확 꺾지 않음
    값이 0 이면 그 기능 끔(예전처럼)."""

    def __init__(self, accel=0.8, decel=1.0, steer_alpha=0.5):
        self.accel, self.decel, self.steer_alpha = accel, decel, steer_alpha
        self.v, self.z, self.t = 0.0, 0.0, None

    def reset(self):
        """바퀴를 세웠을 때 (정지 · 노란선 놓침 · 다른 동작)"""
        self.v, self.z, self.t = 0.0, 0.0, None

    def speed(self, target, now, brake=False):
        """brake=True: 내릴 때 decel 을 안 기다리고 바로 target 으로 (모서리 들어갈 때 · 2026-11-16 0.6 주행:
        0.6 → 0.3 으로 천천히 줄이는 동안 0.5 로 -1.2 꺾어 반지름 44cm 로 크게 돌고 노란선 놓침)"""
        dt = 0.0 if self.t is None else max(0.0, min(0.2, now - self.t))
        self.t = now
        if target <= 0.001:
            self.v = 0.0
            return 0.0
        if brake and target < self.v:
            self.v = target
            return self.v
        if target > self.v:
            self.v = target if self.accel <= 0 else min(target, self.v + self.accel * dt)
        else:
            self.v = target if self.decel <= 0 else max(target, self.v - self.decel * dt)
        return self.v

    def steer(self, target, pid_active):
        if not pid_active or self.steer_alpha <= 0 or self.steer_alpha >= 1:
            self.z = 0.0 if not pid_active else target   # 모서리 꺾기 뒤엔 0 에서 다시 시작
            return target
        self.z += self.steer_alpha * (target - self.z)
        return self.z


class SmoothCorner:
    """[우리 팀] 모서리를 '켜짐/꺼짐' 대신 핸들 돌리듯 연속으로 (2026-11-16, corner_mode:=smooth)
    예전(step): 노란선 x 가 threshold(170) 를 넘은 화면이 5장 연속이면 최대(-0.45 × 배수)로 꺾고, 아니면 0.
      → 0.4 에서 5장 연속이 자주 끊겨 -1.2 / +0.27 로 오락가락(02:54 첫 모서리 노란선 놓침), '띡띡' 각도 주며 도는 느낌
    새(smooth):
      - 노란선이 threshold 를 넘으면 바로 모서리 시작(연속 장 수 안 기다림)
      - 많이 넘을수록 많이 꺾음: threshold 에서 min_ratio, threshold + full_px 에서 최대
      - 노란선이 setpoint + exit_px 안으로 돌아올 때까지 이어서 돎 (중간에 한 장 안 넘어도 안 끊김)
      - 모서리 도중 노란선이 잠깐 안 보이면 lost_sec 동안 하던 대로 계속 돎
      - 회전 세기는 ramp_sec 동안에 걸쳐 올리고 내림 (0 ↔ 최대 한 번에 안 바뀜)
    update() → 이번 화면 회전 명령(음수 = 오른쪽), 모서리가 아니면 None (노란선 PID 로)"""

    def __init__(self, max_rate, threshold=170.0, setpoint=130.0, full_px=60.0, min_ratio=0.5,
                 exit_px=20.0, lost_sec=0.6, ramp_sec=0.2, confirm=1):
        self.max_rate, self.threshold, self.setpoint = abs(max_rate), threshold, setpoint
        # 노란선이 threshold 를 넘은 화면이 이만큼 연속이어야 시작 (03:32: 횡단보도 흰 줄로 한 장 튀어 가짜 모서리)
        self.confirm = max(1, int(confirm))
        self.full_px, self.min_ratio, self.exit_px = max(1.0, full_px), min_ratio, exit_px
        self.lost_sec, self.ramp_sec = lost_sec, ramp_sec
        self.reset()

    def reset(self):
        self.active, self.z, self.t, self.lost_since, self.target = False, 0.0, None, None, 0.0
        self.over = 0   # threshold 를 넘은 화면 연속 수

    def _ramp(self, target, now):
        dt = 0.0 if self.t is None else max(0.0, min(0.2, now - self.t))
        self.t = now
        if self.ramp_sec <= 0:
            self.z = target
        else:
            step = self.max_rate / self.ramp_sec * dt
            self.z += max(-step, min(step, target - self.z))
        return self.z

    def update(self, lane_x, now, eligible=True):
        if not eligible:                                   # ④ 접근 · ⑤ 진입 직후 등은 모서리 꺾기 안 함
            self.reset()
            self.t = now
            return None
        if lane_x is None or lane_x < 0:                   # 노란선 안 보임
            if not self.active:
                self.t = now
                return None
            if self.lost_since is None:
                self.lost_since = now
            if now - self.lost_since > self.lost_sec:
                self.reset()
                return None
            return self._ramp(self.target, now)            # 모서리 도중 잠깐 놓침 → 하던 대로
        self.lost_since = None
        self.over = self.over + 1 if lane_x > self.threshold else 0
        if not self.active and self.over >= self.confirm:
            self.active = True
        if self.active and lane_x < self.setpoint + self.exit_px:
            self.active = False                            # 노란선이 가운데로 돌아옴 → 모서리 끝
        if not self.active:
            if abs(self.z) > 1e-3:                          # 꺾던 걸 부드럽게 풀면서 넘겨줌
                return self._ramp(0.0, now)
            self.t = now                                   # 시각은 계속 기록 (다음 모서리 첫 화면도 바로 꺾기 시작)
            return None
        ratio = self.min_ratio + (1 - self.min_ratio) * max(0.0, min(1.0, (lane_x - self.threshold) / self.full_px))
        self.target = -self.max_rate * ratio
        return self._ramp(self.target, now)


class StartStraight:
    """[우리 팀] 출발해서 첫 횡단보도에 설 때까지 출발 방향으로 곧게 (2026-11-16 사용자: 처음 출발할 때도
    첫 횡단보도까지 와리가리 심함 → 그냥 바로 가서 딱 서야지)
    03:32 기록: 출발 직후 방향이 +9° → -10° → +6° 로 흔들림. 횡단보도 흰 줄이 노란선을 가려 노란선 위치가 튐.
    출발 순간 방향(yaw)을 기억하고 그 방향 오차만 고침(노란선 안 봄). 첫 정지 · max_dist(m) 지나면 끝 → 노란선 PID"""

    def __init__(self, enabled=True, max_dist=1.5, gain=1.5, limit=0.3):
        self.enabled, self.max_dist, self.gain, self.limit = enabled, max_dist, gain, limit
        self.reset()

    def reset(self):
        self.heading, self.origin, self.done = None, None, not self.enabled

    def finish(self):
        self.done = True

    def step(self, pose):
        """pose = (x, y, yaw rad, ...) → 회전 명령, 끝났거나 위치를 모르면 None"""
        if self.done or pose is None:
            return None
        import math
        if self.heading is None:
            self.heading, self.origin = pose[2], (pose[0], pose[1])
        if math.hypot(pose[0] - self.origin[0], pose[1] - self.origin[1]) >= self.max_dist:
            self.done = True
            return None
        err = (self.heading - pose[2] + math.pi) % (2 * math.pi) - math.pi
        return max(-self.limit, min(self.limit, self.gain * err))


class LostSearch:
    """[우리 팀] 모서리에서 노란선을 놓치면 서서 기다리지 말고 제자리에서 돌며 다시 찾기 (2026-11-16)
    04:55 (0.4): 모서리를 116° 돌아(26° 지나침) 노란선 놓침 → 12초 정지
    04:53 (0.5): 모서리를 약 70° 돌다 노란선 놓침 → 7초 정지
    - 마지막으로 본 노란선이 setpoint 보다 오른쪽이면 오른쪽(덜 돎), 왼쪽이면 왼쪽(지나침)으로 먼저 찾음
    - first_sec 동안 못 찾으면 반대쪽으로 2 × first_sec (처음 자리를 지나 반대편까지), 그래도 없으면 포기(정지)
    - step() → 회전 명령(+ 왼쪽), 포기했거나 쓸 때가 아니면 None"""

    def __init__(self, enabled=True, rate=0.6, first_sec=1.5, setpoint=130.0):
        self.enabled, self.rate, self.first_sec, self.setpoint = enabled, abs(rate), first_sec, setpoint
        self.last_x, self.start, self.dir = None, None, 0

    def seen(self, lane_x):
        """노란선을 봤을 때 (찾기 끝)"""
        self.last_x, self.start = lane_x, None

    def reset(self):
        self.last_x, self.start, self.dir = None, None, 0

    def step(self, now):
        if not self.enabled or self.last_x is None:
            return None
        if self.start is None:
            self.start = now
            self.dir = -1 if self.last_x > self.setpoint else 1    # 오른쪽에 있었으면 오른쪽(음수)으로
        t = now - self.start
        if t < self.first_sec:
            return self.dir * self.rate
        if t < self.first_sec * 3:
            return -self.dir * self.rate
        return None


class StraightHold:
    """[우리 팀] 직선에서는 자이로 방향으로 곧게, 노란선은 옆 위치만 살짝 (2026-11-16 사용자: "제발 쭉 가게")
    07:49 기록: 모서리를 15° 더 돌고 끝남 → 노란선 핸들(PID)이 최대로 되돌림 → 반대로 넘어감 → 가짜 모서리 꺾기 반복,
      한 직선에서 앞머리가 18° 오감. ⑤ 처럼 자이로로 방향을 붙잡은 구간은 ±1° 로 곧음.
    코스 직선은 출발 방향에서 90° 씩(07:49: -54.7 · -143 · 128 · 38°, 오차 ±4°) →
      목표 방향 = 출발 방향 + 가장 가까운 90° 배수. 지금 방향이 그 목표에서 window 도 안일 때만(직선) 씀.
    z = gain × 방향 오차 + (노란선 옆 위치 보정, lane_limit 까지) → 노란선이 튀어도 앞머리는 안 흔들림"""

    def __init__(self, enabled=True, gain=1.5, limit=0.3, window_deg=20.0, lane_gain=0.0015, lane_limit=0.1,
                 max_lane_px=40.0):
        import math
        self.enabled, self.gain, self.limit = enabled, gain, limit
        # 노란선이 setpoint 에서 이만큼(px) 넘게 벗어나면 방향 고정을 쉬고 노란선 PID 로 (0 = 언제나 방향 고정)
        #   출발 방향이 실제 직선과 2~3° 어긋나면 방향 고정만으로는 노란선이 40px 넘게 밀려 가짜 모서리가 생길 수 있음
        #   (11-16 코드 점검). 그만큼 밀리면 노란선을 먼저 따라감
        self.max_lane_px = max_lane_px
        self.window = math.radians(window_deg)
        self.lane_gain, self.lane_limit = lane_gain, lane_limit
        self.base = None

    def reset(self):
        self.base = None

    def set_base(self, yaw):
        if self.base is None:
            self.base = yaw

    def step(self, yaw, lane_x, setpoint):
        """yaw(rad) · 노란선 x(px) → 회전 명령(+ 왼쪽). 쓸 때가 아니면(꺼짐 · 출발 방향 모름 · 직선 아님) None"""
        import math
        if not self.enabled or self.base is None or yaw is None:
            return None
        quarter = math.pi / 2
        rel = math.remainder(yaw - self.base, 2 * math.pi)
        target = self.base + round(rel / quarter) * quarter
        err = math.remainder(target - yaw, 2 * math.pi)
        if abs(err) > self.window:
            return None
        lane = 0.0
        if lane_x is not None and lane_x >= 0:
            if self.max_lane_px > 0 and abs(lane_x - setpoint) > self.max_lane_px:
                return None
            lane = max(-self.lane_limit, min(self.lane_limit, self.lane_gain * (setpoint - lane_x)))
        return max(-self.limit, min(self.limit, self.gain * err + lane))


def parse_stop_list(text):
    """[우리 팀] '0.35_0.30__0.35' → [0.35, 0.30, None, 0.35] (빈 칸 · 숫자 아님 · 0 = None = 기본값). 빈 글 → []
    구분은 밑줄(_). 웹 추가 설정 칸은 쉼표를 '설정 나누기'로 써서 0.35,0.30 이 둘로 쪼개짐(11-16 실행 안 됨) → _ 로.
    쉼표 · / · ; 도 받음(launch 에 직접 쓸 때)"""
    import re
    out = []
    for part in re.split(r'[_,/;]', str(text or '').replace(' ', '')):
        try:
            v = float(part)
            out.append(v if v > 0 else None)
        except ValueError:
            out.append(None)
    return [] if all(v is None for v in out) else out


def stop_dist_for(nth, default, table):
    """[우리 팀] nth 번째(1부터) 횡단보도 정지 거리. 표에 값이 있으면 그것, 없으면 default (2026-11-16)
    사용자: ② 만 따로 거리 정하기 — ② 는 모서리 바로 뒤라 늘 다르게 섬. ④ 는 cross_right_stop_dist 따로"""
    if 1 <= nth <= len(table) and table[nth - 1] is not None:
        return table[nth - 1]
    return default

class CornerGoal:
    """[우리 팀] 모서리에 들어가면 노란선을 잠깐 놓쳐도 다음 직선 방향(90°)까지 멈추지 않고 계속 돌기 (2026-11-16)
    08:26 사용자: 커브에서 '꺾었다 멈췄다 반복'. 기록: 모서리 도중 노란선이 화면 밖으로 나가 '놓침' →
      멈칫(3번째 코너 속도 0.14) → 다시 보이면 꺾고 반복.
    - 언제 돌기 시작할지는 지금처럼 노란선(SmoothCorner 확정)으로 정함
    - 목표 = 모서리 시작 방향의 직선(출발 방향 + 90° 배수) 에서 오른쪽으로 90°
    - turning(yaw) = 목표까지 done_deg 넘게 남았으면 True → 노란선이 안 보여도 계속 돎
    - 끝: 목표 done_deg 안 · timeout 초 지남 · 노란선이 보이는데 모서리가 끝났고 거의 안 돌았음(가짜 모서리)"""

    def __init__(self, enabled=True, done_deg=8.0, timeout=3.0, abandon_deg=60.0):
        self.enabled, self.done_deg, self.timeout, self.abandon_deg = enabled, done_deg, timeout, abandon_deg
        self.reset()

    def reset(self):
        self.goal, self.t = None, 0.0

    def remaining(self, yaw):
        """목표까지 더 돌아야 할 각도(°, + = 아직 오른쪽으로 더). 목표 없으면 None"""
        import math
        if self.goal is None or yaw is None:
            return None
        return math.degrees(math.remainder(yaw - self.goal, 2 * math.pi))

    def update(self, now, active, yaw, base, lane_seen):
        """매 화면. active = 모서리 확정(SmoothCorner) 중, base = 출발 방향(StraightHold.base, 없으면 None)"""
        import math
        if not self.enabled or yaw is None:
            self.reset()
            return
        if self.goal is None and active:
            quarter = math.pi / 2
            ref = yaw if base is None else base
            cur = ref + round(math.remainder(yaw - ref, 2 * math.pi) / quarter) * quarter
            self.goal, self.t = cur - quarter, now
        if self.goal is None:
            return
        rem = self.remaining(yaw)
        if rem < self.done_deg or now - self.t > self.timeout:
            self.reset()
        elif lane_seen and not active and rem > self.abandon_deg:
            self.reset()

    def turning(self, yaw):
        rem = self.remaining(yaw)
        return rem is not None and rem > self.done_deg
