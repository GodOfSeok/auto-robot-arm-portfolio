"""④ 횡단보도에서 ⑤번 길로 진입하는 순서를 관리한다.

[우리 팀] 2026-11-11 곡선 우회전으로 바꿈
  원래: 정지 → 그 방향 그대로 직진(노란선 안 봄) → 제자리 90° 회전 → 직진하며 노란선 찾기
        → ④ 에 비스듬히 서면 그 각도를 들고 들어가 엉뚱한 곳으로 감 (최근 3번 중 2번 '진입 실패')
  지금: 정지 → 노란선 따라 전진(LANE) → 앞으로 가며 곡선 회전
        → target_turn(90°) 에서 끝, 그 전에 min_turn 이상 돌고 ⑤ 노란선이 제자리에 보이면 거기서 끝 → 평소 주행
        → target_turn 을 끄면(0) max_turn 까지 돌고 직진하며 노란선 찾기(acquire)
  turn_speed=0 이면 제자리 회전 (예전과 같은 회전)

  얼마나 가서 도나 (2026-11-11 3차)
    ④ 정지선(상자 아래끝 y 280)은 카메라에서 횡단보도 앞쪽 끝까지 약 77cm (cross_distance.py 의 거리 공식)
    → 예전 25cm · 10cm 는 횡단보도에 닿기도 전에 돎. 사용자: "횡단보도 지나고 우회전"
    → 멈출 때 횡단보도 끝(먼 쪽)까지 실제 거리를 재서 start(그 거리 + 여유) 로 넣어 준다 (self_driving.py)
      못 재면 approach_distance(기본 거리)만큼. 어느 쪽이든 max_distance 를 넘지 않음
"""

import math

LANE = 'lane'   # step() 이 이것을 돌려주면: 평소처럼 노란선을 따라가라 (모서리 꺾기는 빼고)


class RightEntry:
    def __init__(self, approach_distance, turn_speed=0.0, turn_rate=0.45, min_turn_deg=80.0, max_turn_deg=110.0,
                 target_turn_deg=90.0, max_distance=0.0):
        self.approach_distance = approach_distance    # 거리를 못 쟀을 때 정지 뒤 노란선 따라 갈 거리 (m)
        self.max_distance = max(0.0, max_distance)    # 잰 거리가 아무리 커도 이 이상은 안 감 (0 = 제한 없음)
        self.turn_speed = max(0.0, turn_speed)        # 회전하는 동안 앞으로 가는 속도 (m/s). 0 = 제자리
        self.turn_rate = abs(turn_rate)               # 회전 세기 (rad/s). 반지름 = turn_speed / turn_rate
        self.min_turn = math.radians(min_turn_deg)    # 이만큼은 돌아야 노란선으로 끝낼 수 있음
        self.max_turn = math.radians(max_turn_deg)    # 이만큼 돌아도 선이 없으면 회전 멈춤
        # [우리 팀] 2026-11-11: 선이 보일 때까지 돌다가 101~121° 까지 넘어감 → 목표(90°)에 닿으면 선이 없어도 끝내고
        #   평소 노란선 주행에 넘긴다 (target_turn <= 0 이면 예전처럼 max_turn 까지 돌고 직진하며 찾기)
        self.target_turn = math.radians(target_turn_deg) if target_turn_deg > 0 else 0.0
        self.turned = 0.0                             # 로그용: 지금까지 돈 각도 (rad)
        self.moved = 0.0                              # 로그용: 정지 자리에서 온 거리 (m)
        self.target = None                            # 이번 진입에서 갈 거리 (m). None = approach_distance
        self.target_why = '기본 거리'                  # 로그용: target 을 어떻게 정했나
        self.state = 'ready'
        self.origin = None
        self.turn_yaw = 0.0
        self.deadline = 0.0
        self.lane_frames = 0

    def clone(self):
        """같은 설정의 새 RightEntry (주행을 다시 시작할 때)"""
        return RightEntry(self.approach_distance, self.turn_speed, self.turn_rate,
                          math.degrees(self.min_turn), math.degrees(self.max_turn),
                          math.degrees(self.target_turn), self.max_distance)

    def start(self, target=None, why='기본 거리'):
        """④ 에서 멈출 때 부른다. target = 정지 자리에서 노란선 따라 갈 거리 (m, None 이면 기본 거리)"""
        self.state = 'pending'
        self.target = target
        self.target_why = why if target is not None else f'기본 거리 ({why})'

    def goal(self):
        """정지 자리에서 실제로 갈 거리 (m)"""
        g = self.target if self.target is not None else self.approach_distance
        return min(g, self.max_distance) if self.max_distance > 0 else g

    def step(self, now, pose, lane_aligned):
        """(앞 속도, 회전 속도) 또는 LANE(노란선 따라가기)을 반환한다. None 이면 일반 차선 주행으로 넘긴다."""
        if self.state in ('ready', 'done'):
            return None
        if self.state == 'failed' or pose is None or now - pose[3] > 0.75:
            self.state = 'failed'
            return 0.0, 0.0

        x, y, yaw, _ = pose
        if self.state == 'pending':
            self.origin = x, y, yaw
            self.deadline = now + 25.0                   # 1m 넘게 갈 수 있어 15 → 25초
            self.state = 'approach'
            self.lane_frames = 0
            self.moved = 0.0
        if now >= self.deadline:
            self.state = 'failed'
            return 0.0, 0.0

        if self.state == 'approach':
            ox, oy, _ = self.origin
            self.moved = math.hypot(x - ox, y - oy)
            if self.moved < self.goal():
                return LANE                                  # 노란선 따라 횡단보도를 건너 교차로 안까지
            self.state = 'turn'
            self.turn_yaw = yaw
            self.lane_frames = 0

        if self.state == 'turn':
            turned = abs(math.remainder(yaw - self.turn_yaw, 2 * math.pi))
            self.turned = turned
            self.lane_frames = self.lane_frames + 1 if lane_aligned else 0
            if turned >= self.min_turn and self.lane_frames >= 2:
                self.state = 'done'                          # ⑤ 노란선을 잡음 → 평소 주행
                return None
            if self.target_turn and turned >= self.target_turn:
                self.state = 'done'                          # 90° 다 돎 → 선이 아직 없어도 평소 주행이 잡게
                return None
            if turned < self.max_turn:
                return self.turn_speed, -self.turn_rate      # 앞으로 가며 오른쪽으로 (0 이면 제자리)
            self.state = 'acquire'                           # 다 돌았는데 선이 없음 → 예전처럼 직진하며 찾기
            self.origin = x, y, yaw
            self.lane_frames = 0

        self.lane_frames = self.lane_frames + 1 if lane_aligned else 0
        if self.lane_frames >= 3:
            self.state = 'done'
            return None
        ox, oy, _ = self.origin
        if math.hypot(x - ox, y - oy) >= 0.25:
            self.state = 'failed'
            return 0.0, 0.0
        return 0.1, 0.0


def scaled_turn(turn_speed, turn_rate, speed, ref_speed=0.4, max_rate=1.2):
    """[우리 팀] 주행 속도가 ref_speed 보다 빠르면 ④ 회전도 그만큼 빠르게, 반지름(turn_speed / turn_rate)은 그대로.
    (2026-11-16 0.6 주행: 사용자 "지금 속도에 맞춰서 전처럼 돌게") ref_speed 이하 · ref_speed 0 · 제자리 회전은 그대로.
    회전 세기는 max_rate 까지 (모서리 꺾기와 같은 한도) → 반환 (앞 속도, 회전 세기)"""
    if ref_speed <= 0 or turn_speed <= 0 or turn_rate <= 0 or speed <= ref_speed:
        return turn_speed, turn_rate
    k = min(speed / ref_speed, max_rate / turn_rate)
    k = max(1.0, k)
    return turn_speed * k, turn_rate * k


def entry_distance(d_near, d_far, moved_since_photo, after, depth_min=0.10, depth_max=0.35, depth_default=0.20):
    """④ 에서 멈춘 자리부터 우회전을 시작할 거리 (m).
    d_near / d_far: 사진 찍은 순간 카메라 → 횡단보도 앞쪽 끝 / 먼 쪽 끝 거리 (cross_distance 공식, 못 재면 None)
    moved_since_photo: 사진 찍은 뒤 멈출 때까지 더 간 거리
    after: 카메라가 횡단보도 끝을 지난 뒤 더 갈 거리
    반환: (거리 또는 None, 설명)"""
    if d_near is None:
        return None, '횡단보도 거리를 못 잼'
    if d_far is not None and d_far > d_near:
        depth = min(depth_max, max(depth_min, d_far - d_near))
        how = f'폭 {depth * 100:.0f}cm'
    else:
        depth = depth_default
        how = f'폭 못 잼 → {depth * 100:.0f}cm 로 봄'
    near_now = max(0.0, d_near - moved_since_photo)
    dist = near_now + depth + after
    return dist, f'횡단보도 앞 {near_now * 100:.0f}cm + {how} + 여유 {after * 100:.0f}cm'
