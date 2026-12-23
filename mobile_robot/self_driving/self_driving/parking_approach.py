"""⑤ 가운데 길 주행과 주차. ROS 없이 검사 가능.

[우리 팀] 2026-11-11 밤 정리: ⑤ 는 노란 경계를 따라가지 않고 ⑤ 방향으로 곧게 간다 (공식 맵에서 ⑤ 는 곧은 길).
  - ParkingApproach : ④ → ⑤ 우회전 시작 방향 -90° 를 ⑤ 방향으로 고정하고 바퀴 기록(odom)으로 직진 + 거리 · 시간 · 이탈 한도
  - SignDepthGoal   : P 표지판까지 깊이 카메라 거리(m)로 주차 자리를 정함 (2026-11-16, 기본)
  - CrossParkGoal   : P 를 본 뒤 도로 끝 횡단보도(P 칸 너머)의 실제 거리(m)로 주차 자리를 정함 (예비)
  - TimedSideParking: 오른쪽으로 정해진 속도 × 시간만큼 옆걸음
  예전 방식(노란 경계 따라가기 road_boundary.py · P 삼각측량 · 픽셀 기준)은 지웠다. 필요하면 git 기록에서 볼 수 있다.
"""
import math


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


class ParkingApproach:
    """⑤ 진입 순간의 도로 방향으로 곧게 가며 주차 자리(CrossParkGoal)를 기다린다."""

    def __init__(self, max_path=3.0, min_speed=0.08, max_speed=0.25):
        if not math.isfinite(max_path) or max_path <= 0:
            raise ValueError('⑤ 주행 거리 한도는 0보다 큰 유한한 수여야 합니다.')
        self.max_path = max_path
        # [우리 팀] 이보다 느리면 모터가 못 돌려 차가 서 있는데 odom 만 늘어난다 (2026-11-11 06:56 주행)
        self.min_speed = max(min_speed, 0.0)
        # [우리 팀] ⑤ 직진 최고 속도 (2026-11-16): 예전엔 코드에 0.25 고정 → 0.6 주행에서 ⑤ + 주차가 11초로 가장 큼.
        #   launch 인자 park_straight_speed 로 바꿈. 평소 주행 속도(speed)보다 빠르지는 않음
        self.max_speed = max(max_speed, self.min_speed)
        self.reset()

    def reset(self):
        self.origin = self.heading = self.last_pose = None
        self.started = None
        self.path = 0.0
        self.failed = None
        self.control_mode = 'search'

    def start(self, pose, heading, now):
        self.reset()
        self.origin = pose[:2]
        self.last_pose = pose[:2]
        self.heading, self.started = heading, now

    def coordinates(self, point):
        """⑤ 시작점 기준 (도로 방향 거리, 왼쪽 거리) [m]"""
        dx, dy = point[0] - self.origin[0], point[1] - self.origin[1]
        c, s = math.cos(self.heading), math.sin(self.heading)
        return dx * c + dy * s, -dx * s + dy * c

    def fail(self, reason):
        self.failed = reason
        self.control_mode = 'failed'
        return 0.0, 0.0, '⑤ ' + reason + ' → 정지'

    def step(self, pose, now, requested_speed=0.25):
        """(앞 속도, 회전, 행동 글) 을 돌려준다. 주차 시작은 CrossParkGoal 이 따로 판단한다."""
        if self.failed:
            return self.fail(self.failed)
        if self.origin is None or pose is None or not all(math.isfinite(v) for v in pose):
            return self.fail('위치 정보 없음')
        if now - pose[3] > 0.75 or pose[3] > now + 0.1:
            return self.fail('위치 정보 오래됨')
        self.path += math.dist(pose[:2], self.last_pose)
        self.last_pose = pose[:2]
        _, lateral = self.coordinates(pose)
        error = wrap(self.heading - pose[2])
        if abs(error) > math.radians(25) or abs(lateral) > 0.18:
            return self.fail('도로 방향 또는 옆쪽 이탈')
        if self.path >= self.max_path or now - self.started > 35:
            return self.fail('P 접근 거리 또는 시간 초과')
        # ⑤ 방향 오차와 ⑤ 시작선에서 옆으로 밀린 만큼만 되돌린다 (노란선은 안 봄)
        self.control_mode = 'heading'
        steer = max(-0.18, min(0.18, 1.5 * error - 1.2 * lateral))
        speed = max(min(requested_speed, self.max_speed), self.min_speed)
        return speed, steer, '⑤ 도로 방향으로 직진하며 도로 끝 횡단보도 찾는 중'


def depth_box_distance(depth, box, img_size, fx=576.5, cx=332.6, min_valid=0.5):
    """깊이 화면(16비트 mm, 컬러와 위치 맞춤)에서 YOLO 상자 안 거리 → (앞 m, 오른쪽 m, 재진 비율).
    상자 가운데 절반만 써서 배경이 섞이는 것을 줄이고, 0(측정 실패)은 뺀 가운데 값을 쓴다.
    재진 비율이 min_valid 보다 낮으면 앞 · 옆은 None. depth 는 2차원 배열(numpy)."""
    import numpy as np
    h, w = depth.shape
    iw, ih = img_size
    sx, sy = w / float(iw or w), h / float(ih or h)
    x1, y1, x2, y2 = box
    x1, x2 = sorted((int(x1 * sx), int(x2 * sx)))
    y1, y2 = sorted((int(y1 * sy), int(y2 * sy)))
    mx, my = (x2 - x1) // 4, (y2 - y1) // 4
    x1, x2 = max(0, x1 + mx), min(w, x2 - mx)
    y1, y2 = max(0, y1 + my), min(h, y2 - my)
    if x2 <= x1 or y2 <= y1:
        return None, None, 0.0
    part = depth[y1:y2, x1:x2]
    valid = part[part > 0]
    ratio = valid.size / float(part.size)
    if ratio < min_valid:
        return None, None, ratio
    z = float(np.median(valid)) / 1000.0
    return z, ((x1 + x2) / 2.0 - cx) * z / fx, ratio


class SignDepthGoal:
    """⑤ 주차 자리를 P 표지판까지 깊이 거리로 정한다 (2026-11-16).
    11-16 09:58 · 10:16 주행 기록: P 가 1.6 m → 0.6 m 동안 깊이가 94~100% 재졌고,
    거리 변화가 바퀴 기록(odom) 이동량과 1~5 cm 안으로 맞음. 컬러 · 깊이 위치도 맞음(추가 학습 필요 없음).
    09:58 성공 주차는 카메라가 P 판 약 25 cm 앞일 때 옆걸음 시작 → stop_dist 0.25.
    forward 는 카메라 ~ P 판 앞 거리, progress 는 사진 찍은 순간 차 가운데의 ⑤ 진행 거리.
    P 판 위치 s = progress + forward, 주차 시작 = s - stop_dist (카메라 앞 거리 차이는 서로 지워짐).
    P 가 화면 밖으로 빠진 뒤에는 마지막으로 믿은 위치와 odom 으로 남은 거리를 간다."""

    def __init__(self, stop_dist=0.25, see_min=0.3, see_max=1.8, agree=0.10, confirm=2):
        self.stop_dist = stop_dist
        self.see_min, self.see_max = see_min, see_max
        self.agree = agree
        self.confirm = max(1, int(confirm))
        self.reset()

    def reset(self):
        self.last = None
        self.count = 0
        self.sign_s = None
        self.right = None     # 믿은 측정의 P 판 옆 거리(m, + = 오른쪽) → 옆걸음 거리 맞추기에 씀
        self.note = ''

    @property
    def goal(self):
        return None if self.sign_s is None else self.sign_s - self.stop_dist

    def side_distance(self, base, ref_right, gain=1.0, low=0.35, high=0.65):
        """옆걸음 거리 = base + gain × (P 옆 − ref_right). P 판이 더 오른쪽에 보이면(차가 왼쪽) 더 옆으로.
        11-16 주행 두 번으로 맞춤 (사용자가 본 '알맞은' 옆걸음):
          10:34  P 옆 0.38 m → 0.50 m  (0.45 에서 '5 cm 더')
          11:58  P 옆 0.29 m → 0.46 m  (0.41 에서 '5 cm 더')
        → base 0.50 @ ref 0.38, gain 0.45 (1.0 이면 11:58 이 0.41 로 너무 덜 들어감)"""
        if self.right is None:
            return None
        return max(low, min(high, base + gain * (self.right - ref_right)))

    def seen(self, forward, progress, valid=1.0, right=None):
        """P 깊이 측정 하나. 믿을 만해서 위치를 정했거나 갱신했으면 True"""
        if forward is None or progress is None or not math.isfinite(forward):
            self.note = f'P 깊이 안 재짐 (재진 {valid * 100:.0f}%)'
            return False
        if not self.see_min <= forward <= self.see_max:
            self.note = f'P 깊이 {forward:.2f}m 범위 밖'
            return False
        s = progress + forward
        self.count = self.count + 1 if self.last is not None and abs(s - self.last) <= self.agree else 1
        self.last = s
        if self.count >= self.confirm:
            self.sign_s = s
            if right is not None and math.isfinite(right):
                self.right = right
            self.note = f'P 깊이 {forward:.2f}m → P 판 {s:.2f}m, 주차 시작 {self.goal:.2f}m'
            return True
        self.note = f'P 깊이 {forward:.2f}m 확인 {self.count}/{self.confirm}'
        return False

    def remaining(self, progress):
        return None if self.goal is None or progress is None else self.goal - progress


class CrossParkGoal:
    """⑤ 주차 자리를 P 칸 너머 횡단보도의 실제 거리(m)로 정한다. 사람이 값을 맞추지 않아도 되게
    공식 맵(Hiwonder 3.26 × 2.98 m, 차선 40 cm, 주차 칸 45 × 35 cm)과 docs/course_layout.json 으로 계산한 값:
      - P 칸 가운데 → 그 너머 횡단보도 앞쪽 끝: 약 40 cm (지도 70 칸 × 0.54~0.62 cm)
      - 카메라는 차 가운데보다 약 10 cm 앞 (추정) → 주차 시작 때 카메라 ~ 횡단보도 = stop_dist 0.30 m
      - ⑤ 시작 → 그 횡단보도: 약 2.4~2.8 m (카메라 기준). ⑤ 옆 갈림길 횡단보도는 1.7 m 안쪽
        → min_cross 보다 가까운 횡단보도는 무시 (17:02 주행: 1.4 m 앞 옆 횡단보도로 바로 주차)
    거리 d 는 카메라 ~ 횡단보도 앞쪽 끝, progress 는 사진 찍은 순간 차 가운데의 ⑤ 진행 거리.
    차 가운데가 goal = progress + d - stop_dist 에 오면 주차 시작 (카메라 앞 거리 차이는 서로 지워짐)."""

    def __init__(self, stop_dist=0.30, see_max=1.0, min_cross=1.9, agree=0.12, confirm=2):
        self.stop_dist = stop_dist
        self.see_max = see_max
        self.min_cross = min_cross
        self.agree = agree
        self.confirm = max(1, int(confirm))
        self.reset()

    def reset(self):
        self.last = None      # 바로 앞 측정의 횡단보도 위치 (⑤ 시작 기준, m)
        self.count = 0
        self.cross_s = None   # 믿는 횡단보도 위치
        self.note = ''

    @property
    def goal(self):
        return None if self.cross_s is None else self.cross_s - self.stop_dist

    def seen(self, distance, progress):
        """횡단보도 측정 하나. 믿을 만해서 위치를 정했거나 갱신했으면 True"""
        if distance is None or progress is None or not math.isfinite(distance) or distance > self.see_max:
            self.note = '멀어서 안 씀'
            return False
        s = progress + distance
        if s < self.min_cross:
            self.note = f'⑤ 옆 갈림길 횡단보도로 봄 ({s:.2f}m < {self.min_cross:.2f}m)'
            return False
        self.count = self.count + 1 if self.last is not None and abs(s - self.last) <= self.agree else 1
        self.last = s
        if self.count >= self.confirm:
            self.cross_s = s   # 가까이서 잰 최신 값이 더 정확 → 계속 갱신
            self.note = f'주차 기준 횡단보도 {s:.2f}m → 주차 시작 {self.goal:.2f}m'
            return True
        self.note = f'횡단보도 {s:.2f}m 확인 {self.count}/{self.confirm}'
        return False

    def remaining(self, progress):
        return None if self.goal is None or progress is None else self.goal - progress


class TimedSideParking:
    """MentorPi 원본 옆걸음: 오른쪽으로 speed(m/s) 를 duration(초) 동안. 바퀴 위치는 안 봄."""
    def __init__(self, speed=0.2, duration=0.38 / 0.2):
        self.speed = abs(speed)
        self.duration = max(0.0, duration)
        self.started = None
        self.done = False
        self.failed = False

    def start(self, pose, now):
        self.started = now
        self.failed = self.done = False

    def cancel(self):
        self.failed = True

    def step(self, pose, now):
        if self.failed or self.done:
            return 0.0
        if self.started is None:
            self.failed = True
            return 0.0
        if now - self.started >= self.duration:
            self.done = True
            return 0.0
        return -self.speed
