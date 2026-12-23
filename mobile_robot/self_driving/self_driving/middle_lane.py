"""⑤에서 가까운 선을 추적하고, 선 사이 빈 구간만 거리 제한으로 연결한다."""
import math


class MiddleLane:
    def __init__(self, gap_max=0.35, speed=0.08, window=55.0):
        self.gap_max = gap_max
        self.speed = speed
        self.window = window
        self.reset()

    def reset(self):
        self.x = None
        self.heading = None
        self.route_heading = None
        self.last_pose = None
        self.gap_distance = 0.0
        self.confirm = 0
        self.gap_since = None
        self.pending_x = None
        self.failed = False

    def step(self, candidates, pose, now, route_heading, setpoint, speed):
        if self.failed or pose is None or now - pose[3] > 0.75:
            self.failed = True
            return 0.0, 0.0, '⑤ 위치 정보 없음 또는 선 연결 한도 초과 → 정지'
        if self.route_heading is None:
            self.route_heading = route_heading
            self.heading = route_heading
        # 빈 구간에서는 실제 이동 거리의 합을 센다. 원을 돌아도 한도를 회피할 수 없다.
        moved = (math.hypot(pose[0] - self.last_pose[0], pose[1] - self.last_pose[1])
                 if self.last_pose else 0.0)
        self.last_pose = pose[:2]
        expected = setpoint if self.x is None else self.x
        eligible = sorted(x for x in candidates if abs(x - expected) <= self.window)
        # 비슷한 후보가 둘이면 임의로 골라 바깥 선으로 갈아타지 않는다.
        selected = eligible[0] if len(eligible) == 1 else None
        heading_error = math.remainder(pose[2] - self.route_heading, 2 * math.pi)
        if abs(heading_error) > math.radians(20):
            selected = None
        consistent = (selected is not None and self.pending_x is not None
                      and abs(selected - self.pending_x) <= 20)
        self.confirm = (self.confirm + 1 if consistent else 1) if selected is not None else 0
        self.pending_x = selected
        if self.confirm >= 3:
            self.gap_distance = 0.0
            self.gap_since = None
            self.x = selected
            self.heading = pose[2]
            # 섬의 모서리에 끌려 급회전하지 않도록 조향 세기를 제한한다.
            steer = max(-0.18, min(0.18, 0.005 * (setpoint - selected)))
            return min(speed, 0.12), steer, '⑤ 가까운 노란선 추적 중'
        self.gap_distance += moved
        if self.gap_since is None:
            self.gap_since = now
        if self.gap_distance >= self.gap_max or now - self.gap_since >= 6.0:
            self.failed = True
            return 0.0, 0.0, '⑤ 노란선 연결 거리 초과 → 정지'
        err = math.remainder(self.heading - pose[2], 2 * math.pi)
        return min(speed, self.speed), max(-0.18, min(0.18, 1.5 * err)), '⑤ 선 끊김·확인 중 → 저속 연결'
