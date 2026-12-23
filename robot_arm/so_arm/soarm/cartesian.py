"""손끝을 cm 단위로 움직이기 — 그리퍼가 향한 기울기(아래로 내려다보는 각도)는 그대로 둔 채.

    from soarm import Robot
    from soarm.cartesian import Jogger
    bot = Robot("/dev/ttyACM0", speed=100)
    bot.torque(True)
    jog = Jogger(bot)                 # 지금 그리퍼 기울기를 기억한다 (예: 아래로 -90°)
    plan = jog.plan(dx=0.01)          # 앞으로 1 cm. 움직이지 않고 계산만
    print(plan.describe())
    jog.execute(plan)                 # 실제로 움직이고 도착한 손끝을 돌려준다

좌표 (base_link, m): x 앞 · y 왼쪽 · z 위. 원점은 팔 받침 바닥면 (회전축 뒤 38.8 mm).
움직이는 관절은 1~4 (어깨 회전 · 어깨 · 팔꿈치 · 손목 기울기). 5 손목 회전 · 6 그리퍼는 그대로.

왜 기울기를 같이 맞추나: 관절 4개로 손끝 위치(x, y, z) 3개만 맞추면 답이 무수히 많아서
손목이 제멋대로 꺾인다. '그리퍼 기울기' 를 4번째 조건으로 넣으면 답이 하나로 정해진다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .driver_sdk import JOINT_LIMITS, POS_CENTER, position_from_fraction
from .kinematics import LIMITS_DEG, frames

JOINT_NAMES = ["base", "shoulder", "elbow", "wrist_pitch", "wrist_roll"]
MOVE = (0, 1, 2, 3)            # q 배열에서 움직일 관절 (servo id 1~4)
PITCH_WEIGHT = 0.05            # 기울기 오차 1 rad 를 위치 오차 50 mm 처럼 친다
MAX_STEP_M = 0.03              # 한 번에 최대 3 cm
MAX_JOINT_CHANGE_DEG = 20.0    # 한 번에 관절 하나가 이보다 많이 돌면 거절 (계산이 이상한 것)


class Unreachable(Exception):
    """그 자리로 갈 수 없음 (팔 길이 · 관절 범위 밖, 또는 너무 큰 이동)"""


# ── 관절 각도 ↔ 서보 값 ────────────────────────────────────────────────────
def current_q(bot) -> np.ndarray:
    """지금 관절 각도 5개 (도, URDF 기준 — kinematics 가 쓰는 0점)"""
    rad = bot.joint_radians()
    if any(rad.get(i) is None for i in range(1, 6)):
        raise RuntimeError("관절 각도를 읽지 못했습니다 (선 · 전원 확인)")
    return np.degrees([rad[i] for i in range(1, 6)])


def rad_to_position(sid: int, rad: float) -> int:
    """URDF 각도(rad) → 이 팔의 서보 값. Robot.joint_radians() 의 거꾸로"""
    lim = JOINT_LIMITS.get(sid) or {}
    if lim.get("invert"):
        rad = -rad
    if "rad_min" in lim and "rad_max" in lim and "min" in lim and "max" in lim:
        t = (rad - lim["rad_min"]) / (lim["rad_max"] - lim["rad_min"])    # 가동범위 안 몇 % 자리
        if not -0.002 <= t <= 1.002:                                       # 잘라서 보내면 계산과 다른 곳으로 간다
            raise Unreachable(f"관절 {sid} 가 가동범위 밖으로 가야 합니다 ({math.degrees(rad):.1f}°)")
        return position_from_fraction(min(1.0, max(0.0, t)), lim)
    return int(round(POS_CENTER + rad / (2 * math.pi) * 4095)) % 4096   # 캘리브레이션이 없는 관절


# ── 손끝 · 기울기 ──────────────────────────────────────────────────────────
def tip_and_pitch(q_deg) -> tuple[np.ndarray, float]:
    """손끝 위치 (m) 와 그리퍼 기울기 (rad).

    기울기 = 그리퍼가 향한 방향이 수평에서 몇 도 숙였나. 수평 앞 0, 바로 아래 -90°.
    '앞' 은 팔이 뻗은 방향(어깨 회전축 → 손끝)이라 어깨를 돌려도 같은 값이다.
    """
    fr = frames(q_deg)
    tip = fr[-1][1]
    pan_axis = fr[0][1][:3, 3]                                  # 어깨 회전축 위치
    p = tip[:3, 3]
    a = tip[:3, 2]                                              # 손끝 좌표계 z 축 = 집게가 향한 방향
    radial = p[:2] - pan_axis[:2]
    n = np.linalg.norm(radial)
    forward = a[:2] @ (radial / n) if n > 1e-6 else np.linalg.norm(a[:2])
    return p, math.atan2(a[2], forward)


def _residual(q, target, pitch):
    p, pt = tip_and_pitch(q)
    d = (pt - pitch + math.pi) % (2 * math.pi) - math.pi        # 각도 차이를 -180°~180° 로
    return np.concatenate([p - target, [PITCH_WEIGHT * d]])


def solve(target, pitch, q0, iters=100, tol_m=0.0005, tol_pitch=math.radians(0.5)) -> np.ndarray:
    """손끝 = target, 기울기 = pitch 가 되는 관절 각도 (q0 근처에서 찾는다). 못 찾으면 Unreachable

    감쇠 최소제곱 (kinematics.ik_numeric 과 같은 방법) 에 기울기 조건 하나를 더했다.
    """
    q = np.asarray(q0, float).copy()
    target = np.asarray(target, float)
    for _ in range(iters):
        r = _residual(q, target, pitch)
        if np.linalg.norm(r[:3]) < tol_m and abs(r[3]) < PITCH_WEIGHT * tol_pitch:
            return q
        J = np.zeros((4, len(MOVE)))                            # 수치 미분: 관절 하나를 조금 돌려 본다
        h = 1e-3                                                # 도
        for k, j in enumerate(MOVE):
            dq = q.copy()
            dq[j] += h
            J[:, k] = (_residual(dq, target, pitch) - r) / h
        # 감쇠(λ²): J 는 m/도 단위라 값이 0.001 쯤 → J·Jᵀ 는 1e-6 쯤. λ² 는 그보다 훨씬 작게 (1e-9)
        # 두어야 보통 때는 정확히 가고, 팔을 다 뻗은 자세(특이점)에서만 걸음을 줄인다
        step = -J.T @ np.linalg.solve(J @ J.T + 1e-9 * np.eye(4), r)
        step = np.clip(step, -5, 5)                             # 한 번에 5° 넘게 고치지 않는다 (튀는 답 방지)
        q[list(MOVE)] += step
        q = np.clip(q, LIMITS_DEG[:, 0], LIMITS_DEG[:, 1])
    raise Unreachable("그 자리로 가는 관절 각도를 찾지 못했습니다 (팔이 닿지 않거나 관절 범위 밖)")


# ── 계획 · 실행 ────────────────────────────────────────────────────────────
@dataclass
class Plan:
    q_from: np.ndarray                    # 도 (URDF)
    q_to: np.ndarray
    tip_from: np.ndarray                  # m
    tip_to: np.ndarray
    pitch: float                          # rad
    positions: dict = field(default_factory=dict)   # servo id → 서보 값 (1~4)

    @property
    def change(self) -> np.ndarray:
        return self.q_to - self.q_from

    def describe(self) -> str:
        f, t = self.tip_from * 1000, self.tip_to * 1000
        rows = [f"손끝 (mm)  x {f[0]:6.1f} → {t[0]:6.1f}   y {f[1]:6.1f} → {t[1]:6.1f}   "
                f"z {f[2]:6.1f} → {t[2]:6.1f}   기울기 {math.degrees(self.pitch):.1f}°"]
        for j in MOVE:
            rows.append(f"  {JOINT_NAMES[j]:<11} {self.q_from[j]:7.1f}° → {self.q_to[j]:7.1f}°  "
                        f"({self.change[j]:+.1f}°)")
        return "\n".join(rows)


class Jogger:
    """만들 때의 그리퍼 기울기를 기억하고, 그 기울기를 지키며 손끝을 옮긴다"""

    def __init__(self, bot, pitch: float | None = None):
        self.bot = bot
        q = current_q(bot)
        self.pitch = tip_and_pitch(q)[1] if pitch is None else pitch

    def tip(self) -> np.ndarray:
        """지금 손끝 (m, 실제 관절 각도로 계산)"""
        return tip_and_pitch(current_q(self.bot))[0]

    def plan(self, dx=0.0, dy=0.0, dz=0.0) -> Plan:
        """지금 손끝에서 (dx, dy, dz) m 옮기는 계획. 움직이지는 않는다"""
        d = np.array([dx, dy, dz], float)
        if np.linalg.norm(d) > MAX_STEP_M + 1e-9:
            raise Unreachable(f"한 번에 {MAX_STEP_M * 100:.0f} cm 까지만 움직입니다")
        q0 = current_q(self.bot)
        p0, _ = tip_and_pitch(q0)
        q1 = solve(p0 + d, self.pitch, q0)
        big = np.abs(q1 - q0)[list(MOVE)].max()
        if big > MAX_JOINT_CHANGE_DEG:
            raise Unreachable(f"관절이 한 번에 {big:.0f}° 돌아야 합니다 (한계 {MAX_JOINT_CHANGE_DEG:.0f}°). "
                              "더 작게 움직이거나 자세를 바꾸세요")
        positions = {j + 1: rad_to_position(j + 1, math.radians(q1[j])) for j in MOVE}
        return Plan(q0, q1, p0, tip_and_pitch(q1)[0], self.pitch, positions)

    def execute(self, plan: Plan, speed: int | None = None, timeout: float = 10.0) -> np.ndarray:
        """계획대로 움직이고, 도착한 뒤 실제 손끝 (m) 을 돌려준다"""
        self.bot._move_positions(plan.positions, speed)         # 관절 4개를 한 번에 (동시에 출발)
        self.bot.wait_until_settled(timeout=timeout)
        return self.tip()
