"""그리퍼 가동범위만 다시 재기 → data/calibration.json 의 6번(그리퍼) + 서보 안의 각도 제한을 고친다.

    python3 scripts/gripper_range.py              다시 재기 + 서보 각도 제한까지 맞추기
    python3 scripts/gripper_range.py --apply      재지 않고, 지금 calibration.json 범위로 서보 각도 제한만 맞추기

언제: check_motors 에서 그리퍼 위치가 '범위' 밖에 있을 때 (예: 위치 1161, 범위 2016~3607).
      캘리브레이션 파일이 이 팔의 그리퍼와 안 맞으면 '60% 열기' 가 엉뚱한 곳으로 가서
      그리퍼가 기계적 끝에 부딪혀 과부하가 걸린다.

하는 일 (그리퍼 토크만 풀고 손으로 움직인다. 다른 관절은 건드리지 않는다)
    1. 그리퍼를 손으로 끝까지 닫고 Enter → 그 서보 값 = 0%
    2. 끝까지 열고 Enter                  → 그 서보 값 = 100%
    3. 예전 파일을 data/calibration.bak.json 으로 남기고 6번의 min · max · flip 만 바꾼다
    4. 서보 안(EEPROM)의 각도 제한도 새 범위(+ 여유 20칸)로 쓴다
       — 서보는 이 제한 밖의 목표를 아예 받지 않는다. 예전 범위가 남아 있으면 '닫아' 를 보내도
         그리퍼가 꼼짝 안 한다 (실측: 제한 2017~3559, 새 범위 1059~2352 → 30% · 70% 모두 무시)
"""
import json
import shutil
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from soarm.driver_sdk import CALIBRATION_FILE, POS_MAX, POS_RANGE, STS3215Driver  # noqa: E402
from soarm.robot import default_port, port_from_argv  # noqa: E402

GRIPPER = 6
MARGIN = 20                     # 서보 각도 제한은 calibration 범위보다 이만큼 넓게 (재는 오차 · 손으로 민 끝)


def read_steady(arm, n=7) -> int:
    """서보 값을 여러 번 읽어 가운데값 (손이 살짝 흔들려도 괜찮게)"""
    vals = []
    for _ in range(n):
        p = arm.get_position(GRIPPER)
        if p is not None:
            vals.append(p)
        time.sleep(0.03)
    if not vals:
        raise RuntimeError("그리퍼 서보 값을 읽지 못했습니다 (케이블 · 전원 확인)")
    return int(statistics.median(vals))


def window(closed: int, opened: int) -> dict:
    """닫힘 · 열림 서보 값 → calibration.json 형식 {min, max, flip}

    서보 값은 0~4095 를 한 바퀴로 돈다. 그리퍼는 반 바퀴(2048)보다 적게 움직이므로
    닫힘 → 열림 사이의 '짧은 쪽' 이 실제 움직임이다.
      닫힘 → 열림이 값이 커지는 쪽:  min = 닫힘, flip 없음
      닫힘 → 열림이 값이 작아지는 쪽: min = 열림, flip = True (driver_sdk 의 약속)
    0/4095 경계를 넘으면 max 가 4095 보다 커진다 (driver_sdk 의 '펼친 창' 형식)
    """
    up = (opened - closed) % POS_RANGE               # 닫힘에서 값이 커지는 쪽으로 열림까지
    if up == 0:
        raise ValueError("닫힘과 열림 값이 같습니다. 그리퍼를 끝까지 움직였는지 확인하세요")
    if up <= POS_RANGE // 2:
        return {"min": closed, "max": closed + up, "flip": False}
    down = POS_RANGE - up
    return {"min": opened, "max": opened + down, "flip": True}


def servo_limits(entry: dict) -> tuple[int, int]:
    """calibration 범위 → 서보에 쓸 각도 제한 (min, max).
    0/4095 경계를 넘는 범위(max > 4095)는 서보가 표현하지 못하므로 제한 없음 (0, 4095)"""
    if entry["max"] > POS_MAX:
        return 0, POS_MAX
    return max(0, entry["min"] - MARGIN), min(POS_MAX, entry["max"] + MARGIN)


def apply_limits(arm, entry: dict) -> None:
    """서보 안의 각도 제한을 calibration 범위에 맞춘다 (쓰는 동안 그리퍼 토크가 꺼진다)"""
    old = arm.get_angle_limits(GRIPPER)
    lo, hi = servo_limits(entry)
    if old == (lo, hi):
        print(f"서보 각도 제한 {lo}~{hi}: 이미 맞습니다")
        return
    if not arm.set_angle_limits(GRIPPER, lo, hi):
        sys.exit(f"서보 각도 제한을 쓰지 못했습니다 (지금 {arm.get_angle_limits(GRIPPER)}). 다시 실행해 보세요")
    was = f"{old[0]}~{old[1]}" if old else "?"
    print(f"서보 각도 제한: {was}  →  {lo}~{hi}  (calibration {entry['min']}~{entry['max']} + 여유 {MARGIN})")


def save(closed: int, opened: int) -> dict:
    """닫힘 · 열림 값 → calibration.json 6번 고치기 (예전 파일은 .bak). 새 6번 항목을 돌려준다"""
    new = window(closed, opened)
    span = new["max"] - new["min"]
    if span < 300:
        sys.exit(f"움직인 범위가 {span} 칸(약 {span * 360 / POS_RANGE:.0f}°) 뿐입니다. 끝까지 닫고 열었는지 확인하세요 (저장 안 함)")

    path = Path(CALIBRATION_FILE)
    cal = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {"robot": "unnamed", "joints": {}}
    old = dict(cal.setdefault("joints", {}).get(str(GRIPPER), {}))
    if path.exists():
        backup = path.with_name("calibration.bak.json")
        shutil.copyfile(path, backup)
        print(f"\n예전 파일 → {backup}")
    entry = {k: v for k, v in old.items() if k not in ("min", "max", "flip")}   # rad_min 등 다른 값은 그대로
    entry.update({"min": new["min"], "max": new["max"]})
    if new["flip"]:
        entry["flip"] = True
    cal["joints"][str(GRIPPER)] = entry
    path.write_text(json.dumps(cal, indent=2), encoding="utf-8")
    print(f"그리퍼 범위: 예전 {old.get('min')}~{old.get('max')}{' flip' if old.get('flip') else ''}  →  "
          f"새 {entry['min']}~{entry['max']}{' flip' if entry.get('flip') else ''}  ({span} 칸 ≈ {span * 360 / POS_RANGE:.0f}°)")
    print(f"저장 → {path}")
    return entry


def connect():
    port = port_from_argv(sys.argv) or default_port()
    if not port:
        sys.exit("팔 포트를 찾지 못했습니다:  python3 scripts/gripper_range.py /dev/ttyACM0")
    arm = STS3215Driver(port=port)
    if not arm.connect():
        sys.exit(f"{port} 을 열 수 없습니다 (다른 프로그램이 쓰는지 확인)")
    if not arm.ping(GRIPPER):
        arm.disconnect()
        sys.exit("그리퍼 서보가 응답하지 않습니다 (케이블 · 12V 전원)")
    return arm


def main():
    arm = connect()
    try:
        if "--apply" in sys.argv:                              # 재지 않고 서보 제한만
            cal = json.loads(Path(CALIBRATION_FILE).read_text(encoding="utf-8"))
            apply_limits(arm, cal["joints"][str(GRIPPER)])
        else:
            arm.set_torque(GRIPPER, False)                      # 그리퍼만 푼다. 팔은 그대로
            print(f"그리퍼 토크를 풀었습니다. 지금 서보 값 {read_steady(arm)}")
            input("\n1) 그리퍼를 손으로 '끝까지 닫고' Enter...")
            closed = read_steady(arm)
            print(f"   닫힘 = {closed}")
            input("2) 그리퍼를 손으로 '끝까지 열고' Enter...")
            opened = read_steady(arm)
            print(f"   열림 = {opened}")
            apply_limits(arm, save(closed, opened))
    finally:
        arm.disconnect()
    print("\n다음: python3 scripts/gripper_diag.py  (그리퍼가 30% · 70% 로 움직이는지)")


if __name__ == "__main__":
    main()
