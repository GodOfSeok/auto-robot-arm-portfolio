"""관문 자동 점검 — 차 Pi 에서 관문이 제대로 도는지 한 번에 확인 (터미널 2개면 끝).

    터미널 1:  ros2 run arm_gate arm_gate          (관문만. 자율주행은 켜지 않는다)
    터미널 2:  ros2 run arm_gate selftest

하는 일 (자율주행 · 팔 대신 이 점검 도구가 흉내 낸다)
    1) 자율주행인 척 /arm_gate/cmd_vel_in 으로 '0.2 로 가' 를 계속 보냄
    2) 팔인 척 /arm/command 로 (없음) → slow → stop → go 를 차례로 보냄
    3) 관문이 바퀴(/controller/cmd_vel)로 보낸 속도와 /car/state 를 보고 맞는지 판단
       통과(없음) 0.2 · moving  →  slow 0.1 이하  →  stop 0 · stopped  →  go 0.2 · moving

⚠️ 바퀴 컨트롤러가 켜져 있으면 차가 실제로 움직인다 → 차를 들어 바퀴가 바닥에 안 닿게 하고 실행
"""
from __future__ import annotations

DRIVE_X = 0.2           # 자율주행인 척 보내는 앞 속도 (m/s)
SETTLE = 1.5            # 신호를 보낸 뒤 결과를 보기까지 기다리는 시간 (초)

# (단계 이름, 보낼 신호 또는 None, 바퀴 속도 조건, /car/state 기대값)
STEPS = [
    ("평소 (신호 없음)", None, "pass", "moving"),
    ("slow", "slow", "slow", None),
    ("stop", "stop", "zero", "stopped"),
    ("go", "go", "pass", "moving"),
]


FIND_GATE_S = 5.0       # 관문을 찾을 때까지 기다리는 최대 시간 (ROS2 가 서로 찾는 데 1~2초 걸림)


def wait_for_gate(node, rclpy, clock, timeout=None) -> bool:
    """관문(/car/state 를 보내는 쪽)이 보일 때까지 기다린다. 한 번만 보면 막 켠 관문을 못 찾을 수 있음"""
    end = clock.time() + (FIND_GATE_S if timeout is None else timeout)
    while True:
        if node.count_publishers("/car/state") > 0:
            return True
        if clock.time() >= end:
            return False
        rclpy.spin_once(node, timeout_sec=0.2)


def judge(kind: str, x: float | None, slow_speed: float = 0.1, drive_x: float = DRIVE_X) -> bool:
    """바퀴로 간 앞 속도 x 가 조건에 맞는지. x=None 은 '바퀴로 아무것도 안 옴'"""
    if x is None:
        return False
    if kind == "pass":
        return abs(x - drive_x) < 0.01
    if kind == "slow":
        return 0 < x <= slow_speed + 1e-6
    if kind == "zero":
        return abs(x) < 1e-6
    raise ValueError(kind)


WANT_TEXT = {"pass": f"{DRIVE_X} (그대로)", "slow": "0 보다 크고 0.1 이하", "zero": "0 (정지)"}


def main():
    import time

    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String

    from arm_gate.gate import safe_publish

    rclpy.init()
    node = rclpy.create_node("arm_gate_selftest")
    drive = node.create_publisher(Twist, "/arm_gate/cmd_vel_in", 1)
    cmd = node.create_publisher(String, "/arm/command", 10)
    seen = {"x": None, "state": None}
    node.create_subscription(Twist, "/controller/cmd_vel", lambda m: seen.__setitem__("x", m.linear.x), 10)
    node.create_subscription(String, "/car/state", lambda m: seen.__setitem__("state", m.data), 10)

    def spin(seconds):
        """seconds 동안 자율주행인 척 0.2 를 계속 보내면서 메시지를 받는다"""
        end = time.time() + seconds
        while time.time() < end:
            t = Twist()
            t.linear.x = DRIVE_X
            drive.publish(t)
            rclpy.spin_once(node, timeout_sec=0.05)

    print("⚠️  바퀴 컨트롤러가 켜져 있으면 차가 움직입니다. 차를 들어 올렸나요? (Enter = 시작, Ctrl+C = 취소)")
    try:
        input()
    except (KeyboardInterrupt, EOFError):
        print("취소")
        return
    print(f"관문 찾는 중 (최대 {FIND_GATE_S:.0f}초)...")
    if not wait_for_gate(node, rclpy, time):
        print("❌ 관문이 안 보입니다 (/car/state 를 보내는 쪽 없음)\n"
              "   → 다른 터미널에서 'ros2 run arm_gate arm_gate' 를 켜고 '관문 시작' 이 보이는지,\n"
              "     'ros2 node list' 에 /arm_gate 가 있는지, 두 터미널의 ROS_DOMAIN_ID 가 같은지 확인")
        node.destroy_node()
        rclpy.shutdown()
        return

    results = []
    try:
        for name, signal, kind, want_state in STEPS:
            seen["x"] = None
            if signal:
                for _ in range(3):                      # 팔처럼 3번 보냄
                    cmd.publish(String(data=signal))
                    spin(0.1)
            spin(SETTLE)
            ok_x = judge(kind, seen["x"])
            ok_s = want_state is None or seen["state"] == want_state
            ok = ok_x and ok_s
            results.append(ok)
            x = "없음" if seen["x"] is None else f"{seen['x']:.2f}"
            state = f", 상태 {seen['state']} (기대 {want_state})" if want_state else ""
            print(f"{'✅' if ok else '❌'} {name:<12} 바퀴 속도 {x} (기대 {WANT_TEXT[kind]}){state}")
    except KeyboardInterrupt:
        print("중단")
    finally:
        safe_publish(rclpy, cmd, String(data="go"))     # 관문을 통과 상태로 돌려놓고
        stop = Twist()
        for _ in range(5):
            if not safe_publish(rclpy, drive, stop):    # 자율주행인 척 보낸 속도도 0 으로 (Ctrl+C 면 통신이 닫혀 있음)
                break
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if results and all(results):
        print("\n🎉 관문 점검 통과 — 팔 신호대로 통과 · 감속 · 정지 · 출발합니다")
    elif results:
        print("\n❌ 실패한 단계가 있습니다. 위 결과를 그대로 복사해서 알려 주세요\n"
              "   바퀴 속도 '없음' = 관문이 바퀴로 안 보냄 (관문이 꺼짐 · 토픽 이름 · ROS_DOMAIN_ID 확인)")


if __name__ == "__main__":
    main()
