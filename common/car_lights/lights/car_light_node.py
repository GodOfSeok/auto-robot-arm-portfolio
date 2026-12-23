"""차 불빛 ROS2 노드: 자율주행 상태에 따라 확장 보드(MCU) 불빛 2개 색을 바꾼다.
(빵판 LED 는 breadboard_node.py — 따로 켜고 끔)

  주행 중   → 둘 다 초록
  멈춤      → 둘 다 빨강
  우회전 중 → 오른쪽만 주황 깜빡 (왼쪽은 꺼짐)
  주차 중   → 둘 다 주황 깜빡 (비상등)
  주차 완료 → 둘 다 흰색 깜빡임
  자율주행 꺼짐 → 둘 다 끔

듣기: /rosout ([ACT] 행동 한 줄), /controller/cmd_vel (바퀴 속도), 노드 목록 (self_driving 살아 있나)
보내기: /ros_robot_controller/set_rgb (불빛 색만. 바퀴에는 아무것도 안 보냄)

실행 (🚗 컨테이너 IntelPi 안, 자율주행과 다른 터미널):
  cd ~/ros2_ws && source ./install/setup.zsh
  python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/car_light_node.py
끝낼 때 Ctrl+C → 불빛 끔
"""
import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rcl_interfaces.msg import Log

from drive_state import DriveState, ManualState, act_from_log, MANUAL_TOPIC
from patterns import car_light_colors
from car_light import CarLight, LEFT_INDEX, RIGHT_INDEX
from driver_lifetime import DriverLifetime
from light_instance import acquire_instance

DRIVER_NODE = 'self_driving'


class CarLights(Node):
    def __init__(self, left_index, right_index, dry_run, exit_with_driver=False):
        super().__init__('car_work_car_lights')
        self.light = CarLight(self, left_index, right_index, dry_run)
        self.drive = DriveState()
        self.manual = ManualState()   # state_keys.py 로 손으로 보낸 상태
        self.last_state = None
        self.lifetime = DriverLifetime(exit_with_driver)
        self.stop_requested = False

        self.create_subscription(Log, '/rosout', self.on_log,
                                 QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Twist, '/controller/cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(String, MANUAL_TOPIC, self.on_manual, 10)
        self.create_timer(1.0, self.check_running)
        # 1초에 20번 확인. 보드로는 색이 바뀔 때만, 0.35초 이상 간격으로 보냄 (car_light.py 주의 참고)
        self.create_timer(0.05, self.update)
        self.check_running()
        self.get_logger().info(
            f'차 불빛 시작 (왼쪽 {left_index}번, 오른쪽 {right_index}번) '
            + ('' if self.light.real else f'⚠ 보드로 못 보냄: {self.light.error}'))

    def on_log(self, msg):
        if msg.name.split('.')[-1] != DRIVER_NODE:
            return
        act = act_from_log(msg.msg)
        if act is not None:
            self.drive.on_act(act)

    def on_cmd_vel(self, msg):
        self.drive.on_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z)

    def on_manual(self, msg):
        self.manual.on_msg(msg.data, time.monotonic())

    def current_state(self):
        """손 상태가 1초 안에 왔으면 그걸, 아니면 자율주행에서 읽은 상태"""
        manual = self.manual.get(time.monotonic())
        return manual if manual is not None else self.drive.state()

    def check_running(self):
        running = DRIVER_NODE in self.get_node_names()
        self.drive.on_running(running)
        self.stop_requested = self.lifetime.should_exit(running)

    def update(self):
        state = self.current_state()
        left, right = car_light_colors(state, time.monotonic())
        if state != self.last_state:
            self.get_logger().info(f'상태 {self.last_state} → {state}   (마지막 행동: {self.drive.act or "-"})'
                + ('  [손으로 보낸 상태]' if self.manual.get(time.monotonic()) else ''))
            self.last_state = state
        self.light.set(left, right)


def main():
    ap = argparse.ArgumentParser(description='자율주행 상태 → 차 불빛 (확장 보드 RGB)')
    ap.add_argument('--left-index', type=int, default=LEFT_INDEX)
    ap.add_argument('--right-index', type=int, default=RIGHT_INDEX)
    ap.add_argument('--swap-sides', action='store_true', help='왼쪽 · 오른쪽 번호 바꾸기')
    ap.add_argument('--dry-run', action='store_true', help='보드로 안 보내고 상태만 찍기')
    ap.add_argument('--exit-with-driver', action='store_true', help='주행 종료 시 함께 끝내기')
    args, ros_args = ap.parse_known_args()
    instance_lock = acquire_instance('car-board-lights')
    if instance_lock is None:
        return
    left, right = args.left_index, args.right_index
    if args.swap_sides:
        left, right = right, left

    rclpy.init(args=ros_args)
    node = CarLights(left, right, args.dry_run, args.exit_with_driver)
    try:
        while rclpy.ok() and not node.stop_requested:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.light.off()   # 끝낼 때 불빛 끄기 (보낼 시간을 조금 줌)
            time.sleep(0.2)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        instance_lock.close()


if __name__ == '__main__':
    main()
