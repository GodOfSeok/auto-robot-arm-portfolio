"""빵판 LED ROS2 노드: 자율주행 상태에 따라 빵판 RGB LED 를 켠다.

  주행 중(우회전 포함) → 빨강 · 파랑 번갈아 (사이렌)
  주차 중              → 주황 깜빡임
  주차 완료            → 흰색 깜빡임
  멈춤 · 꺼짐          → LED 꺼짐

듣기만 함 (차에 명령을 보내지 않음 → 자율주행 · 관문과 부딪히지 않음)
  /rosout               self_driving 의 '[ACT] ...' 행동 한 줄  → 우회전 · 주차 여부
  /controller/cmd_vel   바퀴로 가는 속도                         → 움직이는지 멈췄는지
  노드 목록              self_driving 노드가 살아 있는지          → 꺼짐 여부

컨테이너 안에는 lgpio 가 없어서, 색은 Pi 본체의 led_server.py 로 보냄 (udp_led.py 참고)
  먼저 🚗 차 Pi 터미널 (컨테이너 밖):  python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/led_server.py

실행 (🚗 컨테이너 IntelPi 안, 자율주행과 별도 터미널):
  cd ~/ros2_ws && source ./install/setup.zsh
  python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/breadboard_node.py
끝낼 때 Ctrl+C → LED 꺼짐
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
from patterns import breadboard_color, ORANGE_GREEN
from rgb_led import RgbLed, PINS
from udp_led import UdpLed, HOST, PORT
from driver_lifetime import DriverLifetime
from light_instance import acquire_instance

DRIVER_NODE = 'self_driving'   # 이 이름의 노드가 남긴 [ACT] 만 봄


class BreadboardLights(Node):
    def __init__(self, led, show_state=True, exit_with_driver=False):
        super().__init__('car_work_breadboard_lights')
        self.led = led
        self.show_state = show_state
        self.drive = DriveState()
        self.manual = ManualState()   # state_keys.py 로 손으로 보낸 상태
        self.last_state = None
        self.orange_green = ORANGE_GREEN
        self.lifetime = DriverLifetime(exit_with_driver)
        self.stop_requested = False

        # /rosout 은 노드들의 로그가 모두 모이는 토픽. 많이 오므로 넉넉히 받기
        self.create_subscription(Log, '/rosout', self.on_log,
                                 QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Twist, '/controller/cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(String, MANUAL_TOPIC, self.on_manual, 10)
        self.create_timer(1.0, self.check_running)   # 1초마다 self_driving 이 켜져 있는지
        self.create_timer(0.02, self.update_led)     # 1초에 50번 LED 색 갱신 (사이렌 0.3초 간격을 정확히)
        self.check_running()
        if isinstance(led, UdpLed):
            how = f'(색을 Pi 본체 led_server.py 로 보냄 {HOST}:{PORT} — 컨테이너 밖에서 led_server.py 가 켜져 있어야 불이 들어옴)'
        elif led.real:
            how = '(GPIO 사용)'
        else:
            how = f'(⚠ GPIO 못 씀: {led.error})'
        self.get_logger().info('빵판 LED 시작 ' + how)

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

    def update_led(self):
        state = self.current_state()
        if self.show_state and state != self.last_state:
            # 상태가 바뀔 때만 한 줄 (매번 찍으면 너무 많음)
            self.get_logger().info(f'상태 {self.last_state} → {state}   (마지막 행동: {self.drive.act or "-"})'
                + ('  [손으로 보낸 상태]' if self.manual.get(time.monotonic()) else ''))
            self.last_state = state
        self.led.set(breadboard_color(state, time.monotonic(), self.orange_green))


def main():
    ap = argparse.ArgumentParser(description='자율주행 상태 → 빵판 RGB LED')
    ap.add_argument('--pins', type=int, nargs=3, default=PINS, metavar=('R', 'G', 'B'))
    ap.add_argument('--common-anode', action='store_true')
    ap.add_argument('--orange-green', type=float, default=ORANGE_GREEN)
    ap.add_argument('--dry-run', action='store_true', help='GPIO 안 건드리고 상태만 찍기')
    ap.add_argument('--exit-with-driver', action='store_true', help='주행 종료 시 함께 끝내기')
    args, ros_args = ap.parse_known_args()
    instance_lock = acquire_instance('breadboard-lights')
    if instance_lock is None:
        return

    led = RgbLed(tuple(args.pins), args.common_anode, args.dry_run)
    if not led.real and not args.dry_run:
        # 컨테이너 안이라 lgpio 가 없음 → 색을 Pi 본체의 led_server.py 로 보냄
        # (핀 · 공통 양극 설정은 led_server.py 쪽에서)
        led = UdpLed()
    rclpy.init(args=ros_args)
    node = BreadboardLights(led, exit_with_driver=args.exit_with_driver)
    node.orange_green = args.orange_green
    try:
        while rclpy.ok() and not node.stop_requested:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        led.close()   # 어떻게 끝나든 LED 끄고 핀 돌려주기
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        instance_lock.close()


if __name__ == '__main__':
    main()
