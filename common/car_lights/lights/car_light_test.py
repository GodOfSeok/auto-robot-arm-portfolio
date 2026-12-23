"""차 불빛 시험 (자율주행 없이, 차 안 움직임).

ros_robot_controller 가 켜져 있어야 함 (조종판 web_ui 가 켜져 있거나 자율주행 launch 중).
  🚗 컨테이너 IntelPi 안:
    cd ~/ros2_ws && source ./install/setup.zsh
    python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/car_light_test.py

순서
  1. 왼쪽(1번)만 빨강 3초, 오른쪽(2번)만 파랑 3초  → 어느 쪽이 몇 번인지 확인
  2. 주행(초록) → 멈춤(빨강) → 우회전(오른쪽 깜빡) → 주차(둘 다 깜빡) → 끔
"""
import argparse
import time

import rclpy

from car_light import CarLight, LEFT_INDEX, RIGHT_INDEX, TOPIC
from drive_state import DRIVING, STOPPED, RIGHT_TURN, PARKING
from patterns import car_light_colors, RED, BLUE, OFF


def show(node, light, name, sec, colors_at):
    print(name, flush=True)
    t0 = time.monotonic()
    while (t := time.monotonic() - t0) < sec:
        left, right = colors_at(t)
        light.set(left, right)
        rclpy.spin_once(node, timeout_sec=0.05)


def main():
    ap = argparse.ArgumentParser(description='차 불빛 시험')
    ap.add_argument('--left-index', type=int, default=LEFT_INDEX)
    ap.add_argument('--right-index', type=int, default=RIGHT_INDEX)
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('car_work_car_light_test')
    light = CarLight(node, args.left_index, args.right_index)
    if not light.real:
        print(f'⚠ 보드로 못 보냄: {light.error}')
        print('  → ros2 interface list | grep ros_robot_controller_msgs 결과를 Claude 에게')
        return
    # 받는 쪽(ros_robot_controller)이 있는지
    time.sleep(1.0)
    n = node.count_subscribers(TOPIC)
    print(f'{TOPIC} 받는 노드 수: {n}', flush=True)
    if n == 0:
        print('⚠ 받는 노드가 없음 → ros2 topic list | grep ros_robot_controller 결과를 Claude 에게')
    try:
        show(node, light, f'1단계: {args.left_index}번만 빨강 (이게 왼쪽이어야 함)', 3, lambda t: (RED, OFF))
        show(node, light, f'1단계: {args.right_index}번만 파랑 (이게 오른쪽이어야 함)', 3, lambda t: (OFF, BLUE))
        for state, name in ((DRIVING, '주행 → 둘 다 초록'), (STOPPED, '멈춤 → 둘 다 빨강'),
                            (RIGHT_TURN, '우회전 → 오른쪽 주황 깜빡'), (PARKING, '주차 → 둘 다 주황 깜빡')):
            show(node, light, f'2단계: {name}', 4, lambda t, s=state: car_light_colors(s, t))
    except KeyboardInterrupt:
        print('\n중지')
    finally:
        light.off()
        rclpy.spin_once(node, timeout_sec=0.2)
        node.destroy_node()
        rclpy.shutdown()
    print('끝')


if __name__ == '__main__':
    main()
