"""손으로 차 상태를 보내서 불빛만 시험하기 (자율주행 없이, 차 안 움직임).

숫자 + Enter 로 상태를 고르면, 그 상태를 1초에 5번 /car_work/light_state 로 보낸다.
breadboard_node.py · car_light_node.py 가 이걸 받으면 자율주행 대신 이 상태로 불빛을 켠다.
바퀴(/controller/cmd_vel) 에는 아무것도 안 보냄.

  1 주행   2 멈춤   3 우회전   4 주차   0 꺼짐   q 끝

실행 (🚗 컨테이너 IntelPi 안, 불빛 노드와 다른 터미널):
  cd ~/ros2_ws && source ./install/setup.zsh
  python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/state_keys.py
끝내면(q) 1초 뒤 불빛 노드는 원래대로 자율주행 상태를 따라감.
"""
import threading

import rclpy
from std_msgs.msg import String

from drive_state import MANUAL_TOPIC, OFF, DRIVING, STOPPED, RIGHT_TURN, PARKING

KEYS = {
    '1': (DRIVING, '주행'),
    '2': (STOPPED, '멈춤'),
    '3': (RIGHT_TURN, '우회전'),
    '4': (PARKING, '주차'),
    '0': (OFF, '꺼짐'),
}


def main():
    rclpy.init()
    node = rclpy.create_node('car_work_state_keys')
    pub = node.create_publisher(String, MANUAL_TOPIC, 10)
    current = {'state': None}

    def send():
        # 고른 상태를 계속 보냄 (한 번만 보내면 불빛 노드가 1초 뒤 원래대로 돌아가니까)
        if current['state'] is not None:
            pub.publish(String(data=current['state']))

    node.create_timer(0.2, send)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()

    print('  '.join(f'{k} {name}' for k, (_, name) in KEYS.items()) + '  q 끝')
    try:
        while True:
            key = input('> ').strip().lower()
            if key == 'q':
                break
            if key in KEYS:
                current['state'], name = KEYS[key]
                send()
                print(f'  → {name} ({current["state"]}) 보내는 중')
            else:
                print('  1~4, 0, q 중에서')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        current['state'] = None   # 그만 보냄 → 1초 뒤 불빛 노드는 자율주행 상태로
        node.destroy_node()
        rclpy.shutdown()
    print('끝 (1초 뒤 불빛은 원래대로)')


if __name__ == '__main__':
    main()
