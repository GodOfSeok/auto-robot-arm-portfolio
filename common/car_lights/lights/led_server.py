"""빵판 LED 서버: Pi 본체(컨테이너 밖)에서 돌면서, 빵판 노드가 보낸 색으로 LED 를 켠다.

ROS 필요 없음. lgpio 는 Pi 본체에 있음.
  🚗 차 Pi 터미널 (컨테이너 밖):
    python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/led_server.py
  그다음 컨테이너 안에서 breadboard_node.py 를 켜면 색이 이리로 옴.

안전: 1.5초 동안 아무 색도 안 오면 (노드가 꺼지거나 죽으면) LED 를 끔.
끝낼 때 Ctrl+C → LED 끄고 핀 돌려줌.
"""
import argparse
import socket
import time

from rgb_led import RgbLed, PINS
from udp_led import HOST, PORT, decode

TIMEOUT = 1.5


def main():
    ap = argparse.ArgumentParser(description='빵판 LED 서버 (Pi 본체)')
    ap.add_argument('--pins', type=int, nargs=3, default=PINS, metavar=('R', 'G', 'B'))
    ap.add_argument('--common-anode', action='store_true')
    ap.add_argument('--port', type=int, default=PORT)
    args = ap.parse_args()

    led = RgbLed(tuple(args.pins), args.common_anode)
    if not led.real:
        print(f'⚠ GPIO 못 씀: {led.error}  → 컨테이너 밖(Pi 본체)에서 실행했는지 확인')
        return
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((HOST, args.port))   # 같은 Pi 안에서 온 것만 받음
    sock.settimeout(0.2)
    print(f'빵판 LED 서버 시작 ({HOST}:{args.port}, GPIO {args.pins}) — 컨테이너에서 breadboard_node.py 를 켜세요', flush=True)

    last_rx = None
    connected = False
    try:
        while True:
            try:
                data, _ = sock.recvfrom(64)
            except socket.timeout:
                data = None
            now = time.monotonic()
            if data is not None:
                rgb = decode(data)
                if rgb is not None:
                    led.set(rgb)
                    last_rx = now
                    if not connected:
                        print('빵판 노드 연결됨', flush=True)
                        connected = True
            if connected and (last_rx is None or now - last_rx > TIMEOUT):
                led.set((0, 0, 0))
                print(f'{TIMEOUT}초 동안 색이 안 옴 → LED 끔 (노드를 다시 켜면 이어서 됨)', flush=True)
                connected = False
    except KeyboardInterrupt:
        pass
    finally:
        led.close()
        sock.close()
    print('끝')


if __name__ == '__main__':
    main()
