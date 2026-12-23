"""빵판 배선 시험 (ROS 필요 없음, 차가 안 움직임).

빨강 → 초록 → 파랑 → 사이렌 → 주황 깜빡임 → 꺼짐 순서로 켜 본다.
  🚗 차 Pi 터미널 (컨테이너 밖) 또는 🚗 컨테이너 IntelPi 안에서:
    python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/led_test.py
  주황이 노랗게 보이면:   ... led_test.py --orange-green 0.08
  색이 다르게 나오면 배선(어느 다리가 어느 핀) 확인, 아예 안 켜지면 --common-anode 로 한 번 더
"""
import argparse
import time

from patterns import RED, BLUE, OFF, siren, blink, orange, ORANGE_GREEN
from rgb_led import RgbLed, PINS


def hold(led, name, rgb, sec):
    print(f'{name:8s} {rgb}', flush=True)
    led.set(rgb)
    time.sleep(sec)


def run_pattern(led, name, color_at, sec):
    print(f'{name} ({sec:g}초)', flush=True)
    t0 = time.monotonic()
    while (t := time.monotonic() - t0) < sec:
        led.set(color_at(t))
        time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser(description='빵판 RGB LED 배선 시험')
    ap.add_argument('--pins', type=int, nargs=3, default=PINS, metavar=('R', 'G', 'B'),
                    help=f'GPIO 번호 (기본 {PINS} = 물리 16, 18, 22)')
    ap.add_argument('--common-anode', action='store_true', help='긴 다리가 + 에 가는 LED')
    ap.add_argument('--orange-green', type=float, default=ORANGE_GREEN, help='주황에 섞는 초록 (0~1)')
    ap.add_argument('--dry-run', action='store_true', help='GPIO 안 건드리고 글자만')
    args = ap.parse_args()

    led = RgbLed(tuple(args.pins), args.common_anode, args.dry_run)
    print('GPIO 사용 중' if led.real else f'⚠ GPIO 못 씀 → 글자만 찍음 ({led.error})', flush=True)
    try:
        hold(led, '빨강', RED, 1.5)
        hold(led, '초록', (0.0, 1.0, 0.0), 1.5)
        hold(led, '파랑', BLUE, 1.5)
        hold(led, '주황', orange(args.orange_green), 2.0)
        run_pattern(led, '사이렌 (주행 중)', siren, 4)
        run_pattern(led, '주황 깜빡임 (주차 중)', lambda t: blink(t, orange(args.orange_green)), 4)
        hold(led, '꺼짐', OFF, 0.1)
    except KeyboardInterrupt:
        print('\n중지')
    finally:
        led.close()   # Ctrl+C 로 끊어도 LED 끄기
    print('끝')


if __name__ == '__main__':
    main()
