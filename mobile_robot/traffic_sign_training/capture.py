#!/usr/bin/env python3
"""창 없이 로봇 카메라 사진 찍기 (VNC 필요 없음)

사용법 (🐳 컨테이너, 카메라 launch 가 켜진 상태):
    python3 ~/ros2_ws/capture.py go         # 사진 이름 앞에 'go' → go_0001.jpg ...
    python3 ~/ros2_ws/capture.py go 5       # Enter 한 번에 5장 (기본 10장)

    Enter      = 연속 10장 저장 (0.2초 간격, 약 2초)
    1 + Enter  = 1장만 저장
    a + Enter  = 자동 촬영 켜기/끄기 (0.5초마다 계속 저장, 지나가면서 찍기)
    q + Enter  = 종료

자동 촬영은 아래 사진을 저장하지 않고 건너뜁니다.
  - 흐린 사진 (움직이다 흔들림)
  - 직전 저장 사진과 거의 같은 사진 (로봇이 멈춰 있음)

미리보기는 노트북 브라우저에서 web_video_server 로 봅니다.
사진은 ~/ros2_ws/traffic_sign/JPEGImages/ 에 저장됩니다.
(컨테이너의 ~/ros2_ws = 파이의 ~/ros2_ws 같은 폴더. ~/docker/shared 는 root 소유라 쓰기 불가)
"""

import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

IMAGE_TOPIC = '/ascamera/camera_publisher/rgb0/image'
SAVE_DIR = os.path.expanduser('~/ros2_ws/traffic_sign/JPEGImages')

AUTO_GAP = 0.5          # 자동 촬영 간격(초)
BLUR_THRESHOLD = 60.0   # 선명도 점수가 이보다 낮으면 "흐림"으로 건너뜀 (낮출수록 너그러움)
SAME_THRESHOLD = 4.0    # 직전 사진과 차이가 이보다 작으면 "같은 장면"으로 건너뜀


class Capture(Node):
    def __init__(self):
        super().__init__('traffic_sign_capture')
        self.bridge = CvBridge()
        self.latest = None          # 가장 최근에 받은 영상 한 장
        self.lock = threading.Lock()
        self.create_subscription(Image, IMAGE_TOPIC, self.on_image, 1)

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        with self.lock:
            self.latest = frame

    def get_latest(self):
        with self.lock:
            return None if self.latest is None else self.latest.copy()


class Saver:
    """번호를 매겨 저장. 수동/자동 촬영이 같이 써도 번호가 겹치지 않게 잠금"""

    def __init__(self, prefix):
        self.prefix = prefix
        self.index = self.next_index()
        self.last_small = None      # 직전 저장 사진 (작게 줄인 흑백, 비교용)
        self.lock = threading.Lock()

    def next_index(self):
        """이미 있는 사진 다음 번호부터 이어서 저장 (덮어쓰기 방지)"""
        nums = []
        for name in os.listdir(SAVE_DIR):
            if name.startswith(self.prefix + '_') and name.endswith('.jpg'):
                try:
                    nums.append(int(name[len(self.prefix) + 1:-4]))
                except ValueError:
                    pass
        return max(nums, default=0) + 1

    def save(self, frame, check=False):
        """저장하면 파일 이름, 건너뛰면 None. check=True 면 흐림·같은 장면 검사"""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        small = cv2.resize(gray, (80, 60)).astype(np.float32)
        if check:
            # 라플라시안 분산: 윤곽선이 또렷할수록 큼 → 작으면 흐린 사진
            if cv2.Laplacian(gray, cv2.CV_64F).var() < BLUR_THRESHOLD:
                return None
            if self.last_small is not None and np.mean(np.abs(small - self.last_small)) < SAME_THRESHOLD:
                return None
        with self.lock:
            name = f'{self.prefix}_{self.index:04d}.jpg'
            cv2.imwrite(os.path.join(SAVE_DIR, name), frame)
            self.index += 1
            self.last_small = small
            return name


def total_count():
    return len([f for f in os.listdir(SAVE_DIR) if f.endswith('.jpg')])


def main():
    prefix = sys.argv[1] if len(sys.argv) > 1 else 'img'
    burst = int(sys.argv[2]) if len(sys.argv) > 2 else 10   # Enter 한 번에 찍을 장수
    gap = 0.2                                               # 연속 촬영 간격(초)
    os.makedirs(SAVE_DIR, exist_ok=True)

    rclpy.init()
    node = Capture()
    # 영상 받기는 뒤에서 계속 돌리고, 앞에서는 키 입력을 기다림
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    saver = Saver(prefix)
    auto_on = threading.Event()

    def auto_loop():
        """자동 모드가 켜져 있으면 AUTO_GAP 마다 저장 시도"""
        while True:
            if auto_on.is_set():
                frame = node.get_latest()
                if frame is not None:
                    name = saver.save(frame, check=True)
                    if name:
                        print(f'📸 {name}   (전체 {total_count()}장)')
                time.sleep(AUTO_GAP)
            else:
                time.sleep(0.05)

    threading.Thread(target=auto_loop, daemon=True).start()

    print(f'저장 위치: {SAVE_DIR}')
    print(f'Enter = {burst}장 연속 | 1 + Enter = 1장 | a + Enter = 자동 켜기/끄기 | q + Enter = 종료')
    print(f'(이름: {prefix}_{saver.index:04d}.jpg 부터)')

    try:
        while True:
            key = input().strip().lower()
            if key == 'q':
                break
            if key == 'a':
                if auto_on.is_set():
                    auto_on.clear()
                    print(f'⏸  자동 촬영 멈춤 (전체 {total_count()}장)')
                else:
                    auto_on.set()
                    print(f'▶️  자동 촬영 시작 ({AUTO_GAP}초마다) — 로봇을 천천히 움직이세요. 멈추려면 a + Enter')
                continue
            if node.get_latest() is None:
                print('⚠️  아직 영상이 없습니다. 카메라 launch 가 켜져 있는지 확인하세요.')
                continue
            count = 1 if key == '1' else burst
            names = []
            for i in range(count):
                names.append(saver.save(node.get_latest()))
                if i < count - 1:
                    time.sleep(gap)   # 다음 영상이 들어올 시간
            print(f'📸 {count}장 저장: {names[0]} ~ {names[-1]}   (전체 {total_count()}장)')
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        auto_on.clear()
        node.destroy_node()
        rclpy.shutdown()
        print(f'종료 — 전체 {total_count()}장')


if __name__ == '__main__':
    main()
