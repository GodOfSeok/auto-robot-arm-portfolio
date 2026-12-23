#!/usr/bin/env python3
# encoding: utf-8
"""
차 조종 웹 화면 (web_ui)

노트북 브라우저에서 http://<파이 주소>:5000 을 열면
  - 카메라 화면 보기 (차선 · 표지판 인식 결과)
  - 자율주행 실행 / 정지 / 긴급정지
  - 화면 녹화 → mp4 내려받기
  - 상태 표시 (바퀴 보드 연결, 노드가 살아 있는지, 로그)
를 버튼으로 할 수 있다.

실행 (컨테이너 안, setup.zsh 를 불러온 뒤):
    python3 ~/ros2_ws/web_ui/web_ui.py
노트북에서 시험 (ROS 없이 가짜 화면 · 가짜 프로그램):
    python web_ui.py --fake

외부 패키지 설치 없이 파이썬 기본 웹 서버(http.server)만 쓴다.
"""
import collections
import datetime
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

standby = None  # 보드 버튼 수신기는 주행 프로그램과 별도로 살아 있다.

import cv2
import numpy as np

PORT = 5000
HERE = os.path.dirname(os.path.abspath(__file__))
REC_DIR = os.path.join(HERE, "recordings")       # 녹화 파일 저장 위치
LOG_PATH = os.path.join(HERE, "last_run.log")    # 마지막 실행 로그 (파일로도 남김)
ISSUE_DIR = os.path.join(HERE, "issues")         # 사건 기록 (문제가 생긴 순간 묶음) 저장 위치
RUN_DIR = os.path.join(HERE, "runs")             # 주행 기록 (▶ 실행 ~ ■ 정지 한 번 = 한 묶음) 저장 위치
# 주행 기록에 "어떤 모델 파일이었는지" 남기려고 보는 곳 (같은 이름 traffic_sign_custom.pt 라도 v1/v2 구분)
MODEL_DIR = os.path.expanduser("~/ros2_ws/src/yolov5_ros2/config")
# 코스 지도: send_web_ui.cmd 가 같이 보낸 것 → 없으면 저장소의 docs (노트북 시험)
COURSE_FILES = [os.path.join(HERE, "course_layout.json"),
                os.path.join(HERE, "..", "..", "docs", "course_layout.json")]
ODOM_TOPIC = "/odom"                                     # 바퀴 회전으로 계산한 위치 (있으면 기록)

RESULT_TOPIC = "/self_driving/image_result"              # 차선 · 표지판이 그려진 화면
RAW_TOPIC = "/ascamera/camera_publisher/rgb0/image"      # 카메라 원본
CMD_VEL = "/controller/cmd_vel"                          # 바퀴 속도 명령
# 🦾 로봇팔 (팔 Pi 의 run.py → mission/car_link.py 가 보냄. 약속은 robot_arm/so_arm/config/car_link.json)
ARM_VIEW_TOPIC = "/arm/view/compressed"                  # 팔 카메라 (바구니 · 정지 구역이 그려진 것, jpeg)
ARM_PHASE_TOPIC = "/arm/phase"                           # 팔이 지금 하는 단계 watch · read · pick · place · report · leave
ARM_CMD_TOPIC = "/arm/command"                           # 팔 → 차 신호 slow · stop · go · fail
CAR_STATE_TOPIC = "/car/state"                           # 차 → 팔 stopped · moving (arm_gate 가 보냄)
GATE_STATUS_TOPIC = "/arm_gate/status"                   # 🚦 관문 상태 (JSON: 통과 · 감속 · 정지, 들어온 · 나간 속도). common/arm_gate

MODELS = {"custom": "traffic_sign_custom",      # 우리가 학습한 모델
          "original": "traffic_signs_640s_7_0"}  # 강사님 원본 모델

# 꼭 살아 있어야 하는 노드 (이름에 이 글자가 들어 있으면 OK)
WATCH_NODES = {"odom_publisher": "바퀴 명령 전달",
               "self_driving": "자율주행 두뇌",
               "yolo": "표지판 인식",
               "arm_gate": "팔 관문 (팔 신호대로 정지·출발)"}
# 모드마다 필요한 노드 (촬영 모드는 자율주행 두뇌 · 표지판 인식이 없는 게 정상)
MODE_NODES = {"drive": ["odom_publisher", "self_driving", "yolo"],
              "arm": ["odom_publisher", "self_driving", "yolo", "arm_gate"],
              "capture": ["odom_publisher"]}
# 자율주행 모드: drive = 혼자, arm = 팔과 함께 (팔 관문 arm_gate 를 같이 켜서 팔의 stop · go 신호대로 섬)
DRIVE_MODES = ("drive", "arm")
ARM_LAUNCH = ["arm_gate", "self_driving_with_arm.launch.py"]   # common/arm_gate (차 Pi 에 링크로 설치됨)
# 보드 Button1 출발 설정. self_driving/launch/board_pressed_driving.launch.py 와 같아야 함 (테스트가 확인).
#   관문이 있으면 ARM_LAUNCH 뒤에 이 설정을 붙여서 켠다 → 버튼으로 출발해도 팔의 stop · go 를 듣는다
BOARD_PRESSED_ARGS = ["start_controller:=false", "button_start:=false", "start_light_check:=true",
                      "model:=traffic_sign_custom", "speed:=0.6"]


def arm_gate_installed():
    """차 Pi 에 관문(arm_gate) 패키지가 빌드돼 있는지. 노트북 --fake 에서는 없다고 본다."""
    if FAKE:
        return False
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory("arm_gate")
        return True
    except Exception:
        return False

FAKE = "--fake" in sys.argv

# 학습용 사진: 원래 쓰던 capture.py 와 같은 폴더 → Roboflow 올리는 방법 그대로
PHOTO_DIR = os.path.join(HERE, "photos") if FAKE else os.path.expanduser("~/ros2_ws/traffic_sign/JPEGImages")
LABELS = ["course", "right", "corner", "crosswalk", "go", "park", "red", "yellow", "green"]  # 사진 이름 앞부분
# 화면에 보일 이름. right(표지판 우회전) 와 corner(코스 모서리에서 도는 장면) 는 다른 것 → 섞이지 않게 따로 찍는다
LABEL_NAMES = {"course": "코스 (일반 주행)", "corner": "모서리 우회전 (표지판 없음)", "crosswalk": "횡단보도",
               "go": "직진 표지판", "green": "초록불", "park": "주차 표지판", "red": "빨간불",
               "right": "우회전 표지판", "yellow": "노란불"}
# 촬영 모드 = 카메라 + 바퀴 + 게임패드 (예전 capture_all.launch.py). send_web_ui.cmd 가 같이 보낸다
CAPTURE_LAUNCH = [os.path.join(HERE, "capture_all.launch.py"),
                  os.path.expanduser("~/ros2_ws/capture_all.launch.py")]
ANSI = re.compile(r"\x1b\[[0-9;]*m")   # 터미널 색깔 글자 지우기용


# ───────────────────────────── 카메라 화면 저장소 ─────────────────────────────
class Frames:
    """가장 최근 화면을 주제(토픽)별로 한 장씩 보관"""

    HISTORY_GAP = 0.5   # 사건 기록용: 0.5초마다 한 장씩
    HISTORY_N = 12      # 최근 6초 분량

    def __init__(self):
        self.lock = threading.Lock()
        self.img = {}    # 이름 → BGR 이미지
        self.jpg = {}    # 이름 → JPEG 바이트 (브라우저로 보낼 것)
        self.stamp = {}  # 이름 → 받은 시각
        self.history = collections.deque(maxlen=self.HISTORY_N)  # (시각, JPEG) — 사건 "직전" 장면
        self.history_t = 0.0

    def put(self, name, bgr):
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            return
        with self.lock:
            now = time.time()
            self.img[name] = bgr
            self.jpg[name] = buf.tobytes()
            self.stamp[name] = now
            # 인식 화면이 있으면 그것을, 없으면 원본을 0.5초마다 보관
            use = name == "result" or now - self.stamp.get("result", 0) > 1.0
            if use and now - self.history_t >= self.HISTORY_GAP:
                self.history.append((now, self.jpg[name]))
                self.history_t = now

    def best(self):
        """인식 결과 화면이 1초 안에 왔으면 그것, 아니면 원본 카메라"""
        with self.lock:
            now = time.time()
            for name in ("result", "raw"):
                if now - self.stamp.get(name, 0) < 1.0:
                    return name, self.img[name], self.jpg[name], self.stamp[name]
        return None, None, None, 0


frames = Frames()


# ───────────────────────────── 🦾 로봇팔 화면 · 신호 ─────────────────────────────
class ArmView:
    """팔 카메라 화면(jpeg 그대로)과 팔 ↔ 차 신호를 모아 둔다. 보기만 하고 차를 움직이지 않는다"""

    SAME_GAP = 1.5   # 팔은 같은 신호를 3번씩 보냄 → 이 시간 안의 같은 신호는 한 번으로

    def __init__(self):
        self.lock = threading.Lock()
        self.jpg, self.stamp = None, 0.0
        self.phase, self.phase_t = None, 0.0
        self.cmd, self.cmd_t = None, 0.0
        self.car_state, self.car_state_t = None, 0.0
        self.events = collections.deque(maxlen=30)   # (시각 글자, 종류, 내용)

    def _event(self, kind, text):
        self.events.append((time.strftime("%H:%M:%S"), kind, text))

    def put_jpg(self, data):
        with self.lock:
            self.jpg, self.stamp = bytes(data), time.time()

    def on_phase(self, text):
        with self.lock:
            if text != self.phase:
                self._event("phase", text)
            self.phase, self.phase_t = text, time.time()

    def on_cmd(self, text):
        now = time.time()
        with self.lock:
            if text != self.cmd or now - self.cmd_t > self.SAME_GAP:
                self._event("cmd", text)
                runner.add_log(f"[arm] 팔 → 차: {text}")   # 주행 로그 · 기록에도 남게
            self.cmd, self.cmd_t = text, now

    def on_car_state(self, text):
        with self.lock:
            if text != self.car_state:
                self._event("car", text)
            self.car_state, self.car_state_t = text, time.time()

    def latest(self):
        with self.lock:
            return self.jpg, self.stamp

    def status(self):
        now = time.time()
        age = lambda t: round(now - t, 1) if t else None
        with self.lock:
            return {"camera_age": age(self.stamp), "phase": self.phase, "phase_age": age(self.phase_t),
                    "cmd": self.cmd, "cmd_age": age(self.cmd_t),
                    "car_state": self.car_state, "car_state_age": age(self.car_state_t),
                    "events": list(self.events)[-12:]}


arm = ArmView()


class GateView:
    """🚦 관문(arm_gate) 이 보내는 상태를 모아 둔다. 보기만 한다.
    관문이 안 켜져 있으면 아무것도 안 옴 → 화면에 '관문 꺼짐' (팔 신호를 안 듣는 상태)"""

    def __init__(self):
        self.lock = threading.Lock()
        self.data, self.stamp = None, 0.0

    def put(self, text):
        try:
            data = json.loads(text)
        except ValueError:
            return
        with self.lock:
            self.data, self.stamp = data, time.time()

    def status(self):
        with self.lock:
            if self.data is None:
                return {"age": None}
            return {**self.data, "age": round(time.time() - self.stamp, 1)}


gate = GateView()


# ───────────────────────────── 🟦 깊이 카메라 거리 ─────────────────────────────
DEPTH_TOPIC = "/ascamera/camera_publisher/depth0/image_raw"     # 16UC1 (mm), 컬러와 위치 맞춤(registration) 켜짐
DEPTH_INFO_TOPIC = "/ascamera/camera_publisher/depth0/camera_info"
YOLO_TOPIC = "/yolov5_ros2/object_detect"                       # YOLO 결과 (self_driving 이 듣는 것과 같음)


def depth_measure(depth, box, img_size, info):
    """YOLO 상자(컬러 화면 좌표) 안 깊이 → 앞 · 오른쪽 거리(m).
    상자 가운데 절반만 써서 배경이 섞이는 것을 줄이고, 0(측정 실패)은 뺀 가운데 값을 쓴다."""
    h, w = depth.shape
    iw, ih = img_size
    sx, sy = w / float(iw or w), h / float(ih or h)
    x1, y1, x2, y2 = box
    x1, x2 = sorted((int(x1 * sx), int(x2 * sx)))
    y1, y2 = sorted((int(y1 * sy), int(y2 * sy)))
    mx, my = (x2 - x1) // 4, (y2 - y1) // 4
    x1, x2 = max(0, x1 + mx), min(w, x2 - mx)
    y1, y2 = max(0, y1 + my), min(h, y2 - my)
    if x2 <= x1 or y2 <= y1:
        return None
    part = depth[y1:y2, x1:x2]
    valid = part[part > 0]
    if valid.size < max(4, part.size // 10):   # 10% 도 안 재졌으면 믿지 않음
        return {"valid": round(valid.size / part.size, 2), "forward": None, "right": None}
    z = float(np.median(valid)) / 1000.0
    fx = info.get("fx") or 576.0
    cx = info.get("cx") or w / 2.0
    return {"valid": round(valid.size / part.size, 2), "forward": round(z, 3),
            "right": round(((x1 + x2) / 2.0 - cx) * z / fx, 3)}


class DepthView:
    """깊이 카메라 화면 + YOLO 상자 → 웹에 보일 물체별 거리.
    YOLO 결과는 사진보다 약 0.45초 늦게 오므로 그 시각의 깊이 화면을 골라 쓴다 (최근 약 1초 보관)."""

    YOLO_LAG = 0.45
    KEEP = 15            # 깊이 화면 보관 수 (15fps → 1초)
    SHOW_FOR = 1.5       # 이 초 안에 본 물체만 표시

    def __init__(self):
        self.lock = threading.Lock()
        self.frames = collections.deque(maxlen=self.KEEP)   # (받은 시각, w, h, bytes)
        self.info = {}
        self.items = []      # [{"cls","score","forward","right","valid"}]
        self.items_t = 0.0

    def put_depth(self, w, h, data, t=None):
        with self.lock:
            self.frames.append((t or time.time(), w, h, data))

    def put_info(self, fx, fy, cx, cy):
        self.info = {"fx": fx, "fy": fy, "cx": cx, "cy": cy}

    def _frame(self, t):
        with self.lock:
            if not self.frames:
                return None
            ft, w, h, data = min(self.frames, key=lambda f: abs(f[0] - t))
        return ft, np.frombuffer(data, dtype=np.uint16).reshape(h, w)

    def put_objects(self, objects, t=None):
        """objects: [(이름, 점수, (x1,y1,x2,y2), (화면 폭, 높이))]"""
        t = t or time.time()
        got = self._frame(t - self.YOLO_LAG)
        if got is None:
            return
        _, depth = got
        items = []
        for name, score, box, size in objects:
            m = depth_measure(depth, box, size, self.info)
            if m is not None:
                items.append({"cls": name, "score": round(float(score), 2), **m})
        items.sort(key=lambda i: (i["forward"] is None, i["forward"] or 0))
        self.items, self.items_t = items, t

    def status(self):
        now = time.time()
        with self.lock:
            last = self.frames[-1][0] if self.frames else None
        center = None
        if last is not None and now - last < 1.0:
            _, depth = self._frame(now)
            h, w = depth.shape
            center = depth_measure(depth, (w * 0.45, h * 0.45, w * 0.55, h * 0.55), (w, h), self.info)
        return {"age": round(now - last, 1) if last else None,
                "items": self.items if now - self.items_t < self.SHOW_FOR else [],
                "center": center["forward"] if center else None}


depth = DepthView()


# ───────────────────────────── 🅿️ ⑤ 주차 판단 (self_driving 로그에서 읽기) ─────────────────────────────
class ParkView:
    """self_driving 이 0.5초마다 찍는 '[P접근] ...' 줄과 '[ACT] 주차 자리 도착 ...' 줄을 읽어
    웹에 주차 판단을 숫자로 보인다 (자율주행 코드는 안 건드림).
      [P접근] path=.. cross_s=.. goal=.. sign_s=.. sign_goal=.. route_pose=(진행, 옆) ..
    sign_goal 이 있으면 P 깊이 기준, 없고 goal 이 있으면 횡단보도 기준, 둘 다 없으면 찾는 중."""

    NUM = r"(-?\d+(?:\.\d+)?(?:e-?\d+)?|None)"

    def __init__(self):
        self.reset()

    def reset(self):
        self.path = self.progress = self.sign_s = self.sign_goal = self.cross_s = self.cross_goal = None
        self.t = 0.0
        self.arrived = None   # {"text", "side_cm", "p_right"}

    def _get(self, line, key):
        m = re.search(rf"\b{key}={self.NUM}", line)
        return None if not m or m.group(1) == "None" else float(m.group(1))

    def on_line(self, line):
        if "[P접근] " in line:
            self.path = self._get(line, "path")
            self.sign_s, self.sign_goal = self._get(line, "sign_s"), self._get(line, "sign_goal")
            self.cross_s, self.cross_goal = self._get(line, "cross_s"), self._get(line, "goal")
            m = re.search(rf"route_pose=\({self.NUM}, {self.NUM}\)", line)
            self.progress = float(m.group(1)) if m and m.group(1) != "None" else None
            self.t = time.time()
        elif "[ACT] 주차 자리 도착" in line:
            text = line.split("[ACT] ", 1)[1].strip()
            side = re.search(r"옆걸음 (\d+)cm", text)
            right = re.search(r"P 옆 ([+-]?\d+(?:\.\d+)?)m", text)
            self.arrived = {"text": text, "side_cm": int(side.group(1)) if side else None,
                            "p_right": float(right.group(1)) if right else None}

    def status(self):
        live = time.time() - self.t < 3.0
        if not live and self.arrived is None:
            return None
        basis, goal = ("P 깊이", self.sign_goal) if self.sign_goal is not None else \
                      ("횡단보도", self.cross_goal) if self.cross_goal is not None else (None, None)
        remaining = (goal - self.progress) if goal is not None and self.progress is not None else None
        return {"live": live, "basis": basis,
                "remaining_cm": round(remaining * 100) if remaining is not None else None,
                "sign_m": round(self.sign_s, 2) if self.sign_s is not None else None,
                "path_m": round(self.path, 2) if self.path is not None else None,
                "arrived": self.arrived}


park = ParkView()


# ───────────────────────────── ROS 연결 ─────────────────────────────
class Ros:
    """ROS2 노드: 카메라 받기, 바퀴 멈춤 명령 보내기, 노드 목록 보기"""

    def __init__(self):
        import rclpy
        from cv_bridge import CvBridge
        from geometry_msgs.msg import Twist
        from rclpy.node import Node
        from sensor_msgs.msg import CompressedImage, Image
        from std_msgs.msg import String

        rclpy.init()
        self.rclpy = rclpy
        self.Twist = Twist
        self.bridge = CvBridge()
        self.node = Node("web_ui")
        self.cmd_pub = self.node.create_publisher(Twist, CMD_VEL, 1)
        self.node.create_subscription(Image, RESULT_TOPIC, lambda m: self.on_image("result", m), 1)
        self.node.create_subscription(Image, RAW_TOPIC, lambda m: self.on_image("raw", m), 1)
        # 🦾 로봇팔: 화면 · 단계 · 신호 (팔이 안 켜져 있으면 그냥 아무것도 안 옴)
        self.node.create_subscription(CompressedImage, ARM_VIEW_TOPIC, lambda m: arm.put_jpg(m.data), 1)
        self.node.create_subscription(String, ARM_PHASE_TOPIC, lambda m: arm.on_phase(m.data), 10)
        self.node.create_subscription(String, ARM_CMD_TOPIC, lambda m: arm.on_cmd(m.data), 10)
        self.node.create_subscription(String, CAR_STATE_TOPIC, lambda m: arm.on_car_state(m.data), 10)
        self.node.create_subscription(String, GATE_STATUS_TOPIC, lambda m: gate.put(m.data), 10)
        # 사건 기록용: 마지막 바퀴 명령, 바퀴로 계산한 위치(odom)
        self.last_cmd = None   # {"x","y","z"(회전),"age"}
        self.last_odom = None  # {"x","y","yaw_deg"}
        self.node.create_subscription(Twist, CMD_VEL, self.on_cmd, 10)
        try:
            from nav_msgs.msg import Odometry
            self.node.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, 10)
        except ImportError:
            pass
        # 🟦 깊이 카메라 거리: 깊이 화면 + YOLO 상자 (카메라 · YOLO 가 안 켜져 있으면 아무것도 안 옴)
        try:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import CameraInfo
            from interfaces.msg import ObjectsInfo
            self.node.create_subscription(Image, DEPTH_TOPIC, self.on_depth, qos_profile_sensor_data)
            self.node.create_subscription(CameraInfo, DEPTH_INFO_TOPIC, self.on_depth_info, qos_profile_sensor_data)
            self.node.create_subscription(ObjectsInfo, YOLO_TOPIC, self.on_objects, 5)
        except ImportError as e:
            print(f"[web_ui] 깊이 거리 표시 끔: {e}")
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def on_depth(self, msg):
        if msg.encoding.lower() in ("16uc1", "mono16"):
            depth.put_depth(msg.width, msg.height, bytes(msg.data))

    def on_depth_info(self, msg):
        if not depth.info:
            depth.put_info(msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_objects(self, msg):
        try:
            depth.put_objects([(o.class_name, o.score, tuple(o.box), (o.width or 640, o.height or 480))
                               for o in msg.objects])
        except Exception as e:  # 거리 계산이 틀려도 서버는 계속
            self.node.get_logger().warn(f"depth: {e}")

    def on_cmd(self, msg):
        self.last_cmd = {"x": round(msg.linear.x, 3), "y": round(msg.linear.y, 3),
                         "z": round(msg.angular.z, 3), "t": time.time()}

    def listen_board_button(self, callback):
        from ros_robot_controller_msgs.msg import ButtonState
        self.board_sub = self.node.create_subscription(
            ButtonState, '/ros_robot_controller/button', callback, 1)

    def on_odom(self, msg):
        import math
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.last_odom = {"x": round(p.x, 3), "y": round(p.y, 3), "yaw_deg": round(yaw, 1), "t": time.time()}

    def on_image(self, name, msg):
        try:
            frames.put(name, self.bridge.imgmsg_to_cv2(msg, "bgr8"))
        except Exception as e:  # 화면 하나 깨져도 서버는 계속
            self.node.get_logger().warn(f"image {name}: {e}")

    def send_zero(self):
        """바퀴에 '속도 0' 보내기 (여러 번 보내서 확실히)"""
        for _ in range(5):
            self.cmd_pub.publish(self.Twist())
            time.sleep(0.02)

    def node_names(self):
        return [n for n, _ns in self.node.get_node_names_and_namespaces()]

    def send_go(self, timeout=3.0):
        """미리 켜 둔 자율주행에 출발 신호 (/self_driving/set_running True) → (성공?, 설명)"""
        from std_srvs.srv import SetBool
        if getattr(self, "go_client", None) is None:
            self.go_client = self.node.create_client(SetBool, "/self_driving/set_running")
        if not self.go_client.wait_for_service(timeout_sec=timeout):
            return False, "자율주행 출발 신호 창구가 안 보임"
        future = self.go_client.call_async(SetBool.Request(data=True))
        end = time.time() + timeout
        while not future.done() and time.time() < end:
            time.sleep(0.02)
        if not future.done() or future.result() is None:
            return False, "출발 신호 대답 없음"
        return True, "출발 신호 보냄"

    def close(self):
        try:
            self.send_zero()
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


class FakeRos:
    """노트북 시험용: 움직이는 가짜 화면을 만든다"""

    def __init__(self):
        self.last_cmd = {"x": 0.1, "y": 0.0, "z": -0.45, "t": time.time()}  # 가짜 값
        self.last_odom = None
        threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        t = 0
        while True:
            if runner.running():  # 주행 기록 시험용: 원을 그리며 움직이는 가짜 위치
                a = t / 60
                self.last_odom = {"x": round(np.cos(a), 3), "y": round(np.sin(a), 3),
                                  "yaw_deg": round(np.degrees(a) % 360, 1), "t": time.time()}
                self.last_cmd = {"x": 0.12, "y": 0.0, "z": round(0.3 * np.sin(t / 20), 3), "t": time.time()}
            img = np.full((480, 640, 3), 40, np.uint8)
            x = int(320 + 200 * np.sin(t / 15))
            cv2.circle(img, (x, 240), 40, (0, 220, 255), -1)
            cv2.putText(img, "FAKE CAMERA " + time.strftime("%H:%M:%S"), (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
            frames.put("raw", img)
            if runner.running() and runner.mode in DRIVE_MODES:  # 자율주행 중이면 인식 화면도
                res = img.copy()
                cv2.rectangle(res, (x - 50, 190), (x + 50, 290), (0, 255, 0), 2)
                frames.put("result", res)
                # 가짜 깊이: 바닥은 멀수록(위로 갈수록) 깊게, 가짜 P 는 1.2m 에서 다가옴
                dz = np.tile(np.linspace(3000, 300, 480, dtype=np.uint16)[:, None], (1, 640))
                pz = int(1200 - (t % 150) * 6)
                dz[190:290, max(0, x - 50):x + 50] = max(250, pz)
                depth.put_depth(640, 480, dz.tobytes())
                if t % 7 == 0:
                    depth.put_objects([("park", 0.9, (x - 50, 190, x + 50, 290), (640, 480))],
                                      time.time() + DepthView.YOLO_LAG)
            if t % 3 == 0:
                self.fake_arm(t)
            t += 1
            time.sleep(1 / 15)

    # 노트북 시험용 가짜 팔: 차가 오고 → 멈추고 → 공 넣고 → 출발하는 흐름을 24초마다 되풀이
    FAKE_ARM = [(0, "phase", "watch"), (4, "cmd", "slow"), (6, "cmd", "stop"), (6, "car", "stopped"),
                (8, "phase", "read"), (10, "phase", "pick"), (14, "phase", "place"), (18, "phase", "report"),
                (18, "cmd", "go"), (18, "car", "moving"), (19, "phase", "leave")]

    def fake_arm(self, t):
        sec = (t / 15) % 24
        prev = getattr(self, "_arm_sec", -1.0)
        for at, kind, text in self.FAKE_ARM:
            if (prev < at <= sec) or (sec < prev and (at > prev or at <= sec)):   # 지난번 이후 지나간 일만
                {"phase": arm.on_phase, "cmd": arm.on_cmd, "car": arm.on_car_state}[kind](text)
        self._arm_sec = sec
        img = np.full((360, 480, 3), (60, 50, 40), np.uint8)
        x = int(-120 + sec * 30) if sec < 6 else (60 if sec < 18 else int(60 + (sec - 18) * 60))
        cv2.rectangle(img, (160, 60), (320, 300), (0, 200, 255), 2)                     # 정지 구역
        cv2.rectangle(img, (x, 140), (x + 140, 240), (200, 200, 200), -1)               # 차
        cv2.rectangle(img, (x + 40, 155), (x + 100, 225), (60, 60, 200), 2)             # 바구니
        cv2.putText(img, f"FAKE ARM {arm.phase}", (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        ok, buf = cv2.imencode(".jpg", img)
        if ok:
            arm.put_jpg(buf.tobytes())
        # 가짜 관문: '팔과 함께' 로 실행 중일 때만 (진짜처럼). 위 가짜 팔 신호에 맞춰 slow(4~6초) · stop(6~18초) · 그 밖은 통과
        if not (runner.running() and runner.mode == "arm"):
            return
        mode = "slow" if 4 <= sec < 6 else "hold" if 6 <= sec < 18 else "pass"
        since = {"slow": 4, "hold": 6}.get(mode)
        cmd_in = [0.15, 0.0, round(0.2 * np.sin(sec), 3)]
        out = [0.1, 0.0, round(cmd_in[2] * 0.1 / 0.15, 3)] if mode == "slow" else [0.0, 0.0, 0.0] if mode == "hold" else cmd_in
        gate.put(json.dumps({"mode": mode, "for": round(sec - since, 1) if since is not None else None,
                             "left": round((15 if mode == "slow" else 60) - (sec - since), 1) if since is not None else None,
                             "car_state": "stopped" if mode == "hold" and sec >= 6.3 else "moving",
                             "slow_speed": 0.1, "in": cmd_in, "out": out}))

    def send_zero(self):
        runner.add_log("[web_ui] 바퀴에 속도 0 보냄 (가짜)")

    def send_go(self, timeout=3.0):
        """가짜 출발 신호: 가짜 자율주행 프로그램의 입력에 한 줄 보냄"""
        try:
            runner.proc.stdin.write("go\n")
            runner.proc.stdin.flush()
            return True, "출발 신호 보냄 (가짜)"
        except (AttributeError, OSError):
            return False, "가짜 출발 신호 실패"

    def node_names(self):
        if not runner.running():
            return []
        if runner.mode in DRIVE_MODES:
            return ["odom_publisher", "self_driving", "yolov5_ros2"] + (["arm_gate"] if runner.mode == "arm" else [])
        return ["odom_publisher"]

    def close(self):
        pass


# ───────────────────────────── 자율주행 프로그램 켜고 끄기 ─────────────────────────────
class Runner:
    """ros2 launch self_driving ... 를 대신 켜고 끈다"""

    def __init__(self):
        self.proc = None
        self.mode = "drive"   # drive = 자율주행, arm = 팔과 함께 자율주행, capture = 촬영(카메라 + 게임패드)
        self.model = "-"      # 사건 기록용: 마지막으로 실행한 모델 · 옵션
        self.line_only = False
        self.extra = []       # 추가 설정 (launch 인자) 예: ["steer_limit:=0.1", "cross_stop_dist:=0.25"]
        self.stopping = False  # 정지 요청 뒤 꺼지면서 나오는 "process has died" 는 진짜 사고가 아님
        self.started = 0
        self.log = collections.deque(maxlen=400)  # 최근 로그 400줄
        self.acts = collections.deque(maxlen=60)  # 행동 한 줄 로그 ('[ACT] ...') → (시각, 내용)
        self.died = []                           # 실행 중 죽은 프로그램 이름
        self.lock = threading.Lock()
        # [우리 팀] 미리 켜 두고 출발 대기 (2026-11-16: 누른 뒤 10초 안에 출발)
        self.wait = False        # wait_start:=true 로 켰는지 (준비만 하고 출발 신호를 기다림)
        self.prepared = False    # self_driving 이 PREPARED_ACT 를 찍음 = 카메라 · 인식 준비 끝
        self.went = True         # 출발 신호를 보냈는지 (wait 가 아니면 처음부터 True)
        self.settings = None     # 이번 실행 설정 (같은 설정이면 다시 켜지 않고 바로 출발)
        self.press_t = None      # 시작을 누른 시각 → 실제 출발까지 걸린 시간 로그
        self.phase = ""          # 화면에 보여 줄 지금 단계 ('준비 중', '자이로 확인 중' …)

    PREPARED_ACT = "준비 완료 → 출발 신호 대기"   # self_driving.py 와 같은 글자
    DEPART_ACT = "초록불 → 출발"

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def waiting(self):
        """켜져 있지만 아직 출발 신호를 안 보낸 상태 (바퀴는 안 움직임)"""
        return self.running() and self.wait and not self.went

    def go(self):
        """출발 대기 중인 자율주행에 출발 신호 → (성공?, 설명)"""
        if not self.waiting():
            return False, "출발 대기 중인 주행이 없음"
        if not self.prepared:
            return False, "아직 준비 중"
        ok, why = ros.send_go()
        if ok:
            self.went = True
            rid = runlog.start(getattr(self, "version", ""))  # 주행 기록은 출발 신호부터
            why += f" · 주행 기록 {rid}"
        return ok, why

    def add_log(self, line):
        line = ANSI.sub("", line.rstrip())
        self.log.append(line)
        if "[ACT] " in line:  # self_driving 이 찍는 "지금 하는 행동" 줄
            act = (time.strftime("%H:%M:%S"), line.split("[ACT] ", 1)[1].strip())
            self.acts.append(act)
            runlog.note_act(act)  # 주행 기록에는 처음부터 끝까지 전부
            if act[1] == self.PREPARED_ACT:
                self.prepared = True
            elif self.DEPART_ACT in act[1] and self.press_t is not None:
                self.add_log(f"[시간] 누름 → 바퀴 출발 {time.time() - self.press_t:.1f}초")
                self.press_t = None
        if "[P접근] " in line or "[ACT] 주차 자리 도착" in line:   # 🅿️ ⑤ 주차 판단 숫자
            park.on_line(line)
        if "[YOLO판단] " in line:  # self_driving 이 YOLO 화면마다 찍는 판단 (무엇을 봤고 → 썼는지 / 왜 무시했는지)
            runlog.note_yolo((time.strftime("%H:%M:%S"), line.split("[YOLO판단] ", 1)[1].strip()))
        m = re.search(r"\[ERROR\] \[([^\]]+)\]: process has died", line)
        if m and not self.stopping and m.group(1) not in self.died:
            self.died.append(m.group(1))
        try:
            with open(LOG_PATH, "a", encoding="utf-8") as f:
                f.write(line + "\n")
        except OSError:
            pass

    # 추가 설정 한 개: 이름:=값  (이름은 영어 소문자·숫자·_, 값은 영어·숫자·. _ - 만 → 이상한 명령이 끼어들 수 없음)
    EXTRA_RE = re.compile(r"[a-z][a-z0-9_]{0,40}:=[A-Za-z0-9._-]{1,40}")
    EXTRA_BLOCKED = ("model", "only_line_follow", "speed")  # 위의 칸(모델 · 선만 따라가기 · 속도)으로 정하는 것

    @classmethod
    def parse_extra(cls, text):
        """'steer_limit:=0.1 cross_stop_dist:=0.25' → (인자 목록, 오류 문장 또는 None)"""
        items = str(text or "").replace(",", " ").split()
        if len(items) > 12:
            return [], "추가 설정은 12개까지예요"
        for it in items:
            if not cls.EXTRA_RE.fullmatch(it):
                return [], f"'{it}' 은 형식이 틀렸어요 (예: steer_limit:=0.1)"
            if it.split(":=")[0] in cls.EXTRA_BLOCKED:
                return [], f"'{it.split(':=')[0]}' 은 위의 칸에서 고르세요"
        return items, None

    def start(self, model, line_only, mode="drive", version="", extra="", speed=None,
              button_start=False, board_pressed=False, wait=False, settings=None):
        with self.lock:
            if self.running():
                return "이미 실행 중"
            if self.proc is not None and getattr(self, 'reader', None) is not None and self.reader.is_alive():
                return '이전 실행 종료 정리 중 → 잠시 뒤 버튼을 다시 누르세요'
            if standby is not None:
                why = standby.wait_ready(2)  # 노드 목록이 늦게 바뀌는 순간에 바로 거절하지 않게 잠깐 다시 확인
                if why:
                    return f'보드 통신 준비 안 됨 ({why}) → 잠시 뒤 다시 시작'
            extra_args, err = self.parse_extra(extra) if mode in DRIVE_MODES else ([], None)
            if err:
                return f"실행 안 함: {err}"
            # 실행 칸에서 고른 속도 → 추가 설정 맨 앞 speed:=값 (주행 기록 '추가 설정' 에도 남음). 0.1 은 기본이라 안 붙임
            try:
                spd = round(float(speed), 2) if speed not in (None, "") else 0.1
            except ValueError:
                return "실행 안 함: 속도는 숫자여야 해요"
            if not 0.05 <= spd <= 1.0:
                return "실행 안 함: 속도는 0.05 ~ 1.0 m/s"
            if mode in DRIVE_MODES and spd != 0.1:
                extra_args = [f"speed:={spd:g}"] + extra_args
            self.extra = extra_args
            self.stopping = False
            self.mode = mode
            self.model = MODELS.get(model, MODELS["custom"]) if mode in DRIVE_MODES else "-"
            self.line_only = bool(line_only) if mode in DRIVE_MODES else False
            wait = bool(wait) and mode in DRIVE_MODES
            if FAKE:
                cmd = [sys.executable, "-u", "-c",
                       f"import time, itertools, sys\nprint('[INFO] fake {mode} start')\n"
                       # 미리 켜기 시험: 준비 끝을 알리고 출발 신호(입력 한 줄)를 기다림
                       + (f"time.sleep(1)\nprint('[INFO] [self_driving]: [ACT] {self.PREPARED_ACT}')\n"
                          f"sys.stdin.readline()\nprint('[INFO] [self_driving]: [ACT] {self.DEPART_ACT}')\n"
                          if wait else "")
                       # 가짜 행동 로그 (행동 칸 시험용) + 숨겨질 숫자 줄
                       + "acts = ['차선 따라 주행', '빨간불 → 정지', '초록불 → 횡단보도 통과', '모서리 우회전',\n"
                         "        '횡단보도 정지 — 직진 표지판 (1초)', '노란선 놓침 → 정지']\n"
                         "for a in itertools.cycle(acts):\n"
                         "    print('[self_driving]: 352'); print('[INFO] [self_driving]: [ACT] ' + a); time.sleep(2)\n"
                         "    if a.startswith('노란선'):  # 🅿️ 가짜 ⑤ 주차: P 깊이로 자리 정하고 다가가서 옆걸음\n"
                         "        for i in range(8):\n"
                         "            p = 0.2 * i; sg = '1.48' if i >= 2 else 'None'; g = '1.22' if i >= 2 else 'None'\n"
                         "            print(f'[INFO] [self_driving]: [P접근] path={p:.2f} park_x=450 cross_y=0 cross_s=None goal=None '\n"
                         "                  f'sign_s={sg} sign_goal={g} mode=heading route_pose=({p}, 0.01) heading=0.0 failed=None')\n"
                         "            time.sleep(0.5)\n"
                         "        print('[INFO] [self_driving]: [ACT] 주차 자리 도착 (⑤ 1.22m, P 판 1.48m, 옆걸음 50cm (P 옆 +0.38m)) → 옆걸음 주차')\n"
                         "        time.sleep(3)"]
            elif mode == "capture":
                path = next((p for p in CAPTURE_LAUNCH if os.path.isfile(p)), None)
                if path is None:
                    return "capture_all.launch.py 가 없어요 (send_web_ui.cmd 로 다시 보내기)"
                cmd = ["ros2", "launch", path]
            elif button_start:
                # 전용 launch가 없으면 실패한다. 옛 코드로 자동 출발하는 우회 실행은 하지 않는다.
                cmd = ["ros2", "launch", "self_driving", "button_driving.launch.py"]
            elif board_pressed and mode == "arm":
                # 버튼 출발 + 팔 관문: 관문 launch 가 자율주행을 켜고, 버튼용 설정은 그대로 넘어감
                cmd = ["ros2", "launch", *ARM_LAUNCH, *BOARD_PRESSED_ARGS]
            elif board_pressed:
                cmd = ['ros2', 'launch', 'self_driving', 'board_pressed_driving.launch.py']
            else:
                # arm: 관문 launch 가 self_driving.launch.py 를 속도 명령만 관문으로 돌려서 켬. 인자는 그대로 넘어감
                pkg_launch = ARM_LAUNCH if mode == "arm" else ["self_driving", "self_driving.launch.py"]
                cmd = ["ros2", "launch", *pkg_launch,
                       f"model:={MODELS.get(model, MODELS['custom'])}",
                       f"only_line_follow:={'true' if line_only else 'false'}", *extra_args]
            if standby is not None and not FAKE and not board_pressed:
                cmd.append('start_controller:=false')
            if wait and not FAKE:
                cmd.append('wait_start:=true')  # 준비만 끝내고 서서 출발 신호를 기다림
            self.wait, self.prepared, self.went = wait, False, not wait
            self.settings = settings
            open(LOG_PATH, "w").close()  # 새 실행이면 로그 파일 비우기
            self.log.clear()
            self.acts.clear()
            park.reset()
            self.died = []
            self.add_log("$ " + " ".join(cmd if not FAKE else ["(fake)", *extra_args]))
            # start_new_session: 끌 때 launch 가 켠 프로그램들까지 한꺼번에 신호를 보내려고
            # PYTHONIOENCODING: 윈도우 노트북(--fake)에서 가짜 프로그램이 한글 · 기호를 cp949 로 찍다 죽지 않게
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         stdin=subprocess.PIPE if FAKE else None,
                                         text=True, bufsize=1, start_new_session=True,
                                         encoding="utf-8", errors="replace",
                                         env={**os.environ, "PYTHONIOENCODING": "utf-8"})
            self.started = time.time()
            # 자율주행이면 주행 기록 시작. 미리 켜기(wait)는 출발 신호를 보낼 때 시작 → 안 달린 준비는 기록 안 남김
            self.version = version
            rid = runlog.start(version) if mode in DRIVE_MODES and not wait else None
            self.reader = threading.Thread(target=self.read_output, args=(self.proc,), daemon=True)
            self.reader.start()
            if wait:
                return "출발 대기로 켜는 중 (준비되면 출발 신호를 기다림)"
            return f"실행 시작 · 주행 기록 {rid}" if rid else "실행 시작"

    def read_output(self, proc):
        for line in proc.stdout:
            self.add_log(line)
        code = proc.wait()
        self.add_log(f"[web_ui] 프로그램 끝남 (종료 코드 {code})")
        runlog.finish(code)  # 정지 버튼 · 긴급정지 · 스스로 끝남 모두 여기로 옴

    def stop(self):
        """Ctrl+C 와 같은 신호 → 15초 안 꺼지면 더 세게"""
        with self.lock:
            proc = self.proc
            if proc is None or proc.poll() is not None:
                return "실행 중 아님"
            self.add_log("[web_ui] 정지 요청")
            self.stopping = True
            steps = [(signal.SIGINT, 15), (signal.SIGTERM, 5)]
            if hasattr(signal, "SIGKILL"):  # 윈도우에는 SIGKILL 이 없음
                steps.append((signal.SIGKILL, 2))
            for sig, wait in steps:
                try:
                    if os.name == "nt":  # 노트북(윈도우) 시험용
                        proc.terminate()
                    else:
                        os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    proc.wait(wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
            return "정지 완료"


runner = Runner()


class BoardStandby:
    """보드 수신기를 유지하고 새 버튼 입력이 있을 때만 카메라·주행을 켠다."""
    def __init__(self):
        from self_driving.button_start import ButtonStart
        self.button = ButtonStart()
        self.button.ready = True
        self.lock = threading.RLock()
        self.worker = Runner()
        self.pending = False
        self.generation = 0
        self.closed = False
        self.driver_failed = False
        self.restarting = False            # 자이로 다시 보정하려고 보드 제어기를 다시 켜는 중
        self.verified_until = 0.0          # 재보정 성공 직후 노드 개수 재확인을 건너뛰는 시각
        self.revive_at = 0.0               # 죽은 제어기를 다시 켜 볼 시각
        self.calib_done = None             # 재보정 때 만드는 threading.Event (보정 줄을 받으면 set)
        self.bias = None                   # 마지막 자이로 보정값 (x, y, z) rad/s
        # 미리 켜기: 주행이 끝나면 AUTO_GAP 초 뒤 같은 설정으로 다시 켜서 출발 대기
        self.auto_at = float('inf')        # 다음 자동 준비 시각 (start() 에서 정함)
        self.auto_fail = 0                 # 출발도 못 하고 꺼진 준비 횟수 (AUTO_FAIL_MAX 이상이면 자동 준비 멈춤)
        self.was_running = False
        self.last_kwargs = None            # 마지막으로 준비한 설정 (웹에서 바꾼 설정 그대로 다시 준비)
        self.auto_enabled = True           # 웹 '미리 켜기' 스위치 (끄면 카메라 · 인식을 미리 켜 두지 않음)

    # 보드 제어기(controller.launch.py)의 imu_calib 가 켜질 때 2초 동안 찍는 줄
    CALIB_PATTERN = r"Gyro calibration complete! \(bias = \[([-0-9.eE]+), ([-0-9.eE]+), ([-0-9.eE]+)\]\)"
    # 보정이 잘 됐는지는 보정값(z) 숫자가 아니라 '보정 뒤 서 있는 1초 동안 실제 방향 변화' 로 판단한다.
    #   2026-11-16 01:44: z=-0.075 (평소 -0.004) 로 ±0.05 기준에 걸려 웹 실행이 거절됨. z 는 센서 쏠림값이라
    #   그 자체로는 틀린 게 아닐 수 있음 → 보정 뒤 실제로 돌지 않으면 합격 (GYRO_DRIFT_MAX)
    VERIFY_TRIES = 3   # 보정 뒤 방향 값이 아직 안 오면 1초씩 이만큼 다시 잼

    def start(self):
        self.start_driver()
        ros.listen_board_button(self.on_button)
        self.timer = ros.node.create_timer(0.2, self.monitor)
        self.auto_at = time.monotonic() + self.AUTO_GAP * 2  # 제어기가 뜰 시간을 조금 더 주고 미리 켬
        runner.add_log('[web_ui] 보드 Button1 상시 대기 → 카메라·인식을 미리 켜 두고, 누르면 바로 출발')

    def start_driver(self):
        """보드 제어기를 켠다. 켜질 때마다 자이로를 보정하고 그 값을 self.bias 에 남긴다."""
        cmd = ['ros2', 'launch', 'self_driving', 'board_button_controller.launch.py']
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, encoding='utf-8', errors='replace', start_new_session=True)
        self.worker.proc = proc
        def read_driver():
            for line in proc.stdout:
                line = line.rstrip()
                runner.add_log('[버튼 수신기] ' + line)
                m = re.search(self.CALIB_PATTERN, line)
                if m:
                    self.bias = tuple(float(v) for v in m.groups())
                    if self.calib_done is not None:
                        self.calib_done.set()
        threading.Thread(target=read_driver, daemon=True).start()

    def recalibrate(self, timeout=25):
        """주행 시작 전에 보드 제어기를 다시 켜서 자이로를 새로 보정한다 (버튼 · 웹 실행 모두).
        상시 제어기는 서비스가 켜질 때 한 번만 보정해서, 그때 차가 움직였으면 이후 주행이 전부 틀어졌다
        (2026-11-16: 서 있어도 방향이 초당 약 18° 돎 → ⑤ 직진 이탈). 돌려주는 값: (성공?, 설명)"""
        with self.lock:
            if self.closed:
                return False, '웹 서버를 끄는 중'
            # driver_failed 여도 진행: 제어기를 새로 켜는 일이라 그 자체로 복구가 된다
            if self.restarting:
                return False, '이미 자이로 보정 중'
            if runner.running() and not runner.waiting():  # 출발 대기(서 있음)는 괜찮음
                return False, '주행 중에는 다시 보정하지 않음'
            self.restarting = True
        try:
            ros.send_zero()
            runner.add_log('[자이로] 보드 제어기를 다시 켜서 보정 중 — 차를 건드리지 마세요')
            self.worker.stop()
            self.calib_done = threading.Event()
            self.bias = None
            self.start_driver()
            end = time.monotonic() + timeout
            if not self.calib_done.wait(timeout):
                return False, '자이로 보정 메시지를 못 받음 → 잠시 뒤 다시 시작'
            z = self.bias[2]
            while self.node_problem() is not None:  # 옛 노드가 사라지고 새 노드가 하나씩만 남을 때까지
                if time.monotonic() >= end:
                    return False, f'보드 제어기가 준비되지 않음 ({self.node_problem()}) → 잠시 뒤 다시 시작'
                time.sleep(0.2)
            with self.lock:
                self.driver_failed = False  # 새 제어기가 떴으니 예전 '고장' 표시는 지움
                self.verified_until = time.monotonic() + self.VERIFIED_SEC
            drift = None
            for _ in range(self.VERIFY_TRIES):   # 보정 뒤 서 있는 1초 동안 실제로 도는지
                drift = self.gyro_drift(self.GYRO_CHECK_SEC)
                if drift is not None:
                    break
            if drift is None:
                return False, f'보정 뒤 방향 값(odom)이 안 옴 (z={z:+.3f}) → 잠시 뒤 다시 시작'
            if drift > self.GYRO_DRIFT_MAX:
                return False, (f'보정 뒤에도 방향이 초당 {drift:.1f}° 돎 (z={z:+.3f}) '
                               '→ 차를 가만히 두고 다시 시작')
            return True, f'자이로 보정 완료 (z={z:+.3f}, 1초 동안 {drift:.1f}°/초)'
        finally:
            with self.lock:
                self.restarting = False

    VERIFIED_SEC = 5  # 재보정 직후 이 시간 동안은 노드 개수를 다시 세지 않음 (목록 반영이 늦어 2개로 보이는 순간 방지)
    REVIVE_GAP = 5    # 제어기가 죽으면 이 간격(초)으로 다시 켜 봄

    @staticmethod
    def node_problem():
        """보드 노드가 하나씩만 있으면 None, 아니면 이유 글"""
        names = ros.node_names()
        a, b = names.count('ros_robot_controller'), names.count('odom_publisher')
        if a == 1 and b == 1:
            return None
        return f'ros_robot_controller {a}개 · odom_publisher {b}개, 1개씩이어야 함'

    def not_ready_reason(self):
        """시작해도 되면 None, 아니면 사람이 읽을 이유"""
        if self.closed:
            return '웹 서버를 끄는 중'
        if self.restarting:
            return '자이로 보정 중'
        if self.driver_failed or not self.worker.running():
            return '보드 제어기 꺼짐 → 자동으로 다시 켜는 중'
        if time.monotonic() < getattr(self, 'verified_until', 0):
            return None
        return self.node_problem()

    def ready(self):
        return self.not_ready_reason() is None

    def wait_ready(self, timeout):
        """timeout 초 안에 준비되면 None, 아니면 마지막 이유"""
        end = time.monotonic() + timeout
        while True:
            why = self.not_ready_reason()
            if why is None or time.monotonic() >= end:
                return why
            time.sleep(0.2)

    def cancel_pending(self):
        with self.lock:
            self.generation += 1

    STOP_BUTTON_ID = 2  # 보드 Button2 = 정지 (Button1 = 시작)

    def on_button(self, msg):
        if msg.id == self.STOP_BUTTON_ID and msg.state in (1, 2):  # 짧게 · 길게 누름 모두
            self.stop_by_button()
            return
        with self.lock:
            busy = runner.running() and not runner.waiting()  # 출발 대기 중이면 Button1 = 출발
            if (not self.ready() or self.pending
                    or not self.button.accept(msg.id, msg.state, time.monotonic(), busy)):
                return
        self.request(self.board_kwargs(), go=True, source='Button1')

    # ── 미리 켜 두고 출발 대기 → 누르면 바로 출발 (2026-11-16: 누른 뒤 10초 안에 출발, 초록불 기준) ──
    AUTO_GAP = 3            # 주행이 끝나고 이 초 뒤 자동으로 다시 준비 (차를 출발 자리로 옮기는 동안)
    AUTO_FAIL_MAX = 2       # 출발도 못 하고 준비가 이만큼 꺼지면 자동 준비 멈춤 (계속 켰다 꺼지는 것 방지)
    PREPARE_TIMEOUT = 60    # 카메라 · 인식 준비를 기다리는 최대 시간(초). 보통 약 10초
    GYRO_CHECK_SEC = 1.0    # 출발 직전 서 있는 동안 방향 변화를 재는 시간
    GYRO_DRIFT_MAX = 1.5    # °/초. 이보다 크면 자이로가 틀어진 것 → 다시 보정 (정상 ≈ 0, 11-16 오전 ≈ 18)

    @staticmethod
    def board_kwargs():
        """보드 Button1 = 대회 설정. 바꾸면 board_pressed_driving.launch.py · BOARD_PRESSED_ARGS 도 같이"""
        # 관문이 설치돼 있으면 항상 팔과 함께 (팔 신호가 없으면 관문은 그냥 통과라 혼자 달려도 같음)
        mode = 'arm' if arm_gate_installed() else 'drive'
        # 속도 0.6 = 웹에서 확정한 값 (2026-11-16 06:47 웹 0.6 · 36.94초 완주, 사용자: 대회 0.6).
        #   나머지(모서리 0.3 · pid · 감속 등)는 self_driving.launch.py 기본값에 넣어 둠 → 추가 설정 없이 같음
        return dict(model='custom', line_only=False, mode=mode, version='board-button',
                    speed=0.6, board_pressed=True)

    @staticmethod
    def settings_key(kwargs):
        """같은 설정인지 비교하는 열쇠 (버전 이름은 빼고)"""
        return tuple(sorted((k, str(v)) for k, v in kwargs.items() if k != 'version'))

    def request(self, kwargs, go, source):
        """버튼 · 웹 · 자동 준비가 모두 여기로: 따로 일꾼을 띄우고 바로 돌아감 → (받음?, 설명)"""
        with self.lock:
            if self.pending:
                return False, '이미 시작 처리 중'
            if runner.running() and not runner.waiting():
                return False, '이미 주행 중'
            self.pending = True
            token = self.generation
        if source != '자동 준비':
            self.auto_fail = 0  # 사람이 누르면 자동 준비를 다시 허락
        if go:
            runner.press_t = time.time()
        threading.Thread(target=self._run, args=(kwargs, go, source, token), daemon=True).start()
        return True, '출발 준비 중… 차를 건드리지 마세요' if go else '미리 켜는 중…'

    def _run(self, kwargs, go, source, token):
        try:
            ok, why = self.sequence(kwargs, go, token)
        except Exception as e:  # 일꾼이 죽어도 버튼 대기는 계속
            ok, why = False, f'오류: {e}'
        finally:
            with self.lock:
                self.pending = False
            runner.phase = ''
        runner.add_log(f'[{source}] {"" if ok else "실행 안 함: "}{why}')
        if source != '자동 준비' or not ok:
            runner.last_start = f"{source} 결과 ({time.strftime('%H:%M:%S')}): {'' if ok else '실행 안 함: '}{why}"
        if not ok and go:
            runner.press_t = None

    def sequence(self, kwargs, go, token):
        """① 미리 켜져 있지 않으면 켜기 ② 준비 끝 기다리기 ③ 자이로 1초 확인(틀어졌으면 다시 보정) ④ 출발 신호"""
        t0 = time.monotonic()
        key = self.settings_key(kwargs)
        cancelled = lambda: token != self.generation or self.closed
        if runner.waiting() and runner.settings != key:  # 웹에서 다른 설정으로 시작 → 그 설정으로 다시 준비
            runner.phase = '설정이 달라 다시 준비하는 중'
            runner.stop()
            reader = getattr(runner, 'reader', None)
            if reader is not None:
                reader.join(5)  # 끝난 기록 정리가 끝나야 새로 켤 수 있음
        if not runner.waiting():
            if runner.running():
                return False, '이미 주행 중'
            runner.phase = '준비 중: 카메라 · 인식 켜는 중 (약 10초)'
            msg = runner.start(**kwargs, wait=True, settings=key)
            if not runner.running():
                return False, msg
            self.last_kwargs = dict(kwargs)
            if kwargs.get('mode') == 'drive' and kwargs.get('board_pressed'):
                runner.add_log('[경고] 관문(arm_gate) 없음 → 팔 신호 안 듣고 자율주행만 '
                               '(colcon build --packages-select self_driving arm_gate)')
        end = time.monotonic() + self.PREPARE_TIMEOUT
        while not runner.prepared:
            if cancelled():
                return False, '취소됨'
            if not runner.running():
                return False, '준비하다가 자율주행 프로그램이 꺼짐 (로그 확인)'
            if time.monotonic() > end:
                return False, f'{self.PREPARE_TIMEOUT}초 안에 준비가 안 끝남 (로그 확인)'
            time.sleep(0.1)
        if not go:
            return True, f'출발 대기 ({time.monotonic() - t0:.0f}초 걸림) → Button1 또는 ▶ 실행'
        runner.phase = '자이로 확인 중 (1초) — 차를 건드리지 마세요'
        drift = self.gyro_drift(self.GYRO_CHECK_SEC)
        if drift is not None and drift <= self.GYRO_DRIFT_MAX:
            gyro = f'자이로 정상 ({drift:.1f}°/초)'
        else:
            runner.phase = '자이로 보정 중 — 차를 건드리지 마세요'
            ok, why = self.recalibrate()
            if not ok:
                return False, why
            gyro = ('방향 값 못 받음' if drift is None else f'자이로 틀어짐 {drift:.1f}°/초') + f' → {why}'
        if cancelled():
            return False, '취소됨'
        ok, why = runner.go()
        runner.add_log(f'[시간] 누름 → 출발 신호 {time.monotonic() - t0:.1f}초 · {gyro}')
        return ok, f'{why} ({time.monotonic() - t0:.1f}초 · {gyro}) → 신호등 확인 후 출발'

    @staticmethod
    def gyro_drift(sec):
        """서 있는 동안 sec 초 사이 방향(odom yaw) 변화 → °/초. 새 값이 안 오면 None"""
        a = ros.last_odom
        time.sleep(sec)
        b = ros.last_odom
        if not a or not b or b['t'] - a['t'] < sec * 0.5:
            return None
        d = (b['yaw_deg'] - a['yaw_deg'] + 180) % 360 - 180
        return abs(d) / (b['t'] - a['t'])

    def stop_by_button(self):
        """Button2: 웹 ⛔ 긴급정지와 같은 순서. 주차 완료 뒤 · 중간 실패 뒤 다음 기회를 위해 끈다.
        보드 준비 상태와 상관없이 항상 받는다 (멈추는 쪽은 막지 않음)."""
        self.cancel_pending()  # 막 눌린 Button1 시작도 취소
        if not runner.running():
            ros.send_zero()
            return
        runlog.set_reason('보드 Button2 정지')
        runner.add_log('[보드 Button2] 정지 → 끝나면 Button1 로 다시 시작')
        ros.send_zero()  # 먼저 바퀴부터 멈춤
        threading.Thread(target=lambda: (runner.stop(), ros.send_zero()), daemon=True).start()

    def monitor(self):
        # 잠금 안에서 확인: '재보정 중 아님' 을 본 직후 재보정이 제어기를 끄면 그걸 고장으로 착각하던 문제 방지
        with self.lock:
            if self.closed or self.restarting:  # 보정하려고 제어기를 다시 켜는 중엔 '고장' 으로 보지 않음
                return
            if not self.worker.running() and not self.driver_failed:
                self.driver_failed = True
                self.revive_at = time.monotonic() + self.REVIVE_GAP
                self.generation += 1  # 대기 중인 Button1 시작 취소
                ros.send_zero()
                runner.add_log('[오류] 버튼 수신기 종료 → 주행 정지, '
                               f'{self.REVIVE_GAP}초 뒤 자동으로 다시 켬 (차를 건드리지 마세요)')
                threading.Thread(target=runner.stop, daemon=True).start()
                return
            if (self.driver_failed and not runner.running()
                    and time.monotonic() >= getattr(self, 'revive_at', 0)):
                # 버튼 신호도 이 제어기를 통해 오므로, 죽은 채 두면 대회 중 버튼으로는 복구할 수 없다
                self.revive_at = time.monotonic() + self.REVIVE_GAP * 4  # 다시 켜는 동안 또 부르지 않게
                threading.Thread(target=self.revive, daemon=True).start()
                return
        if not runner.running() and not self.pending:
            ros.send_zero()
        self.auto_prepare()

    def auto_prepare(self):
        """주행이 끝나면 AUTO_GAP 초 뒤 같은 설정으로 다시 켜서 출발 대기 (다음 기회를 10초 안에 출발)"""
        running = runner.running()
        now = time.monotonic()
        if self.was_running and not running:          # 방금 끝남
            if runner.went or runner.stopping:
                self.auto_fail = 0
            else:
                self.auto_fail += 1                    # 출발도 못 하고 스스로 꺼짐
                if self.auto_fail == self.AUTO_FAIL_MAX:
                    runner.add_log('[자동 준비] 준비가 계속 꺼져서 멈춤 → Button1 이나 ▶ 실행으로 다시')
            self.auto_at = now + self.AUTO_GAP
        self.was_running = running
        if (not self.auto_enabled or running or self.pending or now < self.auto_at
                or self.auto_fail >= self.AUTO_FAIL_MAX or runner.mode not in DRIVE_MODES or not self.ready()):
            return
        self.auto_at = float('inf')  # 다음 '끝남' 까지 다시 부르지 않음
        self.request(self.last_kwargs or self.board_kwargs(), go=False, source='자동 준비')

    def set_auto(self, on):
        """웹 '미리 켜기' 스위치. 끄면 대기 중인 카메라 · 인식 · 자율주행을 끄고 다시 켜지 않음
        (버튼 · 웹 실행은 그대로 됨, 누를 때 켜기부터 해서 약 15초). 켜면 곧 다시 미리 켬"""
        with self.lock:
            self.auto_enabled = bool(on)
            self.auto_fail = 0
            self.auto_at = time.monotonic() if on else float('inf')
            if not on:
                self.generation += 1               # 막 시작한 자동 준비도 취소
        if not on and runner.waiting():            # 달리는 중이면 건드리지 않음, 서서 기다리는 것만 끔
            runlog.set_reason('미리 켜기 끔')
            threading.Thread(target=runner.stop, daemon=True).start()
        runner.add_log(f"[미리 켜기] {'켬 → 곧 출발 대기로 켬' if on else '끔 → 카메라 · 인식 끔 (누르면 켜기부터)'}")
        return '미리 켜기 켬' if on else '미리 켜기 끔'

    def revive(self):
        """죽은 보드 제어기를 다시 켠다 (= 자이로 재보정). 실패하면 monitor 가 잠시 뒤 다시 부름."""
        runner.add_log('[복구] 보드 제어기 다시 켜는 중')
        ok, why = self.recalibrate()
        runner.add_log(f"[복구] {'성공 → Button1 사용 가능' if ok else '실패'} · {why}")
        if not ok:
            with self.lock:
                self.driver_failed = True  # 아직 복구 안 됨 → 다음 시도까지 시작 막기
                self.revive_at = time.monotonic() + self.REVIVE_GAP

    def close(self):
        self.closed = True
        self.cancel_pending()
        if hasattr(self, 'timer'):
            self.timer.cancel()
        self.worker.stop()


# ───────────────────────────── 녹화 ─────────────────────────────
class Recorder:
    """보이는 화면을 초당 15장씩 mp4 로 저장"""
    FPS = 15

    def __init__(self):
        self.on = False
        self.path = None
        self.started = 0

    def start(self):
        if self.on:
            return "이미 녹화 중"
        os.makedirs(REC_DIR, exist_ok=True)
        name = datetime.datetime.now().strftime("drive_%Y%m%d_%H%M%S.mp4")
        self.path = os.path.join(REC_DIR, name)
        self.on = True
        self.started = time.time()
        threading.Thread(target=self.loop, daemon=True).start()
        return f"녹화 시작: {name}"

    def loop(self):
        writer = None
        next_t = time.time()
        while self.on:
            _, img, _, _ = frames.best()
            if img is not None:
                if writer is None:
                    h, w = img.shape[:2]
                    writer = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"mp4v"),
                                             self.FPS, (w, h))
                    size = (w, h)
                if (img.shape[1], img.shape[0]) != size:
                    img = cv2.resize(img, size)
                writer.write(img)
            next_t += 1 / self.FPS
            time.sleep(max(0, next_t - time.time()))
        if writer is not None:
            writer.release()

    def stop(self):
        if not self.on:
            return "녹화 중 아님"
        self.on = False
        time.sleep(0.3)  # 마지막 장면 저장 기다리기
        return f"녹화 저장: {os.path.basename(self.path)}"

    @staticmethod
    def files():
        if not os.path.isdir(REC_DIR):
            return []
        out = []
        for name in sorted(os.listdir(REC_DIR), reverse=True):
            if name.endswith(".mp4"):
                size = os.path.getsize(os.path.join(REC_DIR, name))
                out.append({"name": name, "mb": round(size / 1e6, 1)})
        return out[:20]


recorder = Recorder()


# ───────────────────────────── 학습용 사진 찍기 ─────────────────────────────
class PhotoTaker:
    """원본 카메라(그림 없는 화면)를 jpg 로 저장. 이름 = 라벨_0001.jpg
    자동 촬영은 흐린 사진 · 직전과 거의 같은 사진을 건너뛴다 (capture.py 와 같은 규칙)"""
    BURST_N, BURST_GAP = 10, 0.2   # 연속: 10장, 0.2초 간격
    AUTO_GAP = 0.5                 # 자동: 0.5초마다
    BLUR_MIN = 60.0                # 선명도 점수가 이보다 낮으면 흐림 → 건너뜀
    SAME_MAX = 4.0                 # 직전 사진과 차이가 이보다 작으면 같은 장면 → 건너뜀

    def __init__(self):
        self.lock = threading.Lock()
        self.label = "course"
        self.auto = False
        self.busy = False          # 연속 촬영 중
        self.last_small = None     # 직전 저장 사진 (작게 줄인 흑백)
        self.last_name = ""
        self.skipped = 0

    @staticmethod
    def raw():
        with frames.lock:
            fresh = time.time() - frames.stamp.get("raw", 0) < 1.0
            return frames.img["raw"].copy() if fresh else None

    @staticmethod
    def next_index(label):
        n = 0
        if os.path.isdir(PHOTO_DIR):
            for name in os.listdir(PHOTO_DIR):
                m = re.fullmatch(rf"{re.escape(label)}_(\d+)\.jpg", name)
                if m:
                    n = max(n, int(m.group(1)))
        return n + 1

    def save(self, img, check):
        """check=True 면 흐림 · 같은 장면 검사. 저장하면 True"""
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        small = cv2.resize(gray, (80, 60)).astype(np.float32)
        if check:
            if cv2.Laplacian(gray, cv2.CV_64F).var() < self.BLUR_MIN:
                self.skipped += 1
                return False
            if self.last_small is not None and np.abs(small - self.last_small).mean() < self.SAME_MAX:
                self.skipped += 1
                return False
        with self.lock:
            os.makedirs(PHOTO_DIR, exist_ok=True)
            name = f"{self.label}_{self.next_index(self.label):04d}.jpg"
            # cv2.imwrite 는 한글 경로에서 조용히 실패 → jpg 로 바꾼 뒤 파이썬으로 직접 쓰기
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if not ok:
                return False
            with open(os.path.join(PHOTO_DIR, name), "wb") as f:
                f.write(buf.tobytes())
            self.last_small = small
            self.last_name = name
        return True

    def one(self):
        img = self.raw()
        if img is None:
            return "카메라 화면이 없어요 (▶ 촬영 모드 켜기)"
        self.save(img, check=False)
        return f"저장: {self.last_name}"

    def burst(self):
        if self.busy:
            return "연속 촬영 중..."
        if self.raw() is None:
            return "카메라 화면이 없어요 (▶ 촬영 모드 켜기)"

        def run():
            self.busy = True
            for _ in range(self.BURST_N):
                img = self.raw()
                if img is not None:
                    self.save(img, check=False)
                time.sleep(self.BURST_GAP)
            self.busy = False
        threading.Thread(target=run, daemon=True).start()
        return f"{self.BURST_N}장 연속 촬영"

    def toggle_auto(self):
        self.auto = not self.auto
        if self.auto:
            self.skipped = 0
            threading.Thread(target=self.auto_loop, daemon=True).start()
            return f"자동 촬영 켬 ({self.AUTO_GAP}초마다, 흐림 · 같은 장면 건너뜀)"
        return "자동 촬영 끔"

    def auto_loop(self):
        while self.auto:
            img = self.raw()
            if img is not None:
                self.save(img, check=True)
            time.sleep(self.AUTO_GAP)

    @staticmethod
    def counts():
        out = {}
        if os.path.isdir(PHOTO_DIR):
            for name in os.listdir(PHOTO_DIR):
                m = re.fullmatch(r"(.+)_\d+\.jpg", name)
                if m:
                    out[m.group(1)] = out.get(m.group(1), 0) + 1
        return out

    @staticmethod
    def zip_path():
        """사진 전체를 zip 하나로 묶기 (내려받기용)"""
        import zipfile
        path = os.path.join(HERE, "photos_download.zip")
        with zipfile.ZipFile(path, "w", zipfile.ZIP_STORED) as z:  # jpg 는 이미 압축돼 있어서 STORED
            if os.path.isdir(PHOTO_DIR):
                for name in sorted(os.listdir(PHOTO_DIR)):
                    if name.endswith(".jpg"):
                        z.write(os.path.join(PHOTO_DIR, name), name)
        return path


photos = PhotoTaker()
ros = None  # main() 에서 Ros 또는 FakeRos 로 채움


# ───────────────────────────── 사건 기록 ─────────────────────────────
class IssueLog:
    """문제가 생긴 순간을 한 묶음으로 저장 → Claude 와 같이 원인 찾기
    issues/<날짜_시각>/ 안에:
      report.json · report.md (위치 · 종류 · 메모 · 상태 · 바퀴 명령 · 로그 요약)
      now.jpg (지금 화면), raw.jpg (원본 카메라), before_6.0s.jpg … (직전 장면), log.txt (최근 로그)"""

    KINDS = ["안 멈춤", "두 번/엉뚱하게 멈춤", "차선 벗어남", "모서리 회전 이상",
             "표지판·신호 인식 못함", "출발 안 함/멈춰 버림", "기타"]
    # 날짜_시각 뒤에 종류·위치(한글·영어·숫자·_·-)만 허용 → '.' '/' 가 없어서 다른 폴더로 못 나감
    ID_RE = re.compile(r"\d{8}_\d{6}[0-9A-Za-z가-힣_-]{0,80}")

    @staticmethod
    def course():
        for p in COURSE_FILES:
            if os.path.isfile(p):
                with open(p, encoding="utf-8") as f:
                    return json.load(f)
        return {}

    @staticmethod
    def write_jpg(path, data):
        with open(path, "wb") as f:   # cv2.imwrite 는 한글 경로에서 실패하므로 직접 쓰기
            f.write(data)

    def save(self, data):
        kind = str(data.get("kind") or "기타")[:40]
        memo = str(data.get("memo") or "")[:500]
        w = data.get("where") or {}
        where = None
        if isinstance(w, dict) and "x" in w and "y" in w:
            try:
                where = {"x": round(float(w["x"])), "y": round(float(w["y"])),
                         "label": str(w.get("label", ""))[:80]}
            except (TypeError, ValueError):
                where = None
        now = datetime.datetime.now()
        # 폴더 이름: 날짜_시각_종류_위치  예) 20261110_012656_두-번-엉뚱하게-멈춤_왼쪽-길-2번-근처
        #   날짜를 앞에 둬야 이름순 = 시간순. 한글·영어·숫자 말고는 '-' 로 바꿔서 경로 조작(../) 불가
        def tidy(s):
            return re.sub(r"[^0-9A-Za-z가-힣]+", "-", s).strip("-")[:30]
        parts = [now.strftime("%Y%m%d_%H%M%S"), tidy(kind), tidy(where["label"]) if where else ""]
        iid = "_".join(p for p in parts if p)
        folder = os.path.join(ISSUE_DIR, iid)
        n = 2
        while os.path.exists(folder):
            folder = os.path.join(ISSUE_DIR, f"{iid}_{n}")
            n += 1
        iid = os.path.basename(folder)
        os.makedirs(folder)

        images = []
        with frames.lock:
            hist = list(frames.history)
            raw = frames.jpg.get("raw")
        src, _, jpg, _ = frames.best()
        if jpg is not None:
            self.write_jpg(os.path.join(folder, "now.jpg"), jpg)
            images.append("now.jpg")
        if raw is not None and src == "result":
            self.write_jpg(os.path.join(folder, "raw.jpg"), raw)
            images.append("raw.jpg")
        t_now = time.time()
        for t, h in hist[:-1]:   # 마지막 것은 now 와 거의 같음
            name = f"before_{t_now - t:.1f}s.jpg"
            self.write_jpg(os.path.join(folder, name), h)
            images.append(name)

        lines = list(runner.log)[-200:]
        with open(os.path.join(folder, "log.txt"), "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")

        st = status()
        cmd = getattr(ros, "last_cmd", None)
        odom = getattr(ros, "last_odom", None)
        report = {
            "id": iid, "time": now.strftime("%Y-%m-%d %H:%M:%S"), "kind": kind, "memo": memo, "where": where,
            "running": st["running"], "mode": st["mode"], "uptime_s": st["uptime"],
            "model": runner.model, "line_only": runner.line_only, "extra": " ".join(runner.extra),
            "rrc": st["rrc"], "nodes": {k: v["count"] for k, v in st["nodes"].items()},
            "died": st["died"], "camera": st["camera"],
            "last_cmd": None if cmd is None else {**{k: cmd[k] for k in ("x", "y", "z")},
                                                  "age_s": round(t_now - cmd["t"], 1)},
            "odom": None if odom is None else {k: odom[k] for k in ("x", "y", "yaw_deg")},
            "images": images,
            "log_tail": [l for l in lines if "ERROR" in l or "WARN" in l or "crosswalk" in l][-15:],
            "acts": [f"{t} {a}" for t, a in list(runner.acts)[-15:]],  # 그때까지 차가 한 행동
            "run": runlog.current_id(),  # 어느 주행 기록 중에 생긴 사건인지
        }
        with open(os.path.join(folder, "report.json"), "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        with open(os.path.join(folder, "report.md"), "w", encoding="utf-8") as f:
            f.write(self.markdown(report, lines))
        return iid

    @staticmethod
    def markdown(r, lines=None):
        w = r.get("where")
        where = f"{w['label']} (지도 x={w['x']}, y={w['y']})" if w else "지도 위치 안 고름"
        cmd = r.get("last_cmd")
        cmd_s = (f"앞 {cmd['x']} m/s · 옆 {cmd['y']} m/s · 회전 {cmd['z']} rad/s ({cmd['age_s']}초 전)"
                 if cmd else "없음")
        nodes = ", ".join(f"{k} {v}개" for k, v in r["nodes"].items()) or "-"
        out = [f"# 사건 기록 {r['id']}", "",
               f"- 시각: {r['time']}",
               f"- 종류: **{r['kind']}**",
               f"- 위치: {where}",
               f"- 메모: {r['memo'] or '-'}",
               f"- 실행: {'실행 중' if r['running'] else '꺼짐'} · 모드 {r['mode']} · 모델 {r['model']}"
               f"{' · 선만 따라가기' if r['line_only'] else ''} · {r['uptime_s']}초째",
               f"- 추가 설정: {r.get('extra') or '없음 (기본값)'}",
               f"- 바퀴 보드 /dev/rrc: {'연결됨' if r['rrc'] else '없음'} · 노드: {nodes}",
               f"- 죽은 프로그램: {', '.join(r['died']) or '없음'}",
               f"- 마지막 바퀴 명령: {cmd_s}",
               f"- odom 위치: {r['odom'] or '없음'}",
               f"- 주행 기록: {r.get('run') or '없음'}",
               f"- 사진: {', '.join(r['images']) or '없음'}"]
        if r.get("acts"):
            out += ["", "## 차가 한 행동 (최근 15개, 아래가 마지막)", *[f"- {a}" for a in r["acts"]]]
        if r.get("log_tail"):
            out += ["", "## 눈여겨볼 로그 (ERROR · WARN · crosswalk)", "```", *r["log_tail"], "```"]
        if lines:
            out += ["", "## 최근 로그 40줄", "```", *lines[-40:], "```"]
        return "\n".join(out) + "\n"

    def list(self):
        out = []
        if os.path.isdir(ISSUE_DIR):
            for iid in sorted(os.listdir(ISSUE_DIR), reverse=True)[:30]:
                p = os.path.join(ISSUE_DIR, iid, "report.json")
                if self.ID_RE.fullmatch(iid) and os.path.isfile(p):
                    with open(p, encoding="utf-8") as f:
                        r = json.load(f)
                    out.append({k: r.get(k) for k in ("id", "time", "kind", "memo", "where", "images")})
        return out

    def md_text(self, iid):
        folder = self.folder(iid)
        if folder is None:
            return None
        with open(os.path.join(folder, "report.md"), encoding="utf-8") as f:
            return f.read()

    def folder(self, iid):
        """경로 조작(../) 막기: 이름 규칙에 맞는 폴더만"""
        if not self.ID_RE.fullmatch(iid or ""):
            return None
        folder = os.path.join(ISSUE_DIR, iid)
        return folder if os.path.isdir(folder) else None

    def clear(self):
        """사건 기록 전부 지우기 (이름 규칙에 맞는 폴더만 → 다른 파일은 건드리지 않음)"""
        import shutil
        n = 0
        if os.path.isdir(ISSUE_DIR):
            for iid in os.listdir(ISSUE_DIR):
                folder = self.folder(iid)
                if folder:
                    shutil.rmtree(folder, ignore_errors=True)
                    n += 1
        return n

    def zip_path(self):
        import zipfile
        path = os.path.join(HERE, "issues_download.zip")
        with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
            if os.path.isdir(ISSUE_DIR):
                for iid in sorted(os.listdir(ISSUE_DIR)):
                    folder = self.folder(iid)
                    if folder:
                        for name in sorted(os.listdir(folder)):
                            z.write(os.path.join(folder, name), f"{iid}/{name}")
        return path


issues = IssueLog()


# ───────────────────────────── 주행 기록 (▶ 실행 ~ 끝날 때까지 한 묶음) ─────────────────────────────
class RunLog:
    """자율주행을 ▶ 실행해서 끝날 때까지(정지 · 긴급정지 · 스스로 끝남)를 한 묶음으로 저장 → 주행끼리 비교
    runs/<날짜_시각_버전>/ 안에:
      summary.md  사람이 읽는 요약 (버전 · 모델 파일 · 걸린 시간 · 이동 거리 · 행동 횟수 · 행동 순서 · 사건 기록)
      meta.json   같은 내용을 프로그램용으로
      track.csv   0.5초마다: 경과 초, odom 위치(x, y, 방향), 바퀴 명령(앞, 옆, 회전), 그때 행동
      acts.txt    처음부터 끝까지 행동 한 줄 로그 ([ACT])
      yolo.txt    YOLO 화면마다 판단 ([YOLO판단]: 무엇을 봤고 → 썼는지 / 왜 무시했는지)
      log.txt     실행 로그 전체"""

    # 날짜_시각 뒤에 버전(한글·영어·숫자·_·-)만 허용 → '.' '/' 가 없어서 다른 폴더로 못 나감
    ID_RE = re.compile(r"\d{8}_\d{6}[0-9A-Za-z가-힣_-]{0,60}")
    GAP = 0.5  # track.csv 간격(초)

    def __init__(self):
        self.lock = threading.Lock()
        self.cur = None       # 지금 기록 중인 주행 (dict)
        self.reason = None    # 끝난 이유 (정지 버튼 / 긴급정지) — 없으면 "스스로 끝남"

    @staticmethod
    def tidy(s):
        return re.sub(r"[^0-9A-Za-z가-힣]+", "-", str(s or "")).strip("-")[:30]

    @staticmethod
    def model_file_info(model):
        """로봇에 들어 있는 모델 파일의 크기 · 수정 시각 · 지문(md5 앞 8자리) → v1 / v2 구분용"""
        import hashlib
        path = os.path.join(MODEL_DIR, f"{model}.pt")
        if not os.path.isfile(path):
            return None
        h = hashlib.md5()
        with open(path, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
        st = os.stat(path)
        return {"file": f"{model}.pt", "size": st.st_size, "md5": h.hexdigest()[:8],
                "modified": datetime.datetime.fromtimestamp(st.st_mtime).strftime("%Y-%m-%d %H:%M")}

    def current_id(self):
        cur = self.cur
        return cur["id"] if cur else None

    def start(self, version):
        now = datetime.datetime.now()
        ver = self.tidy(version) or "버전없음"
        rid = f"{now:%Y%m%d_%H%M%S}_{ver}"
        folder = os.path.join(RUN_DIR, rid)
        n = 2
        while os.path.exists(folder):
            folder = os.path.join(RUN_DIR, f"{rid}_{n}")
            n += 1
        os.makedirs(folder)
        cur = {"id": os.path.basename(folder), "folder": folder, "version": str(version or "")[:60],
               "model": runner.model, "line_only": runner.line_only, "extra": " ".join(runner.extra),
               "with_arm": runner.mode == "arm",
               "model_file": self.model_file_info(runner.model),
               "start": now.strftime("%Y-%m-%d %H:%M:%S"), "t0": time.time(),
               "acts": [], "yolo": [], "dist": 0.0, "last_xy": None}
        with open(os.path.join(folder, "track.csv"), "w", encoding="utf-8") as f:
            f.write("t_s,odom_x,odom_y,odom_yaw_deg,cmd_x,cmd_y,cmd_z,act\n")
        with self.lock:
            self.cur, self.reason = cur, None
        self.write_meta(cur, running=True)
        threading.Thread(target=self.sample_loop, args=(cur,), daemon=True).start()
        return cur["id"]

    def note_act(self, act):
        cur = self.cur
        if cur is not None:
            cur["acts"].append(act)

    def note_yolo(self, item):
        cur = self.cur
        if cur is not None:
            cur["yolo"].append(item)

    def set_reason(self, reason):
        if self.cur is not None and self.reason is None:
            self.reason = reason

    def sample_loop(self, cur):
        """주행하는 동안 0.5초마다 위치 · 바퀴 명령 · 행동을 한 줄씩"""
        path = os.path.join(cur["folder"], "track.csv")
        while self.cur is cur:
            odom = getattr(ros, "last_odom", None)
            cmd = getattr(ros, "last_cmd", None)
            act = cur["acts"][-1][1] if cur["acts"] else ""
            if odom:
                xy = (odom["x"], odom["y"])
                if cur["last_xy"] is not None:
                    cur["dist"] += ((xy[0] - cur["last_xy"][0]) ** 2 + (xy[1] - cur["last_xy"][1]) ** 2) ** 0.5
                cur["last_xy"] = xy
            row = [f"{time.time() - cur['t0']:.1f}",
                   *([str(odom[k]) for k in ("x", "y", "yaw_deg")] if odom else ["", "", ""]),
                   *([str(cmd[k]) for k in ("x", "y", "z")] if cmd else ["", "", ""]),
                   '"' + act.replace('"', "'") + '"']
            try:
                with open(path, "a", encoding="utf-8") as f:
                    f.write(",".join(row) + "\n")
            except OSError:
                pass
            time.sleep(self.GAP)

    def finish(self, code):
        """프로그램이 끝나면 (어떤 이유든) 요약 · 로그를 저장하고 기록을 닫는다"""
        with self.lock:
            cur, self.cur = self.cur, None
            reason = self.reason or f"프로그램이 스스로 끝남 (종료 코드 {code})"
            self.reason = None
        if cur is None:
            return
        import shutil
        cur["end"] = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        cur["duration_s"] = int(time.time() - cur["t0"])
        cur["reason"] = reason
        cur["died"] = list(runner.died)
        # 이 주행 동안 남긴 사건 기록
        cur["issues"] = [i["id"] for i in issues.list() if cur["start"] <= (i["time"] or "") <= cur["end"]]
        try:
            shutil.copyfile(LOG_PATH, os.path.join(cur["folder"], "log.txt"))
        except OSError:
            pass
        with open(os.path.join(cur["folder"], "acts.txt"), "w", encoding="utf-8") as f:
            f.write("\n".join(f"{t} {a}" for t, a in cur["acts"]) + "\n")
        with open(os.path.join(cur["folder"], "yolo.txt"), "w", encoding="utf-8") as f:
            f.write("\n".join(f"{t} {a}" for t, a in cur["yolo"]) + "\n")
        self.write_meta(cur, running=False)
        with open(os.path.join(cur["folder"], "summary.md"), "w", encoding="utf-8") as f:
            f.write(self.markdown(cur))

    @staticmethod
    def write_meta(cur, running):
        keep = ("id", "version", "model", "line_only", "extra", "model_file", "start", "end",
                "duration_s", "reason", "died", "issues")
        meta = {k: cur.get(k) for k in keep}
        meta.update(running=running, n_acts=len(cur["acts"]), distance_m=round(cur["dist"], 2))
        with open(os.path.join(cur["folder"], "meta.json"), "w", encoding="utf-8") as f:
            json.dump(meta, f, ensure_ascii=False, indent=2)

    @staticmethod
    def markdown(cur):
        mf = cur.get("model_file")
        mf_s = f"{mf['file']} · {mf['size']:,} 바이트 · 수정 {mf['modified']} · 지문 {mf['md5']}" if mf else "확인 못 함"
        d = cur["duration_s"]
        counts = collections.Counter(a for _, a in cur["acts"])
        out = [f"# 주행 기록 {cur['id']}", "",
               f"- 버전: **{cur['version'] or '-'}**",
               f"- 모델: {cur['model']}{' · 선만 따라가기' if cur['line_only'] else ''}",
               f"- 추가 설정: **{cur.get('extra') or '없음 (기본값)'}**",
               f"- 로봇팔: {'🦾 팔과 함께 (관문 arm_gate 켬)' if cur.get('with_arm') else '없음 (자율주행만)'}",
               f"- 모델 파일: {mf_s}",
               f"- 시작 ~ 끝: {cur['start']} ~ {cur['end']} (**{d // 60}분 {d % 60}초**)",
               f"- 끝난 이유: {cur['reason']}",
               f"- odom 이동 거리: {cur['dist']:.2f} m",
               f"- 죽은 프로그램: {', '.join(cur['died']) or '없음'}",
               f"- 이 주행 중 사건 기록: {', '.join(cur['issues']) or '없음'}",
               "", "## 행동 횟수"]
        out += [f"- {a}: {n}번" for a, n in counts.most_common()] or ["- (행동 로그 없음)"]
        out += ["", "## YOLO 판단 횟수 (신호등 · 표지판 · 횡단보도를 봤을 때 → 쓴 것 / 무시한 이유)"]
        out += RunLog.yolo_counts(cur.get("yolo", [])) or [
            "- (판단 로그 없음 — 파이의 self_driving 이 예전 버전이거나 yolo_log:=false)"]
        out += ["", "## 행동 순서 (처음 → 끝)"]
        out += [f"- {t} {a}" for t, a in cur["acts"]] or ["- (없음)"]
        out += ["", "같은 폴더: `track.csv` (0.5초마다 위치 · 바퀴 명령 · 행동), `acts.txt`, `yolo.txt` (YOLO 화면마다 판단), `log.txt` (실행 로그 전체)"]
        return "\n".join(out) + "\n"

    @staticmethod
    def yolo_counts(items):
        """'red 0.91 → 무시(아래끝 230 < 280)' 같은 판단을 숫자를 빼고 세기 → '- red → 무시(아래끝 N < N): 12번'"""
        c = collections.Counter()
        for _, text in items:
            text = re.sub(r" \[(신호 대기 중|정지 중)\]$", "", text)
            for part in text.split(" | "):
                m = re.match(r"(\S+) [\d.]+ → (.+)", part)
                if m and m.group(2) != "표시만":
                    c[f"{m.group(1)} → {re.sub(r'[0-9]+', 'N', m.group(2))}"] += 1
        return [f"- {k}: {n}번" for k, n in sorted(c.items())]

    def folder(self, rid):
        """경로 조작(../) 막기: 이름 규칙에 맞는 폴더만"""
        if not self.ID_RE.fullmatch(rid or ""):
            return None
        folder = os.path.join(RUN_DIR, rid)
        return folder if os.path.isdir(folder) else None

    def list(self):
        out = []
        if os.path.isdir(RUN_DIR):
            for rid in sorted(os.listdir(RUN_DIR), reverse=True)[:30]:
                folder = self.folder(rid)
                p = os.path.join(folder, "meta.json") if folder else ""
                if folder and os.path.isfile(p):
                    try:
                        with open(p, encoding="utf-8") as f:
                            m = json.load(f)
                    except (OSError, ValueError):
                        continue
                    if m.get("running") and rid != self.current_id():
                        m["reason"] = "기록이 끊김 (web_ui 가 먼저 꺼짐)"
                        m["running"] = False
                    out.append(m)
        return out

    def md_text(self, rid):
        folder = self.folder(rid)
        p = os.path.join(folder, "summary.md") if folder else ""
        if not folder or not os.path.isfile(p):
            return None
        with open(p, encoding="utf-8") as f:
            return f.read()

    def zip_path(self, rid):
        import zipfile
        folder = self.folder(rid)
        if folder is None:
            return None
        path = os.path.join(HERE, "run_download.zip")
        with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
            for name in sorted(os.listdir(folder)):
                z.write(os.path.join(folder, name), f"{rid}/{name}")
        return path


runlog = RunLog()


# ───────────────────────────── 상태 모으기 ─────────────────────────────
def status():
    names = ros.node_names()
    nodes = {}
    for key in MODE_NODES[runner.mode]:
        count = sum(1 for n in names if key in n)
        nodes[key] = {"label": WATCH_NODES[key], "count": count}
    src, _, _, stamp = frames.best()
    return {
        "running": runner.running(),
        "last_start": getattr(runner, "last_start", ""),  # 마지막 ▶ 실행 · Button1 결과 (화면에 계속 남김)
        "waiting": runner.waiting(),       # 켜져 있지만 출발 신호 전 (서 있음)
        "prepared": runner.prepared,       # 준비 끝 → 누르면 바로 출발
        "phase": runner.phase,             # 지금 단계 ('준비 중', '자이로 확인 중' …)
        "board_button": {'enabled': standby is not None,
                         'ready': standby.ready() if standby is not None else False,
                         'reason': standby.not_ready_reason() if standby is not None else None,
                         'restarting': standby.restarting if standby is not None else False,
                         'auto': standby.auto_enabled if standby is not None else False,
                         'pending': standby.pending if standby is not None else False},
        "mode": runner.mode,
        "photo": {"label": photos.label, "auto": photos.auto, "busy": photos.busy,
                  "last": photos.last_name, "skipped": photos.skipped,
                  "counts": PhotoTaker.counts(), "labels": LABELS, "names": LABEL_NAMES},
        "arm": arm.status(),
        "gate": gate.status(),
        "depth": depth.status(),   # 🟦 깊이 카메라: 물체별 앞 · 옆 거리(m), 화면 가운데 거리
        "park": park.status() if runner.running() else None,   # 🅿️ ⑤ 주차 판단 (주행 중에만): 기준(P 깊이/횡단보도), 자리까지 남은 cm, P 판 위치, 옆걸음
        # 계기판: 마지막 바퀴 명령 (2초 넘게 안 오면 없음)
        "drive_cmd": (ros.last_cmd if ros.last_cmd and time.time() - ros.last_cmd["t"] < 2.0 else None),
        "uptime": int(time.time() - runner.started) if runner.running() else 0,
        "rrc": True if FAKE else os.path.exists("/dev/rrc"),   # 바퀴 보드
        "env_ok": FAKE or "need_compile" in os.environ,         # setup.zsh 불러왔는지
        "nodes": nodes,
        "died": runner.died,
        "camera": src,
        "camera_age": round(time.time() - stamp, 1) if stamp else None,
        "recording": recorder.on,
        "rec_sec": int(time.time() - recorder.started) if recorder.on else 0,
        "files": Recorder.files(),
        "fake": FAKE,
        "run_id": runlog.current_id(),   # 지금 기록 중인 주행 (없으면 None)
    }


# ───────────────────────────── 웹 서버 ─────────────────────────────
class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):  # 요청마다 터미널에 찍히지 않게
        pass

    def send_json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def read_json(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0 or n > 10_000:
            return {}
        try:
            return json.loads(self.rfile.read(n))
        except ValueError:
            return {}

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/":
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif path == "/stream":
            self.stream(lambda: frames.best()[2:])
        elif path == "/stream/arm":
            self.stream(arm.latest)
        elif path == "/api/status":
            self.send_json(status())
        elif path == "/api/log":
            self.send_json({"lines": list(runner.log)[-150:], "acts": list(runner.acts)})
        elif path.startswith("/rec/"):
            self.download(unquote(path[len("/rec/"):]))
        elif path == "/photos.zip":
            self.send_file(PhotoTaker.zip_path(), "application/zip",
                           datetime.datetime.now().strftime("photos_%Y%m%d_%H%M.zip"))
        elif path == "/api/course":
            self.send_json(issues.course())
        elif path == "/api/issues":
            self.send_json({"issues": issues.list(), "kinds": IssueLog.KINDS})
        elif path == "/issues.zip":
            self.send_file(issues.zip_path(), "application/zip",
                           datetime.datetime.now().strftime("issues_%Y%m%d_%H%M.zip"))
        elif path == "/api/runs":
            self.send_json({"runs": runlog.list(), "current": runlog.current_id()})
        elif path.startswith("/run/"):
            # /run/<id>/summary.md  또는  /run/<id>.zip
            rest = unquote(path[len("/run/"):])
            if rest.endswith("/summary.md"):
                text = runlog.md_text(rest[:-len("/summary.md")])
                if text is None:
                    self.send_error(404)
                    return
                body = text.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif rest.endswith(".zip"):
                zpath = runlog.zip_path(rest[:-len(".zip")])
                if zpath is None:
                    self.send_error(404)
                    return
                self.send_file(zpath, "application/zip", rest)
            else:
                self.send_error(404)
        elif path.startswith("/issue/"):
            # /issue/<id>/report.md  또는  /issue/<id>/<사진>.jpg
            parts = unquote(path[len("/issue/"):]).split("/")
            folder = issues.folder(parts[0]) if len(parts) == 2 else None
            name = os.path.basename(parts[1]) if folder else ""
            fpath = os.path.join(folder, name) if folder else ""
            if folder and name == "report.md" and os.path.isfile(fpath):
                body = issues.md_text(parts[0]).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif folder and name.endswith(".jpg") and os.path.isfile(fpath):
                with open(fpath, "rb") as f:
                    body = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_error(404)
        else:
            self.send_error(404)

    def do_POST(self):
        path = urlparse(self.path).path
        if path == "/api/start":
            data = self.read_json()
            mode = data.get("mode") if data.get("mode") in ("capture", "arm") else "drive"
            kwargs = dict(model=data.get("model", "custom"), line_only=bool(data.get("line_only")), mode=mode,
                          version=str(data.get("version", ""))[:60], extra=str(data.get("extra", ""))[:600],
                          speed=str(data.get("speed", ""))[:8])
            if mode in DRIVE_MODES and standby is not None:
                # 버튼과 같은 길: 미리 켜져 있으면 자이로 1초 확인 뒤 바로 출발, 아니면 켜고 준비되면 출발
                #   prepare=true 면 켜서 출발 대기까지만 (웹 시험: 미리 ⏳ 준비 → ▶ 실행 하면 10초 안 출발)
                ok, msg = standby.request(kwargs, go=not data.get("prepare"), source="⏳ 준비" if data.get("prepare") else "▶ 실행")
                if not ok:
                    msg = f"실행 안 함: {msg}"
            else:
                msg = runner.start(**kwargs)
            runner.last_start = f"▶ 실행 결과 ({time.strftime('%H:%M:%S')}): {msg}"
        elif path == "/api/photo/label":
            label = str(self.read_json().get("label", ""))
            # 파일 이름에 쓰므로 영어 · 숫자 · _ · - 만
            if not re.fullmatch(r"[A-Za-z0-9_-]{1,30}", label):
                self.send_json({"msg": "라벨은 영어 · 숫자 · _ · - 만 (30자까지)"})
                return
            photos.label = label
            msg = f"라벨: {label}"
        elif path == "/api/photo/one":
            msg = photos.one()
        elif path == "/api/photo/burst":
            msg = photos.burst()
        elif path == "/api/photo/auto":
            msg = photos.toggle_auto()
        elif path == "/api/auto":
            on = bool(self.read_json().get("on"))
            msg = standby.set_auto(on) if standby is not None else "버튼 대기 서비스가 아니라 미리 켜기가 없어요"
        elif path == "/api/stop":
            if standby is not None:
                standby.cancel_pending()
            runlog.set_reason("■ 정지 버튼")
            ros.send_zero()
            threading.Thread(target=runner.stop, daemon=True).start()  # 끄는 데 몇 초 걸려서 따로
            msg = "정지 중..."
        elif path == "/api/estop":
            if standby is not None:
                standby.cancel_pending()
            runlog.set_reason("⛔ 긴급정지")
            ros.send_zero()          # 먼저 바퀴부터 멈춤
            threading.Thread(target=lambda: (runner.stop(), ros.send_zero()), daemon=True).start()
            msg = "긴급정지!"
        elif path == "/api/issue":
            iid = issues.save(self.read_json())
            self.send_json({"msg": f"사건 기록 저장: {iid}", "id": iid})
            return
        elif path == "/api/issues/clear":
            msg = f"사건 기록 {issues.clear()}개 지움"
        elif path == "/api/record/start":
            msg = recorder.start()
        elif path == "/api/record/stop":
            msg = recorder.stop()
        else:
            self.send_error(404)
            return
        self.send_json({"msg": msg})

    def stream(self, latest):
        """MJPEG: JPEG 사진을 계속 이어 보내면 브라우저가 영상처럼 보여 준다. latest() → (jpeg, 받은 시각)"""
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        last = 0
        try:
            while True:
                jpg, stamp = latest()
                if jpg is not None and stamp != last:
                    last = stamp
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                     + f"Content-Length: {len(jpg)}\r\n\r\n".encode() + jpg + b"\r\n")
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass  # 브라우저 탭을 닫음

    def download(self, name):
        # 파일 이름만 허용 (../ 같은 경로로 다른 파일을 빼 가지 못하게)
        name = os.path.basename(name)
        path = os.path.join(REC_DIR, name)
        if not name.endswith(".mp4") or not os.path.isfile(path):
            self.send_error(404)
            return
        self.send_file(path, "video/mp4", name)

    def send_file(self, path, ctype, name):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        # 한글 파일 이름: 헤더는 영어만 되므로 filename*=UTF-8'' 형식 + 영어 대신 이름 같이
        from urllib.parse import quote
        ascii_name = re.sub(r"[^0-9A-Za-z._-]+", "_", name) or "download"
        self.send_header("Content-Disposition",
                         f"attachment; filename=\"{ascii_name}\"; filename*=UTF-8''{quote(name)}")
        self.send_header("Content-Length", str(os.path.getsize(path)))
        self.end_headers()
        with open(path, "rb") as f:
            while True:
                chunk = f.read(1 << 16)
                if not chunk:
                    break
                self.wfile.write(chunk)


def main():
    global ros, standby
    ros = FakeRos() if FAKE else Ros()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    server.daemon_threads = True
    print(f"[web_ui] 브라우저에서 http://<파이 주소>:{PORT} 열기"
          + ("  (가짜 모드: http://localhost:5000)" if FAKE else ""))
    print("[web_ui] 끄기: Ctrl+C")
    def stop_service(signum, frame):
        # 서비스 종료도 Ctrl+C와 같은 정리 절차를 거친다.
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_service)
    try:
        if '--button-start' in sys.argv and not FAKE:
            standby = BoardStandby()
            standby.start()
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        print("[web_ui] 끄는 중... (자율주행도 같이 정지)")
        recorder.stop()
        photos.auto = False
        if standby is not None:
            standby.closed = True
            standby.cancel_pending()
        ros.send_zero()
        runner.stop()
        if standby is not None:
            standby.close()
        ros.close()


if __name__ == "__main__":
    main()
