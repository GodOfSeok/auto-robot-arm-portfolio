#!/usr/bin/env python3
# encoding: utf-8
# @data:2023/03/28
# @author:aiden
# autonomous driving
#
# [우리 팀 메모] 강사님 example 패키지의 self_driving.py 를 바탕으로 우리 코스에 맞게 고친 것.
#   출발 신호 확인(start_light.py) · 횡단보도 거리 정지(cross_distance.py) · ④ 우회전 진입(right_entry.py)
#   2026-11-11 정리: 안 쓰는 값 · 다른 차종(Acker 등) 분기 · 예전 횡단보도 방식(정지선 + 더 가기 · 줄무늬 검사) 지움
import os
import collections
import cv2
import math
import time
import queue
import rclpy
import threading
import numpy as np
import sdk.pid as pid
import sdk.fps as fps
from rclpy.node import Node
import sdk.common as common
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from self_driving.right_entry import LANE, RightEntry, entry_distance, scaled_turn
from self_driving.start_light import StartLight
from self_driving.cross_distance import CrossDistance
from self_driving.speed_guard import (CornerGoal, CornerSlow, LostSearch, RecentSpeed, SmoothCorner, Smoother, StartStraight,
                                      StraightHold,
                                      brake_lead,
                                      cross_speed_cap, parse_stop_list, stop_dist_for)
from self_driving.sign_distance import sign_is_near, turn_rate_at
from self_driving.right_sign import RightSign
from self_driving.parking_approach import (CrossParkGoal, ParkingApproach, SignDepthGoal, TimedSideParking,
                                           depth_box_distance)
from self_driving.button_start import ButtonStart
from interfaces.msg import ObjectsInfo
from std_srvs.srv import SetBool, Trigger
from sdk.common import colors, plot_one_box
from self_driving import lane_detect
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

class SelfDrivingNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True)
        self.is_running = True
        # [우리 팀] PID 값을 launch 인자(pid_p, pid_i, pid_d)로 바꿀 수 있게 함. 안 주면 원본 (0.4, 0.0, 0.05)
        #   PID 입력은 "목표 x(setpoint) - 노란선 x" 픽셀 오차, D 는 오차 변화량 ÷ 시간(초) (sdk/pid.py)
        #   원본 P=0.4 는 오차 1px 만 나도 0.4 → steer_limit(0.1)에 잘려서 켜고 끄기처럼 동작
        #   (2026-11-10 주행 기록: 회전 명령 234개 중 69% 가 ±0.1, 그 사이 값은 1개)
        self.pid_p = float(self.param('pid_p', 0.4))
        self.pid_i = float(self.param('pid_i', 0.0))
        self.pid_d = float(self.param('pid_d', 0.05))
        self.pid = pid.PID(self.pid_p, self.pid_i, self.pid_d)
        self.param_init()

        self.fps = fps.FPS()  
        self.image_queue = queue.Queue(maxsize=2)
        # [우리 팀] 노란불(yellow) 추가. 없으면 모델이 yellow 를 보낼 때 index() 오류로 멈춤
        # [우리 팀] 화면에 상자 색을 정할 때만 쓰는 목록 → 모델이 말하는 이름이 다 있어야 .index() 가 안 멈춤
        self.classes = ['go', 'right', 'park', 'red', 'green', 'crosswalk', 'yellow', 'corner_right']
        self.display = True
        self.bridge = CvBridge()
        self.lock = threading.RLock()
        self.machine_type = os.environ.get('MACHINE_TYPE')
        # [우리 팀] 차선 따라가기 조정용 설정 (launch 인자로 바꿈. 안 주면 원본과 똑같이 동작)
        self.lane_pick = self.param('lane_pick', 'largest')          # 'largest'(원본) / 'leftmost'
        self.turn_rois = self.param('turn_rois', 'all')              # 'all'(원본) / 'near'(먼 띠 제외)
        self.setpoint = float(self.param('setpoint', 130))           # 차선 가운데일 때 노란선 x
        self.turn_threshold = float(self.param('turn_threshold', 150))  # 이보다 크면 커브로 판단
        self.steer_limit = float(self.param('steer_limit', 0.1))     # PID 조향 최대값
        self.stop_when_lost = self.flag('stop_when_lost', False)  # 노란선 놓치면 정지
        # [우리 팀] turn_rois='near' 인데 가까운 두 띠가 다 비면(횡단보도 흰 줄이 노란선을 가린 곳 등)
        #   먼 띠 값으로 조향만 하고 계속 간다. 커브 판단(크게 돌기)은 하지 않음 → 모서리 전에 일찍 도는 것 방지
        self.lost_use_far = self.flag('lost_use_far', False)
        # [우리 팀] 주차는 ④ 우회전 횡단보도(right 표지판으로 멈춤)를 지난 뒤에만.
        #   원본은 P 를 한 번 보면 잊지 않아서, ② 를 지나며 P 를 본 뒤 ② 횡단보도에서 주차해 버림
        self.park_after_right = self.flag('park_after_right', False)
        # [우리 팀] ④ 우회전으로 ⑤ 가운데 길에 들어간 뒤에는 횡단보도에서 서지 않음 (⑤ 입구 횡단보도도 통과 → 주차까지)
        #   true 로 하면 예전처럼 ⑤ 에서도 횡단보도 정지. 주차 판단(P + 횡단보도 거리)은 그대로 씀
        self.cross_after_right = self.flag('cross_after_right', False)
        # [우리 팀] ④ → ⑤ 우회전 (right_entry.py). 2026-11-11: 노란선 따라 전진 → 앞으로 가며 곡선 회전
        #   right_turn_speed 0 = 제자리 회전(예전처럼). 반지름 ≈ right_turn_speed / right_turn_rate
        self.right_entry = RightEntry(max(0.0, float(self.param('right_entry_advance', 0.25))),
                                      turn_speed=float(self.param('right_turn_speed', 0.0)),
                                      turn_rate=float(self.param('right_turn_rate', 0.45)),
                                      min_turn_deg=float(self.param('right_turn_min_deg', 80.0)),
                                      max_turn_deg=float(self.param('right_turn_max_deg', 110.0)),
                                      target_turn_deg=float(self.param('right_turn_target_deg', 0.0)),
                                      max_distance=float(self.param('right_entry_max', 0.0)))
        # [우리 팀] ④ 회전: 주행 속도가 right_turn_ref_speed 보다 빠르면 회전도 그만큼 빠르게, 반지름(약 31cm)은 그대로
        #   (0.6 → 앞 0.375 · 세기 1.2, 한도 1.2). right_turn_ref_speed:=0 이면 끔(언제나 right_turn_speed · rate)
        #   right_entry 를 만든 바로 뒤 한 번만 (param_init 에 두면 ① right_entry 가 아직 없어 시작하자마자 죽고
        #   ② 다시 시작할 때마다 clone 된 값에 또 곱해짐). normal_speed 는 위의 param_init() 에서 이미 정해짐
        self.right_entry.turn_speed, self.right_entry.turn_rate = scaled_turn(
            self.right_entry.turn_speed, self.right_entry.turn_rate, self.normal_speed,
            float(self.param('right_turn_ref_speed', 0.4)))
        # [우리 팀] ④ 에서 멈출 때 횡단보도 끝(먼 쪽)까지 실제 거리 + 이 여유(m) 를 노란선 따라 간 뒤 우회전
        self.right_entry_after = float(self.param('right_entry_after', -0.36))
        self.cross_box = None   # 마지막으로 쓴 횡단보도 상자 (아래끝 y, 위끝 y, 시각) → ④ 우회전 거리 계산
        # [우리 팀] ⑤ 진입 직후 이 시간(초) 동안은 '모서리 우회전'(-0.45 꺾기)을 끄고 노란선 PID 로만 맞춤
        #   2026-11-11: 진입하자마자 모서리 꺾기가 한 번 더 오른쪽으로 꺾어 -121° (31° 더) 까지 돌아감
        self.right_settle_sec = float(self.param('right_settle_sec', 0.0))
        self.entry_settle_until = 0.0
        self.entry_log_t = 0.0
        self.odom_pose = None
        # [우리 팀] 출발 전 신호 확인 (start_light.py): 출발 지점(신호등 앞)에서 신호를 보고 출발.
        #   안 보이면 제자리에서 좌우로 찾고, 끝까지 못 찾으면 출발하지 않음. 끄기: start_light_check:=false
        self.start_light_cfg = dict(
            enabled=self.flag('start_light_check', True),
            look_sec=float(self.param('start_look_sec', 1.5)))
        self.start_light_conf = float(self.param('start_light_conf', 0.5))   # 이 점수 이상 신호만
        self.start_light = StartLight(**self.start_light_cfg)
        self.start_light_sample = (None, 0, 0.0)   # 출발 확인용 신호 (횡단보도와 상관없이): (색, 연속 횟수, 시각)
        self.park_armed = not self.park_after_right  # param_init() 이 이 값보다 먼저 불려서 여기서 다시 정함
        # 횡단보도 박스 아래쪽 끝이 이 높이 이상이면 "정지선" (④ 우회전 횡단보도 · odom 없을 때 · 신호등 색 세기에 씀)
        self.cross_stop_edge = float(self.param('cross_stop_edge', 280))
        self.cross_min_aspect = float(self.param('cross_min_aspect', 1.5))
        self.cross_stop_sec = float(self.param('cross_stop_sec', 1.0))
        self.sign_memory = float(self.param('sign_memory', 3.0))
        self.cross_front_ratio = float(self.param('cross_front_ratio', 0.0))
        self.sign_seen = {}          # 표지판 이름 → 마지막으로 본 시각
        self.hold_until = 0.0        # 이 시각까지 정지
        self.cross_armed = True       # False 면 방금 멈춘 횡단보도 근처 → right 표지판 기억 안 함
        self.cross_frame = (0.0, 0.0)  # (고른 횡단보도 아래 끝 y, YOLO 화면 시각)
        self.cross_nodom_until = 0.0  # odom 이 없을 때: 이 시각까지 다시 정지 안 함
        self.signal_sample = (None, 0, 0.0)
        self.signal_waiting = False
        #   yolo_window: "연속으로 봤다"로 칠 YOLO 화면 간격(초). YOLO 는 약 0.8~0.9초에 한 화면이라
        #   원래 0.75초 기준으로는 신호등 3번 확인·횡단보도 지나감 확인이 거의 안 채워졌음
        self.yolo_window = float(self.param('yolo_window', 0.75))
        # [우리 팀] YOLO 판단 로그: 화면마다 "무엇을 봤고 → 썼는지 / 왜 무시했는지" 한 줄 ([YOLO판단])
        #   끄기: web_ui 추가 설정 yolo_log:=false
        self.yolo_log = self.flag('yolo_log', True)
        self.yolo_log_empty = False
        # [우리 팀] 신호등 (2026-11-10 v3)
        #   signal_confirm: 같은 색을 이 횟수(YOLO 화면) 연속으로 봐야 확정. 원래 3 (YOLO 0.9초/화면 → 약 2.7초)
        #   signal_decide_sec: 횡단보도에서 cross_stop_sec 만큼 선 뒤에도, 빨간·노란불이 보이기 시작했는데
        #     아직 확정 전이면 이 시간까지 더 서서 확정을 기다림 (원래는 1초 뒤 그냥 출발 → 빨간불 통과)
        self.signal_confirm = max(1, int(self.param('signal_confirm', 3)))
        self.signal_decide_sec = float(self.param('signal_decide_sec', 0.0))
        # [우리 팀] 횡단보도를 실제 거리로 멈추기 (cross_distance.py, 2026-11-11)
        #   상자 아래끝 y → 바닥 거리 → 사진 찍은 자리에서 (거리 - cross_stop_dist) 만큼 가서 정지,
        #   멈춘 뒤 cross_lock_dist 갈 때까지 횡단보도 무시. odom 이 끊기면 정지선(cross_stop_edge)에서 바로 정지
        #   ④ 우회전 횡단보도(right 기억)는 cross_right_stop_dist 앞에서 정지
        self.cross_right_stop_dist = float(self.param('cross_right_stop_dist', 0.38))
        # [우리 팀] 주차 (2026-11-11 밤): 공식 맵 크기로 계산한 실제 거리로 주차 자리를 정함 (parking_approach.CrossParkGoal)
        #   ⑤ 진입 뒤 P 를 본 다음, P 칸 너머 횡단보도를 거리(m)로 재서 "차 가운데가 그 횡단보도 park_cross_stop 앞" 에서
        #   멈추고 시간으로 오른쪽 옆걸음. 원본의 "횡단보도 y > 180 픽셀" 은 우리 카메라로 약 1.4 m 앞이라
        #   17:02 주행에서 ⑤ 들어가자마자 주차해서 바꿈.
        self.park_goal = CrossParkGoal(
            stop_dist=float(self.param('park_cross_stop', 0.30)),
            see_max=float(self.param('park_cross_see', 1.0)),
            min_cross=float(self.param('park_cross_min', 1.9)))
        # [우리 팀] 주차 자리 기준 (2026-11-16): 'depth' = P 표지판 깊이 거리(기본, 못 재면 횡단보도로) / 'cross' = 횡단보도만
        #   11-16 10:16 주행: 도로 끝 횡단보도가 한 번도 '화면 가운데 걸침' 이 안 돼 주차 못 함, 같은 주행 P 깊이는 5번 정확히 잼
        self.park_ref = str(self.param('park_ref', 'depth')).strip().lower()
        self.sign_goal = SignDepthGoal(
            stop_dist=float(self.param('park_sign_stop', 0.26)),
            see_max=float(self.param('park_sign_see', 1.8)))
        #   옆걸음 거리를 P 판 옆 거리에 맞춤: base + (P 옆 - ref). 차가 왼쪽으로 치우쳐 달리면 더 옆으로
        # [우리 팀] P 판(또는 횡단보도)으로 주차 자리를 정한 뒤에는 이 속도(m/s)로 자리까지 감. 주행 속도(speed)보다 안 빠름
        #   (2026-11-16 사용자: "P 찾으면 0.5~0.6 으로"). 찾는 동안은 park_straight_speed. 0 = 끔(계속 park_straight_speed)
        self.park_found_speed = float(self.param('park_found_speed', 0.6))
        #   빠르게 가다 서면 밀리는 만큼 미리 정지: (속도 × 이 초)
        self.park_found_lead = float(self.param('park_found_lead', 0.1))
        self.park_side_base = float(self.param('park_side_base', 0.50))
        self.park_side_ref_right = float(self.param('park_side_ref_right', 0.38))
        self.park_side_gain = float(self.param('park_side_gain', 0.45))   # P 옆 1cm 차이당 옆걸음 몇 cm (11-16 두 주행으로 맞춤)
        self.park_sign_valid = float(self.param('park_sign_valid', 0.5))
        self.depth_frames = collections.deque(maxlen=15)   # (받은 시각, 16비트 mm 배열) 약 1초
        self.depth_fx, self.depth_cx = 576.5, 332.6         # camera_info 가 오면 덮어씀 (11-16 실측 576.53 · 332.58)
        # [우리 팀] ④ 우회전 표지판은 깊이 거리 이 안(m)일 때만 기억 (sign_distance.py). 0 = 끔(예전처럼 보이면 기억)
        #   11-16 02:08: 멀리 있는 ④ 표지판을 보고 3초 안에 2구역 횡단보도에 닿아 거기서 우회전해 버림
        self.right_sign_max_dist = float(self.param('right_sign_max_dist', 0.0))   # 11-16 02:45: 진짜 ④ 가 2.0m → 기본 끔
        # [우리 팀] 이보다 빠르게(°/초) 도는 동안 찍힌 사진의 우회전 표지판은 안 믿음 (번져서 직진을 우회전으로 읽음). 0 = 끔
        #   11-16 02:08: 모서리 회전 약 70°/초 중 go → right 0.48 · 0.30 착각. 노란선 따라가며 고치는 회전은 약 17°/초 이하
        self.sign_max_turn = float(self.param('sign_max_turn', 30.0))
        # [우리 팀] ④ 우회전 표지판을 "어디서 봤나"로 판단 (right_sign.py, 2026-11-16 02:54)
        #   횡단보도 바로 앞 화면 · 정지 중에 본 것만 우회전, 멀리서 본 건 힌트 → 정지를 늘려 다시 봄
        self.right_sign = RightSign(near_dist=float(self.param('right_near_dist', 0.8)),
                                    memory=self.sign_memory,
                                    hint_sec=float(self.param('right_hint_sec', 5.0)),
                                    stop_min_score=float(self.param('right_stop_min_score', 0.5)),
                                    look_sec=float(self.param('right_look_sec', 1.0)))
        self.right_look_until = 0.0              # 힌트만 있을 때 이 시각까지 더 서서 다시 봄
        # [우리 팀] ④ 는 횡단보도 정지 right_min_stop 번째부터만 인정 (코스 순서 ① ② ③ ④, 2026-11-16 07:28)
        #   팔 앞에서 18초 서 있는 동안 다른 물체를 우회전 표지판(0.52~0.64)으로 잘못 봐서, 팔 go 직후 ③ 에서
        #   ④ 우회전 동작을 시작함 → 모서리 대신 직진 · 우회전 · ⑤ 직진. 오늘 기록에서 ④ 는 늘 4번째 이후 정지.
        #   그 전 정지에서는 우회전 표지판을 무시하고 '힌트로 더 서기' 도 안 함. 0 = 끔(예전처럼)
        self.right_min_stop = int(float(self.param('right_min_stop', 4)))
        self.cross_stop_count = 0                # 이번 주행에서 횡단보도에 선 횟수
        # [우리 팀] 몇 번째 횡단보도 정지인지에 따라 정지 거리를 따로 (cross_stop_dists, 예 '0.35_0.30')
        #   빈 칸 = cross_stop_dist(기본). ② 는 모서리 바로 뒤라 다르게 섬 (2026-11-16 사용자)
        self.cross_stop_default = float(self.param('cross_stop_dist', 0.35))
        self.cross_stop_table = parse_stop_list(self.param('cross_stop_dists', '0'))
        self.right_stop_target = (None, '정지 자리 못 잼')   # 일반 정지 때 재 둔 우회전 거리 (정지 중에 확인되면 씀)
        self.yaw_hist = collections.deque(maxlen=300)      # (시각, yaw) odom 50~100Hz 에서 3~6초 — 사진 찍은 순간 돌고 있었는지
        self.park_pixel_side_speed = float(self.param('park_pixel_side_speed', 0.2))
        self.park_pixel_side_time = float(self.param('park_pixel_side_time', 2.5))
        # [우리 팀] 저속 구간 최소 속도: 0.08 에서 모터가 안 돌아 차가 서 있었음 (2026-11-11 06:56) → ⑤ 가상 경계 연결 · 주차 감속에 씀
        self.min_move_speed = float(self.param('min_move_speed', 0.12))
        # ⑤ 가운데 길 주행: ⑤ 방향으로 곧게 (노란 경계 따라가기는 2026-11-11 밤 지움) + 거리 · 시간 · 이탈 한도
        self.park_approach = ParkingApproach(
            min_speed=self.min_move_speed,
            max_path=float(self.param('park_straight_max', 3.0)),
            max_speed=float(self.param('park_straight_speed', 0.25)))
        self.side_parking = self.new_side_parking()
        self.park_done = False
        self.park_diag_t = 0.0
        self.entry_heading = None      # ④ 정지 뒤 우회전을 시작할 때의 방향 → ⑤ 방향 = 이 방향 - 90°
        # [우리 팀] ⑤ 방향 보정(도). + = 왼쪽, - = 오른쪽. ⑤ 약 2m 에서 1° ≈ 3.5cm 옆으로 달라짐
        self.middle_heading_offset_deg = float(self.param('middle_heading_offset_deg', -3.0))
        # [우리 팀] 주차 자리 앞 감속 거리(m). 0 = 감속 없음 (예전 동작: 약 0.31)
        self.park_slow_dist = float(self.param('park_slow_dist', 0.0))
        self.cross_dist = CrossDistance(
            k=float(self.param('cross_dist_k', 106.9)), y0=float(self.param('cross_dist_y0', 145.0)),
            lag=float(self.param('cross_dist_lag', 0.40)), stop_dist=float(self.param('cross_stop_dist', 0.35)),
            plan_max=float(self.param('cross_plan_max', 1.0)), lock_dist=float(self.param('cross_lock_dist', 1.2)))
        # [우리 팀] 빠르게 달릴 때 횡단보도 · 모서리에서만 감속 (speed_guard.py, 2026-11-16 속도 0.3 → 0.4 준비)
        #   횡단보도: 정지 자리 cross_slow_dist 앞부터 cross_slow_speed 로. 그래도 빠르면 brake_lead 만큼 일찍 정지
        self.cross_slow_dist = float(self.param('cross_slow_dist', 0.6))
        self.cross_slow_speed = float(self.param('cross_slow_speed', 0.25))
        self.cross_brake_lead = float(self.param('cross_brake_lead', 0.4))
        #   모서리: 먼 띠가 꺾이면 미리 corner_speed 로, 꺾기가 끝난 뒤 corner_exit_sec 동안도 corner_speed
        self.corner_slow = CornerSlow(far_threshold=float(self.param('corner_slow_far', 0)),
                                      exit_sec=float(self.param('corner_exit_sec', 0.0)))
        self.last_cmd_speed = 0.0     # 마지막으로 보낸 앞 속도 (일찍 정지 거리 계산용)
        # [우리 팀] 일찍 정지 거리는 최근 cross_lead_window 초 동안 실제로 달린 최고 속도로 계산 (RecentSpeed)
        #   0 이하면 예전처럼 max(마지막 속도, 설정 속도 speed)
        self.cross_lead_window = float(self.param('cross_lead_window', 0.8))
        self.recent_speed = RecentSpeed(self.cross_lead_window)
        # [우리 팀] 부드러운 가감속 · 핸들 (speed_guard.Smoother). 0 = 끔. 정지(0)는 언제나 바로
        self.smooth = Smoother(accel=float(self.param('accel_limit', 0.8)), decel=float(self.param('decel_limit', 1.0)),
                               steer_alpha=float(self.param('steer_smooth', 0.5)))
        # [우리 팀] 모서리 꺾는 방식: 'step' = 예전(5장 연속이면 최대로 · 아니면 0), 'smooth' = 핸들 돌리듯 연속 (SmoothCorner)
        #   2026-11-16 사용자: 모서리를 '띡띡' 각도 주며 돎 → 더 부드럽고 빠르게. 웹 corner_mode:=smooth 로 비교 후 기본값 정하기
        self.corner_mode = str(self.param('corner_mode', 'smooth')).strip().lower()
        self.corner_slow_confirmed = self.flag('corner_slow_confirmed', True)   # 감속도 모서리 확정 뒤에만
        # [우리 팀] 모서리 들어갈 때 감속을 기다리지 않고 바로 corner_speed 로 (corner_brake:=false 면 예전처럼 천천히)
        self.corner_brake = self.flag('corner_brake', True)
        self.smooth_corner = SmoothCorner(
            max_rate=min(1.2, 0.45 * self.turn_scale), threshold=self.turn_threshold, setpoint=self.setpoint,
            full_px=float(self.param('corner_full_px', 60)), min_ratio=float(self.param('corner_min_ratio', 1.0)),
            exit_px=float(self.param('corner_exit_px', 20)), lost_sec=float(self.param('corner_lost_sec', 0.6)),
            ramp_sec=float(self.param('corner_ramp_sec', 0.0)), confirm=int(float(self.param('corner_confirm', 2))))
        # [우리 팀] 출발해서 첫 횡단보도에 설 때까지 출발 방향으로 곧게 (StartStraight). start_straight:=false 면 끔
        self.start_straight = StartStraight(enabled=self.flag('start_straight', True),
                                            max_dist=float(self.param('start_straight_max', 1.5)))
        # [우리 팀] 직선에서는 자이로 방향(출발 방향 + 90° 배수)으로 곧게, 노란선은 옆 위치만 살짝 (StraightHold)
        #   straight_hold:=false 면 예전처럼 노란선 PID 만
        self.straight_hold = StraightHold(enabled=self.flag('straight_hold', True),
                                          window_deg=float(self.param('straight_hold_window', 20.0)),
                                          lane_gain=float(self.param('straight_hold_lane_gain', 0.0015)),
                                          lane_limit=float(self.param('straight_hold_lane_limit', 0.15)),
                                          max_lane_px=float(self.param('straight_hold_max_lane_px', 0.0)))
        # [우리 팀] 모서리에서(또는 막 돈 뒤 lost_search_after 초 안에) 노란선을 놓치면 제자리에서 돌며 찾기 (LostSearch)
        #   2026-11-16 04:53 · 04:55: 모서리에서 놓친 뒤 7~12초 서 있음. lost_search:=false 면 예전처럼 정지
        self.lost_search = LostSearch(enabled=self.flag('lost_search', True),
                                      rate=float(self.param('lost_search_rate', 0.6)),
                                      first_sec=float(self.param('lost_search_sec', 1.5)), setpoint=self.setpoint)
        self.lost_search_after = float(self.param('lost_search_after', 2.0))
        self.corner_seen_t = 0.0      # 마지막으로 모서리를 돌던 시각
        self.searching = False        # 지금 노란선을 찾으며 도는 중
        # [우리 팀] 모서리 도중 노란선을 놓쳐도 다음 90° 방향까지 계속 돌기 (CornerGoal). corner_gyro:=false 면 예전
        self.corner_goal = CornerGoal(enabled=self.flag('corner_gyro', False),
                                      done_deg=float(self.param('corner_gyro_done', 8.0)),
                                      timeout=float(self.param('corner_gyro_timeout', 3.0)))
        self.corner_continue = False  # 지금 노란선 없이 90° 까지 계속 도는 중
        self.speed_note = None
        self.cross_stopping = False   # 다가가는 중 ~ 정지가 끝날 때까지 True (횡단보도가 화면에서 빠져도 신호등 색을 셈)
        # [우리 팀] 행동 한 줄 로그 (set_act)
        self.act_now = None
        self.act_cand = None
        self.act_cand_n = 0
        self.ACT_STABLE = 3           # 이 프레임 수 이상 이어진 행동만 로그 (약 0.25초)
        self.get_logger().info(
            f'lane_pick={self.lane_pick} turn_rois={self.turn_rois} setpoint={self.setpoint} '
            f'turn_threshold={self.turn_threshold} steer_limit={self.steer_limit} stop_when_lost={self.stop_when_lost} '
            f'lost_use_far={self.lost_use_far} park_after_right={self.park_after_right} '
            f'pid=({self.pid_p}, {self.pid_i}, {self.pid_d})')
        # [우리 팀] 노란선만 고르기: yellow_strict_b(엄격 기준 B, 0=끔), board_exclude(나무 판자 빼기)
        #   2026-11-10: 로봇팔 받침대 판자·표지판 테두리를 노란선으로 골라서 길을 놓침 (lane_detect.py 참고)
        self.yellow_strict_b = int(self.param('yellow_strict_b', 0))
        self.board_exclude = self.flag('board_exclude', False)
        self.get_logger().info(f'yellow_strict_b={self.yellow_strict_b} board_exclude={self.board_exclude}')
        self.lane_detect = lane_detect.LaneDetector("yellow", pick=self.lane_pick,
                                                    strict_b=self.yellow_strict_b, board_exclude=self.board_exclude)

        self.mecanum_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)
        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)
        self.button_start_enabled = self.flag('button_start', False)
        # [우리 팀] 미리 켜 두고 출발 대기 (2026-11-16: 누른 뒤 10초 안에 출발).
        #   true 면 카메라 · YOLO 준비까지 끝낸 뒤 서서 기다림 → web_ui 가 ~/set_running(True) 로 출발 신호.
        #   button_start 와 달리 보드 버튼을 직접 듣지 않음 (버튼은 web_ui 가 한 곳에서 받음)
        self.wait_start = self.flag('wait_start', False)
        self.start_button = ButtonStart(
            button_id=int(self.param('start_button_id', 1)),
            event_state=int(self.param('start_button_state', 1)))
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        if self.park_ref == 'depth' or self.right_sign_max_dist > 0:
            # [우리 팀] 깊이 카메라 (16UC1 mm, 컬러와 위치 맞춤). P · ④ 우회전 표지판 거리 재기에 씀
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import CameraInfo
            self.create_subscription(Image, '/ascamera/camera_publisher/depth0/image_raw',
                                     self.depth_callback, qos_profile_sensor_data)
            self.create_subscription(CameraInfo, '/ascamera/camera_publisher/depth0/camera_info',
                                     self.depth_info_callback, qos_profile_sensor_data)

        self.create_service(Trigger, '~/enter', self.enter_srv_callback) # enter the game
        self.create_service(Trigger, '~/exit', self.exit_srv_callback) # exit the game
        self.create_service(SetBool, '~/set_running', self.set_running_srv_callback)
        timer_cb_group = ReentrantCallbackGroup()
        self.client = self.create_client(Trigger, '/yolov5_ros2/init_finish')
        self.client.wait_for_service()
        self.start_yolov5_client = self.create_client(Trigger, '/yolov5/start', callback_group=timer_cb_group)
        self.start_yolov5_client.wait_for_service()
        self.stop_yolov5_client = self.create_client(Trigger, '/yolov5/stop', callback_group=timer_cb_group)
        self.stop_yolov5_client.wait_for_service()

        self.timer = self.create_timer(0.0, self.init_process, callback_group=timer_cb_group)

    def update_crosswalk_hold(self):
        """한 교차로에서 한 번만 정지하고, 통과한 뒤 다음 횡단보도를 준비한다."""
        if self.get_parameter('only_line_follow').value or self.start_park:
            return False

        now = time.time()
        edge, stamp = self.cross_frame
        fresh = now - stamp <= self.yolo_window   # [우리 팀] 원래 0.75
        color, count, signal_stamp = self.signal_sample
        recent = now - signal_stamp <= self.yolo_window
        light = color if recent and count >= self.signal_confirm else None   # 확정된 색
        seen = color if recent and count >= 1 else None                      # 보이기 시작한 색 (확정 전)
        pose = self.odom_pose
        if pose is not None and time.monotonic() - pose[3] > 0.75:
            pose = None

        if self.signal_waiting:
            # 정지 중에는 같은 구간의 초록불을 확인할 때까지 대기한다.
            if light != 'green':
                return True
            self.signal_waiting = False
            self.hold_until = 0.0
            self.act_event('초록불 확인 → 횡단보도 통과')
            self.finish_cross_hold()
            return False

        # [우리 팀] 정지 시간이 끝나도 빨간·노란불이 보이는 중인데 아직 확정 전이면 signal_decide_sec 까지 더 섬
        deciding = (self.hold_until > 0 and seen in ('red', 'yellow')
                    and now < self.hold_until + self.signal_decide_sec)
        # [우리 팀] 멀리서 우회전 표지판을 봤는데(힌트) 정지 중에 아직 확인 못 했으면 right_look_sec 까지 더 서서 다시 봄
        looking = self.hold_until > 0 and now < self.right_look_until and not self.right_sign.at_stop
        if now < self.hold_until or deciding or looking:
            # 정지 중에 신호가 확정되면 신호 대기로 이어 간다.
            if light in ('red', 'yellow'):
                self.signal_waiting = True
                self.act_event(f'{"빨간불" if light == "red" else "노란불"} 확인 → 초록불 대기')
            return True
        if self.hold_until > 0:
            self.finish_cross_hold()
        self.hold_until = 0.0
        self.cross_stopping = False

        # [우리 팀] ④ 우회전을 시작한 뒤(진입 중 · 진입 완료)에는 횡단보도 정지 안 함 → ⑤ 입구 횡단보도 통과
        #   (위의 ④ 1초 정지 · 신호 대기는 끝까지 지킨 뒤 여기로 옴)
        if self.right_entry.state != 'ready' and not self.cross_after_right:
            return False

        # [우리 팀] 실제 거리로 멈추기 (cross_distance.py)
        if pose is not None:
            return self.update_cross_by_distance(now, light, edge, fresh, pose)
        # odom 이 끊겼을 때만: 정지선(cross_stop_edge)에서 바로 서고, 한 사거리를 지날 시간 동안 다시 안 섬
        if not fresh or edge < self.cross_stop_edge or now < self.cross_nodom_until:
            return False
        self.cross_nodom_until = now + self.cross_stop_sec + self.cross_dist.lock_dist / max(self.normal_speed, 0.05)
        self.act_event('odom 없음 → 정지선에서 바로 정지')
        self.cross_stop_count += 1
        self.right_sign.stopped()
        self.right_stop_target = (None, 'odom 없음')
        return self.start_cross_hold(now, light, edge)

    def update_cross_by_distance(self, now, light, edge, fresh, pose):
        """[우리 팀] 횡단보도까지 실제 거리로 정지 (cross_distance.py). 멈추면 True"""
        entry_state = self.right_entry.state
        if entry_state not in ('ready', 'done'):
            return False
        # [우리 팀] 맞춰 둔 속도(cross_slow_speed)보다 빠르면 빠른 만큼 일찍 정지 명령 (밀리는 거리 보정)
        #   (2026-11-16 01:16 주행: 마지막 명령 속도는 이미 0.25 로 줄어 있어 보정 0 → 그래도 넘어 섬.
        #    사진이 늦게 오는 동안은 원래 속도(speed)로 달렸으므로 그 속도로 계산)
        #   (2026-11-16 06:06: 설정 속도 0.6 으로 계산하니 0.25 로 다가간 ① 은 떨어지고 0.6 으로 온 ③ 은 넘음
        #    → 최근 실제 속도로. ① 0cm · ② 0.3 → 2cm · ③ 0.6 → 14cm)
        if self.cross_lead_window > 0:
            lead_speed = max(self.recent_speed.max(now), self.last_cmd_speed)
        else:
            lead_speed = max(self.last_cmd_speed, self.normal_speed)
        self.cross_dist.stop_dist = stop_dist_for(self.cross_stop_count + 1, self.cross_stop_default,
                                                  self.cross_stop_table)
        lead = brake_lead(lead_speed, self.cross_slow_speed, self.cross_brake_lead)
        state = self.cross_dist.step(pose[:2], lead)
        if state == 'locked':
            return False
        if state == 'unlocked':
            self.cross_armed = True
            self.sign_seen.clear()
            self.right_sign.reset()
            self.act_event(f'횡단보도 지남 ({self.cross_dist.lock_dist * 100:.0f}cm) → 다음 횡단보도 정지 준비')
            return False
        if state == 'idle':
            return False
        self.cross_stopping = True   # 다가가는 중 · 정지 중에는 신호등 색을 셈
        # [우리 팀] 횡단보도 바로 앞 화면에서 본 우회전 표지판만 (멀리서 본 건 힌트, right_sign.py)
        right_ok = self.right_allowed(self.cross_stop_count + 1)   # 이번에 서면 몇 번째 정지인지
        wants_right = entry_state == 'ready' and right_ok and self.right_sign.wants(now)
        if wants_right:
            # [우리 팀] ④ 우회전 횡단보도는 cross_right_stop_dist 앞에서 선다 (다른 곳보다 멀리 → 우회전할 자리 확보)
            #   2026-11-11: 정지선(아래끝 280)에서 서면 약 68cm 앞 → 사용자 "15cm 더 가도 됨" → 53cm.
            #   우회전 시작 지점은 멈출 때 횡단보도 거리를 재서 정하므로(start_right_entry) 도는 자리는 그대로
            _, _, d_seen = self.cross_dist.target
            if state != 'stop' and self.cross_dist.moved(pose[:2]) < d_seen - self.cross_right_stop_dist:
                return False
        elif state != 'stop':
            return False
        d = self.cross_dist.target[2] if self.cross_dist.target else 0.0
        look = self.right_sign.look_extra(now) if entry_state == 'ready' and right_ok and not wants_right else 0.0
        self.cross_stop_count += 1
        self.cross_dist.stopped(pose[:2])
        self.cross_armed = False
        self.sign_seen.clear()
        self.right_sign.stopped()
        if wants_right and self.machine_type == 'MentorPi_Mecanum':
            self.start_right_entry(pose)
        elif wants_right:
            self.park_armed = True
        elif entry_state == 'ready':
            # [우리 팀] 일반 정지: 정지 중에 우회전 표지판을 확인하면 이 거리로 돌도록 지금 재 둠
            #   (정지 중 마지막 화면의 횡단보도는 사거리 건너편(약 80cm)일 수 있어서 멈추는 순간 값을 씀)
            self.right_stop_target = self.entry_target(pose)
        self.act_event(f'횡단보도 {self.cross_dist.stop_dist * 100:.0f}cm 앞 정지' if not wants_right
                       else f'④ 우회전 횡단보도 {self.cross_right_stop_dist * 100:.0f}cm 앞 정지')
        self.get_logger().info(f'crosswalk stop by distance: seen {d * 100:.0f}cm → stop {self.cross_dist.stop_dist * 100:.0f}cm')
        holding = self.start_cross_hold(now, light, edge)
        self.right_look_until = self.hold_until + look if look > 0 else 0.0
        if look > 0:
            self.act_event(f'우회전 표지판 힌트(멀리서 봄) → 정지 중 확인 못 하면 {look:g}초 더 서서 봄')
        return holding

    def finish_cross_hold(self):
        """[우리 팀] 횡단보도 정지(· 신호 대기)가 끝날 때: 정지 중에 우회전 표지판을 확인했으면 ④ 우회전 시작"""
        self.right_look_until = 0.0
        confirmed, self.right_sign.at_stop = self.right_sign.at_stop, False
        if not confirmed or self.right_entry.state != 'ready':
            return
        if not self.right_allowed(self.cross_stop_count):
            self.act_event(f'우회전 표지판 봤지만 {self.cross_stop_count}번째 횡단보도 → ④ 아님(④ 는 '
                           f'{self.right_min_stop}번째부터) → 그대로 주행')
            return
        if self.machine_type != 'MentorPi_Mecanum':
            self.park_armed = True
            return
        target, why = self.right_stop_target
        self.right_stop_target = (None, '정지 자리 못 잼')
        self.act_event('정지 중 우회전 표지판 확인 → ④ 우회전')
        self.start_right_entry(None, (target, why))

    def fresh_pose(self, max_age=0.75):
        """[우리 팀] 0.75초 안에 받은 odom 위치만 (끊겼으면 None). 오래된 방향으로 한쪽만 계속 꺾는 것 막기"""
        pose = self.odom_pose
        if pose is None or time.monotonic() - pose[3] > max_age:
            return None
        return pose

    def right_allowed(self, nth):
        """[우리 팀] nth 번째 횡단보도 정지에서 ④ 우회전을 인정할지 (right_min_stop 0 이면 언제나)"""
        return self.right_min_stop <= 0 or nth >= self.right_min_stop

    def entry_target(self, pose):
        """[우리 팀] 멈춘 자리에서 우회전을 시작할 거리 (m 또는 None, 설명): 횡단보도 끝(먼 쪽)까지 실제 거리 + 여유"""
        target, why = None, '횡단보도 상자 없음'
        box = self.cross_box
        if box is not None and pose is not None and time.time() - box[2] <= self.yolo_window:
            y_near, y_far, t_photo = box
            d_near = self.cross_dist.distance(y_near)
            d_far = self.cross_dist.distance(y_far)
            p = self.cross_dist.pose_at(t_photo - self.cross_dist.lag)
            moved = math.hypot(pose[0] - p[0], pose[1] - p[1]) if p is not None else 0.0
            target, why = entry_distance(d_near, d_far, moved, self.right_entry_after)
        return target, why

    def start_right_entry(self, pose, planned=None):
        """[우리 팀] ④ 에서 멈출 때: 횡단보도 끝(먼 쪽)까지 실제 거리를 재서, 그만큼 + 여유를 노란선 따라 간 뒤 우회전
        (2026-11-11: 정지선은 횡단보도보다 약 77cm 앞 → 25cm · 10cm 가서 돌면 횡단보도 건너기 전에 돎)
        planned = 멈추는 순간 미리 재 둔 (거리, 설명) — 정지 중에 표지판을 확인한 경우"""
        target, why = planned if planned is not None else self.entry_target(pose)
        self.right_entry.start(target, why)
        self.get_logger().info(f'[우회전] ④ 정지 → 노란선 따라 {self.right_entry.goal() * 100:.0f}cm 간 뒤 회전 '
                               f'({self.right_entry.target_why})')
        self.act_event(f'④ 우회전 준비: {self.right_entry.goal() * 100:.0f}cm 가서 회전')

    def start_cross_hold(self, now, light, edge):
        # [우리 팀] 횡단보도에서는 신호와 상관없이 처음에 꼭 cross_stop_sec 만큼 선다 (원래는 초록불이면 안 서고 통과)
        #   그 뒤: 빨간·노란불 → 초록불 확정까지 대기 / 초록불·신호등 없음 → 출발
        if light in ('red', 'yellow'):
            self.signal_waiting = True
            self.act_event(f'{"빨간불" if light == "red" else "노란불"} 확인 → 초록불 대기')

        self.hold_until = now + self.cross_stop_sec
        self.cross_stopping = True
        self.get_logger().info(f'crosswalk stop: {self.cross_stop_sec:g}s (edge_y={edge:.0f})')
        return True

    def odom_callback(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = pose.position.x, pose.position.y
        self.odom_pose = (x, y, yaw, time.monotonic()) if all(map(math.isfinite, (x, y, yaw))) else None
        if self.odom_pose is not None and hasattr(self, 'cross_dist'):
            self.cross_dist.add_pose(time.time(), x, y)   # [우리 팀] 사진 찍은 순간의 위치를 찾으려고 기록
        if self.odom_pose is not None and hasattr(self, 'yaw_hist'):
            self.yaw_hist.append((time.time(), yaw))       # [우리 팀] 사진 찍은 순간 돌고 있었는지 (표지판 착각 막기)

    def depth_callback(self, msg):
        """[우리 팀] 깊이 화면 보관 (계산은 P 가 보일 때만)"""
        if msg.encoding.lower() in ('16uc1', 'mono16'):
            arr = np.frombuffer(bytes(msg.data), dtype=np.uint16).reshape(msg.height, msg.width)
            self.depth_frames.append((time.time(), arr))

    def depth_info_callback(self, msg):
        self.depth_fx, self.depth_cx = msg.k[0], msg.k[2]

    def measure_park_depth(self, obj, now):
        """[우리 팀] P 상자 안 깊이 → 주차 자리 (SignDepthGoal). 사진 찍은 순간(YOLO 지연 만큼 앞)의 깊이 · 위치를 씀"""
        t_photo = now - self.cross_dist.lag
        frames = list(self.depth_frames)
        if not frames:
            return ' (깊이 화면 없음)'
        t_d, depth = min(frames, key=lambda f: abs(f[0] - t_photo))
        if abs(t_d - t_photo) > 0.3:
            return ' (맞는 시각의 깊이 화면 없음)'
        forward, right, ratio = depth_box_distance(
            depth, obj.box, (obj.width or 640, obj.height or 480),
            self.depth_fx, self.depth_cx, self.park_sign_valid)
        with self.lock:
            photo = self.cross_dist.pose_at(t_photo)
            progress = (self.park_approach.coordinates(photo)[0]
                        if photo is not None and self.park_approach.origin is not None else None)
            self.sign_goal.seen(forward, progress, ratio, right)
        side = f' 옆 {right:+.2f}m' if right is not None else ''
        return f' → {self.sign_goal.note}{side}'

    def set_act(self, text):
        """[우리 팀] 지금 하는 행동을 한 줄로 로그에 남김: '[ACT] 빨간불 → 정지'
        - 바뀔 때만 찍음 (매 프레임 X)
        - 새 행동이 연속 ACT_STABLE 프레임 이어져야 인정 → 한두 프레임 깜빡임으로 로그가 넘치지 않게
        web_ui 가 '[ACT]' 줄만 모아서 '지금 하는 행동' 칸에 보여 줌"""
        if text == self.act_now:
            self.act_cand, self.act_cand_n = None, 0
            return
        if text != self.act_cand:
            self.act_cand, self.act_cand_n = text, 1
        else:
            self.act_cand_n += 1
        if self.act_cand_n >= self.ACT_STABLE:
            self.act_now, self.act_cand, self.act_cand_n = text, None, 0
            self.get_logger().info('\033[1;34m%s\033[0m' % f'[ACT] {text}')

    def act_event(self, text):
        """[우리 팀] 한 번 일어나는 일(주차 준비 등)은 바로 찍음"""
        self.get_logger().info('\033[1;34m%s\033[0m' % f'[ACT] {text}')

    def new_side_parking(self):
        """[우리 팀] 원본처럼 시간으로 오른쪽 옆걸음 (park_pixel_side_speed × park_pixel_side_time)"""
        return TimedSideParking(self.park_pixel_side_speed, self.park_pixel_side_time)

    def param(self, name, default):
        """[우리 팀] launch 에서 준 값이 있으면 그 값, 없으면 기본값"""
        p = self.get_parameter_or(name, None)
        if p is None or p.value is None:
            return default
        return p.value

    def flag(self, name, default):
        """[우리 팀] 켜기/끄기 값. launch 는 'true'/'false' 글자로 넘겨서 bool('false') 가 True 가 되는 것 막기"""
        return str(self.param(name, default)).strip().lower() in ('true', '1', 'yes')

    def init_process(self):
        self.timer.cancel()

        self.mecanum_pub.publish(Twist())
        if not self.get_parameter('only_line_follow').value:
            self.send_request(self.start_yolov5_client, Trigger.Request())
        time.sleep(1)
        
        self.display = True
        self.enter_srv_callback(Trigger.Request(), Trigger.Response())
        request = SetBool.Request()
        request.data = not (self.button_start_enabled or self.wait_start)
        self.set_running_srv_callback(request, SetBool.Response())

        threading.Thread(target=self.main, daemon=True).start()
        if self.button_start_enabled:
            from ros_robot_controller_msgs.msg import ButtonState
            # 초기화가 끝난 뒤 구독: 준비 중 눌렀던 신호로 갑자기 출발하지 않는다.
            self.start_button.ready = True
            self.button_sub = self.create_subscription(
                ButtonState, '/ros_robot_controller/button', self.board_button_callback, 10)
            self.act_event(f'준비 완료 → 보드 Button{self.start_button.button_id} 시작 버튼 대기')
        if self.wait_start:
            # web_ui 가 이 줄을 보고 '출발 준비 끝' 으로 안다 (글자를 바꾸면 web_ui.py PREPARED_ACT 도 같이)
            self.act_event('준비 완료 → 출발 신호 대기')
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def param_init(self):
        if hasattr(self, 'start_button'):
            self.start_button.ready = False
        self.cross_stop_count = 0
        if hasattr(self, 'right_entry'):
            self.right_entry = self.right_entry.clone()
            self.start_light = StartLight(**self.start_light_cfg)
            self.start_light_sample = (None, 0, 0.0)
            self.cross_dist.reset()
            self.corner_slow.reset()
            self.smooth.reset()
            if hasattr(self, 'smooth_corner'):
                self.smooth_corner.reset()
            if hasattr(self, 'start_straight'):
                self.start_straight.reset()
            if hasattr(self, 'straight_hold'):
                self.straight_hold.reset()
            if hasattr(self, 'lost_search'):
                self.lost_search.reset()
                self.corner_seen_t, self.searching = 0.0, False
            if hasattr(self, 'corner_goal'):
                self.corner_goal.reset()
                self.corner_continue = False
            self.last_cmd_speed = 0.0
            if hasattr(self, 'recent_speed'):
                self.recent_speed.reset()
            self.sign_seen.clear()
            self.right_sign.reset()
            self.right_look_until = 0.0
            self.hold_until = 0.0
            self.cross_armed = True
            self.cross_frame = (0.0, 0.0)
            self.cross_nodom_until = 0.0
            self.signal_sample = (None, 0, 0.0)
            self.signal_waiting = False
            self.cross_stopping = False
        self.start = False

        self.park_x = -1  # obtain the x-pixel coordinate of a parking sign
        # [우리 팀] False 면 P 를 봐도 무시 (park_after_right 일 때 ④ 를 지나기 전)
        self.park_armed = not getattr(self, 'park_after_right', False)

        self.start_turn_time_stamp = 0
        self.count_turn = 0
        self.start_turn = False  # start to turn

        self.entry_heading = None
        if hasattr(self, 'park_approach'):
            self.park_approach.reset()
            self.side_parking = self.new_side_parking()
            self.park_goal.reset()
            self.sign_goal.reset()
            self.park_done = False
        self.stop = False  # stopping sign
        self.start_park = False  # start parking sign

        self.crosswalk_distance = 0  # 고른 횡단보도 상자의 세로 가운데 y (주차 판단에 씀)
        # [우리 팀] 주행 속도(m/s). web_ui 실행 칸에서 고름 (launch 인자 speed). 원본 0.1
        #   평소 주행 · ④ 뒤 노란선 따라 접근 · ⑤ 직진에 씀. ④→⑤ 곡선 회전(right_turn_speed) · 주차 옆걸음은 따로
        self.normal_speed = min(1.0, max(0.05, float(self.param('speed', 0.1))))
        # 모서리는 직선보다 빠르지 않게 별도 속도를 사용한다.
        self.corner_speed = min(self.normal_speed, max(0.05, float(self.param('corner_speed', 0.4))))
        self.slow_down_speed = self.normal_speed  # 주차 전 P 표지판 볼 때 속도
        # 모서리 꺾기(-0.45)를 속도에 비례해서 키우는 배수 (0.1 → 1배, 0.2 → 2배). speed_turn_scale:=false 면 1배
        #   노란선 핸들(PID)에는 안 씀 (키우면 와리가리)
        self.turn_scale = self.corner_speed / 0.1 if self.flag('speed_turn_scale', True) else 1.0

        self.traffic_signs_status = None  # record the state of the traffic lights

        self.object_sub = None
        self.image_sub = None
        self.objects_info = []

    def get_node_state(self, request, response):
        response.success = True
        return response

    def send_request(self, client, msg, timeout=5.0, tries=2):
        # [우리 팀] 원본은 대답을 시간 제한 없이 기다림 → YOLO 대답이 유실되면
        #   ("failed to send response (timeout)") init_process 가 끝나지 않아 web_ui 가 "출발 준비" 에 멈춤.
        #   이제 timeout 초까지만 기다리고, 안 오면 다시 요청, 그래도 없으면 None 을 돌려주고 계속 진행.
        #   (YOLO 는 요청을 받으면 이미 인식을 시작하므로 대답만 못 받은 경우 그냥 가도 됨)
        for attempt in range(1, tries + 1):
            future = client.call_async(msg)
            deadline = time.time() + timeout
            while rclpy.ok() and time.time() < deadline:
                if future.done():
                    return future.result()
                time.sleep(0.02)   # 원본은 쉬지 않고 돌아 CPU 를 계속 씀
            self.get_logger().warn(
                f'{client.srv_name} 대답 없음 ({timeout:g}초, {attempt}/{tries}번째)')
        self.get_logger().warn(f'{client.srv_name} 대답을 못 받았지만 계속 진행')
        return None

    def enter_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "self driving enter")
        with self.lock:
            self.start = False
            self.create_subscription(Image, '/ascamera/camera_publisher/rgb0/image' , self.image_callback, 1)
            self.create_subscription(ObjectsInfo, '/yolov5_ros2/object_detect', self.get_object_callback, 1)
            self.mecanum_pub.publish(Twist())
        response.success = True
        response.message = "enter"
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "self driving exit")
        with self.lock:
            try:
                if self.image_sub is not None:
                    self.image_sub.unregister()
                if self.object_sub is not None:
                    self.object_sub.unregister()
            except Exception as e:
                self.get_logger().info('\033[1;32m%s\033[0m' % str(e))
            self.mecanum_pub.publish(Twist())
        self.param_init()
        response.success = True
        response.message = "exit"
        return response

    def board_button_callback(self, msg):
        with self.lock:
            if self.start_button.accept(msg.id, msg.state, time.monotonic(), self.start):
                # 버튼은 출발 허가만 한다. 기존의 신호등 확인 절차는 유지한다.
                self.start = True
                self.act_event('보드 시작 버튼 → 출발 신호 확인')

    def set_running_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "set_running")
        with self.lock:
            self.start = request.data
            if not self.start:
                self.side_parking.cancel()
                self.mecanum_pub.publish(Twist())
        response.success = True
        response.message = "set_running"
        return response

    def image_callback(self, ros_image):  # callback target checking
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "rgb8")
        rgb_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():
            # if the queue is full, remove the oldest image
            self.image_queue.get()
        # put the image into the queue
        self.image_queue.put(rgb_image)
    
    def park_action(self):
        # 별도 스레드 없이 메인 루프만 주차 속도를 보낸다.
        twist = Twist()
        with self.lock:
            if not self.start:
                self.side_parking.cancel()
            twist.linear.y = self.side_parking.step(self.odom_pose, time.monotonic())
            self.mecanum_pub.publish(twist)
        if self.side_parking.done and not self.park_done:
            self.park_done = True
            self.act_event('주차 이동 완료 (시간 기준)')
        if self.side_parking.failed:
            self.set_act('주차 중 멈춤 → 정지')

    def main(self):
        while self.is_running:
            time_start = time.time()
            try:
                image = self.image_queue.get(block=True, timeout=0.5)
            except queue.Empty:
                if not self.is_running:
                    break
                if self.start and self.start_park:
                    self.side_parking.cancel()
                    self.mecanum_pub.publish(Twist())
                    self.set_act('주차 중 카메라 끊김 → 정지')
                if self.start and self.right_entry.state == 'done' and not self.start_park:
                    self.stop = True
                    self.mecanum_pub.publish(Twist())
                    self.set_act('⑤ 카메라 끊김 → 정지')
                if self.start and self.right_entry.state not in ('ready', 'done'):
                    self.right_entry.state = 'failed'
                    self.mecanum_pub.publish(Twist())
                    self.set_act('⑤ 진입 중 카메라 끊김 → 정지')
                continue

            result_image = image.copy()
            if self.start and not self.start_light.done:
                self.run_start_light(result_image)   # [우리 팀] 출발 전 신호 확인 (끝나면 아래 주행으로)
            elif self.start:
                h, w = image.shape[:2]

                # obtain the binary image of the lane
                binary_image = self.lane_detect.get_binary(image)

                twist = Twist()

                twist.linear.x = self.normal_speed
                self.speed_note = None   # [우리 팀] 이번 화면에서 속도를 낮췄으면 그 이유 (행동 로그에 붙임)

                # If the robot detects a stop sign and a crosswalk, it will slow down to ensure stable recognition
                holding = self.update_crosswalk_hold()
                # P 접근과 주차 시작은 아래 한 경로에서만 판단한다.
                # 상자 크기/차량 방향 투영만으로 주차를 시작하던 우회 경로는 제거한다.

                # line following processing
                result_image, lane_angle, lane_x = self.lane_detect(binary_image, image.copy())  # the coordinate of the line while the robot is in the middle of the lane
                # [우리 팀] turn_rois='near' 이면 먼 띠를 빼고 가까운 두 띠로만 차선 위치 계산
                #   (먼 띠가 모서리를 미리 보고 일찍 도는 것 방지). 'all' 이면 원본과 같은 값.
                centers = self.lane_detect.last_centers
                far_only = False  # True 면 먼 띠로만 따라가는 중 → 커브 판단 안 함
                if self.turn_rois == 'near':
                    near = [c for c in centers[:2] if c >= 0]
                    lane_x = max(near) if near else -1
                    # [우리 팀] 가까운 띠가 다 비었는데 먼 띠에는 노란선이 있으면 그 값으로 계속 간다
                    #   (2026-11-10: ② 횡단보도 옆에서 near/mid=-1, far=45 → '놓침 정지'로 출발 못 함)
                    if lane_x < 0 and self.lost_use_far and len(centers) > 2 and centers[2] >= 0:
                        lane_x = centers[2]
                        far_only = True
                cv2.putText(result_image, f'lane_x={lane_x:.0f}{" (far)" if far_only else ""} near/mid/far={[int(c) for c in centers]} {self.lane_detect.last_source}',
                            (10, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
                # [우리 팀] 판자로 보고 뺀 곳을 하늘색 테두리로 표시 (board_exclude)
                board = self.lane_detect.last_board
                if board is not None and board.any():
                    contours = cv2.findContours(board, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
                    cv2.drawContours(result_image, contours, -1, (0, 255, 255), 1)
                cv2.putText(result_image, f'cross edge_y={self.cross_frame[0]:.0f}/{self.cross_stop_edge:.0f}',
                            (10, 425), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
                entry_command = None
                lane_follow = False   # [우리 팀] ④ 정지 뒤 교차로까지 노란선 따라 전진 중
                if not holding and not self.stop and self.start:
                    previous_entry = self.right_entry.state
                    near_x = max((c for c in centers[:2] if c >= 0), default=-1)
                    near_aligned = 0 <= near_x <= self.turn_threshold and abs(near_x - self.setpoint) <= 65
                    entry_command = self.right_entry.step(time.monotonic(), self.odom_pose, near_aligned)
                    if previous_entry != 'turn' and self.right_entry.state == 'turn' and self.odom_pose is not None:
                        # [우리 팀] 회전을 시작하는 순간 방향 → ⑤ 직진 방향 = 이 방향 - 90°
                        #   (03:15 주행: ④ 에 멈춘 순간 방향(102°)으로 기억해서 실제 회전 시작(98°)과 4~5° 틀어짐 → 왼쪽으로 밀림)
                        self.entry_heading = self.odom_pose[2]
                    if entry_command == LANE:
                        entry_command = None
                        lane_follow = True
                    if previous_entry == 'pending':
                        # [우리 팀] ④ 정지 뒤 방향 기억 (회전을 시작할 때 다시 잼, 그 전에 끝나면 이 값) → ⑤ 직진 방향 = 이 방향 - 90°
                        if self.odom_pose is not None and time.monotonic() - self.odom_pose[3] <= 0.75:
                            self.entry_heading = self.odom_pose[2]
                        self.start_turn = False
                        self.count_turn = 0
                        self.pid.clear()
                    if previous_entry != 'done' and self.right_entry.state == 'done':
                        self.entry_settle_until = time.time() + self.right_settle_sec
                        self.start_turn = False
                        self.count_turn = 0
                        self.park_armed = True
                        self.act_event('⑤ 가운데 길 진입 완료 → P 표지판 주차 허용')
                middle_active = (self.right_entry.state == 'done'
                                 and not self.start_park and not self.stop and not holding)
                middle_act = None
                if holding:
                    self.mecanum_pub.publish(Twist())
                    self.last_cmd_speed = 0.0
                    self.recent_speed.add(time.time(), 0.0)
                    self.smooth.reset()
                    self.start_straight.finish()   # 첫 횡단보도에 섬 → 이제부터 노란선 따라감
                    cv2.putText(result_image, 'CROSSWALK STOP', (10, 450),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
                if self.start_park:
                    self.park_action()
                elif entry_command is not None:
                    entry_twist = Twist()
                    entry_twist.linear.x, entry_twist.angular.z = entry_command
                    with self.lock:
                        if self.start:
                            self.mecanum_pub.publish(entry_twist)
                elif lane_follow and lane_x < 0:
                    # [우리 팀] 접근 중 노란선이 안 보이면(횡단보도 흰 줄 위 등) 멈추지 말고 천천히 직진 → 거리가 차야 회전
                    self.pid.clear()
                    entry_twist = Twist()
                    entry_twist.linear.x = 0.1
                    self.mecanum_pub.publish(entry_twist)
                elif middle_active:
                    now = time.monotonic()
                    with self.lock:
                        if not self.start:
                            self.mecanum_pub.publish(Twist())
                            continue
                        pose = self.odom_pose
                        if self.park_approach.origin is None and pose is not None:
                            heading = (self.entry_heading - math.pi / 2
                                       if self.entry_heading is not None else pose[2])
                            # [우리 팀] ⑤ 방향 보정 (2026-11-13 02:13 · 02:14 주행: ⑤ 에서 왼쪽으로 치우침 → 오른쪽으로)
                            heading = math.remainder(heading + math.radians(self.middle_heading_offset_deg), 2 * math.pi)
                            self.park_approach.start(pose, heading, now)
                        # [우리 팀] ⑤ 는 노란 경계를 따라가지 않고 ⑤ 방향으로 곧게 감 (공식 맵에서 곧은 길)
                        vx, wz, middle_act = self.park_approach.step(pose, now, self.normal_speed)
                        twist.linear.x, twist.angular.z = vx, wz
                        if self.park_approach.failed:
                            self.stop = True
                        else:
                            # [우리 팀] 주차 자리 = P 칸 너머 횡단보도에서 park_cross_stop 앞 (CrossParkGoal).
                            #   횡단보도가 화면 아래로 사라진 뒤에도 바퀴 기록(odom)으로 남은 거리를 감
                            progress = self.park_approach.coordinates(pose)[0]
                            # [우리 팀] P 깊이로 정한 자리가 있으면 그것, 없으면 횡단보도로 정한 자리 (예비)
                            remaining = self.sign_goal.remaining(progress) if self.park_ref == 'depth' else None
                            basis = 'P 깊이'
                            if remaining is None:
                                remaining, basis = self.park_goal.remaining(progress), '횡단보도'
                            if remaining is not None and self.park_found_speed > 0:
                                # [우리 팀] 자리를 정했으면 빠르게 (찾는 동안만 park_straight_speed)
                                twist.linear.x = max(twist.linear.x, min(self.normal_speed, self.park_found_speed))
                                remaining -= twist.linear.x * self.park_found_lead
                            if remaining is not None:
                                # [우리 팀] park_slow_dist 안에서만 감속. 0(기본) = 감속 없이 그 속도 그대로 가다가 자리에서 바로 정지
                                #   (2026-11-13 03:12 주행 뒤 사용자: "천천히 말고 쭉 가서 스탑")
                                if remaining < self.park_slow_dist:
                                    twist.linear.x = min(twist.linear.x, max(self.min_move_speed, remaining * 0.8))
                                middle_act = f'⑤ 주차 자리까지 {max(remaining, 0) * 100:.0f}cm ({basis} 기준)'
                                if remaining <= 0.02:
                                    twist = Twist()
                                    self.start_park = True
                                    self.stop = True
                                    side = (self.sign_goal.side_distance(self.park_side_base, self.park_side_ref_right,
                                                                        self.park_side_gain)
                                            if basis == 'P 깊이' else None)
                                    if side is not None:   # [우리 팀] P 옆 거리로 옆걸음 시간 정함
                                        self.side_parking.duration = side / max(self.side_parking.speed, 0.05)
                                    self.side_parking.start(pose, now)
                                    ref = (f'P 판 {self.sign_goal.sign_s:.2f}m' if basis == 'P 깊이'
                                           else f'횡단보도 {self.park_goal.cross_s:.2f}m')
                                    side_txt = (f', 옆걸음 {self.side_parking.duration * self.side_parking.speed * 100:.0f}cm'
                                                f' (P 옆 {self.sign_goal.right:+.2f}m)' if side is not None else '')
                                    self.act_event(f'주차 자리 도착 (⑤ {progress:.2f}m, {ref}{side_txt}) → 옆걸음 주차')
                        self.mecanum_pub.publish(twist)
                        if now - self.park_diag_t >= 0.5:
                            self.park_diag_t = now
                            self.get_logger().info(
                                f'[P접근] path={self.park_approach.path:.2f} '
                                f'park_x={self.park_x:.0f} cross_y={self.crosswalk_distance:.0f} '
                                f'cross_s={self.park_goal.cross_s} goal={self.park_goal.goal} '
                                f'sign_s={self.sign_goal.sign_s} sign_goal={self.sign_goal.goal} '
                                f'mode={self.park_approach.control_mode} '
                                f'route_pose={self.park_approach.coordinates(pose) if pose else None} '
                                f'heading={math.degrees(pose[2]) if pose else None} '
                                f'failed={self.park_approach.failed}')
                elif ((lane_x >= 0 or (self.corner_mode == 'smooth' and self.smooth_corner.active))
                      and not self.stop and not holding):
                    settling = time.time() < self.entry_settle_until   # ⑤ 진입 직후
                    smooth_z = None
                    self.searching = False
                    if lane_x >= 0:
                        self.lost_search.seen(lane_x)   # 노란선을 봄 → 찾기 끝, 마지막 위치 기억
                    # [우리 팀] 출발 ~ 첫 횡단보도: 출발 방향으로 곧게 (노란선 흔들림 · 가짜 모서리 무시)
                    straight_z = (self.start_straight.step(self.odom_pose)
                                  if not lane_follow and self.right_entry.state in ('ready',) else None)
                    if self.corner_mode == 'smooth':   # [우리 팀] 모서리를 핸들 돌리듯 연속으로 (모서리 도중 잠깐 놓쳐도 계속)
                        smooth_z = self.smooth_corner.update(
                            lane_x, time.time(),
                            straight_z is None and not far_only and not lane_follow and not settling)
                        self.start_turn = smooth_z is not None and self.smooth_corner.active
                        self.count_turn = 0
                    pose_now = self.fresh_pose()
                    yaw_now = pose_now[2] if pose_now is not None else None
                    self.corner_continue = False
                    if self.right_entry.state == 'ready' and not lane_follow and not settling:
                        self.corner_goal.update(time.time(), smooth_z is not None and self.smooth_corner.active,
                                                yaw_now, self.straight_hold.base, lane_x >= 0)
                    else:
                        self.corner_goal.reset()
                    if smooth_z is not None or self.start_turn or lane_x > self.turn_threshold:
                        # 모서리 도는 중 · 막 들어가는 중 (놓치면 찾기 허용)
                        #   (07:24: 모서리 확정 전 18° 만 돌고 놓쳐 9초 정지 → 문턱만 넘어도 기록)
                        self.corner_seen_t = time.time()
                    if straight_z is not None:
                        twist.angular.z = straight_z
                    elif smooth_z is not None:
                        twist.linear.x = self.corner_speed
                        twist.angular.z = smooth_z
                    elif self.corner_mode == 'smooth' and lane_x < 0 and self.corner_goal.turning(yaw_now):
                        # [우리 팀] 모서리 도중 놓쳤지만 아직 90° 안 됨 → 멈추지 말고 계속 돎 (CornerGoal)
                        twist.linear.x = self.corner_speed
                        twist.angular.z = -self.smooth_corner.max_rate
                        self.corner_continue = True
                    elif self.corner_mode == 'smooth' and lane_x < 0:
                        twist.linear.x = 0.0     # 모서리 도중 놓친 채 corner_lost_sec 이 지남 → 예전처럼 정지
                        twist.angular.z = 0.0
                    elif (self.corner_mode == 'smooth' and self.corner_goal.turning(yaw_now)
                          and lane_x >= self.setpoint):
                        # [우리 팀] 모서리가 덜 돈 채 끝났는데 노란선이 아직 오른쪽 → 90° 까지 이어서 돎 (꺾었다 풀었다 방지)
                        twist.linear.x = self.corner_speed
                        twist.angular.z = -self.smooth_corner.max_rate
                        self.corner_continue = True
                    elif self.corner_mode == 'smooth':
                        self.pid.SetPoint = self.setpoint
                        self.pid.update(lane_x)
                        twist.angular.z = common.set_range(self.pid.output, -self.steer_limit, self.steer_limit)
                        # [우리 팀] 직선(④ 전, 접근 · 진입 직후 아님)이면 자이로 방향으로 곧게 (StraightHold)
                        pose_now = self.fresh_pose()
                        if pose_now is not None and self.right_entry.state == 'ready' and not lane_follow and not settling:
                            self.straight_hold.set_base(self.start_straight.heading
                                                        if self.start_straight.heading is not None else pose_now[2])
                            hold_z = self.straight_hold.step(pose_now[2], lane_x, self.setpoint)
                            if hold_z is not None:
                                twist.angular.z = hold_z
                    elif lane_x > self.turn_threshold and not far_only and not lane_follow and not settling:  # [우리 팀] 원본 150. 접근 중 · 진입 직후엔 모서리 꺾기 안 함
                        twist.linear.x = self.corner_speed
                        self.count_turn += 1
                        if self.count_turn > 5 and not self.start_turn:
                            self.start_turn = True
                            self.count_turn = 0
                            self.start_turn_time_stamp = time.time()
                        # [우리 팀] 속도에 맞춰 꺾는 세기도 올림 → 어떤 속도든 0.1 일 때와 같은 반지름(약 22cm)으로 돎
                        #   (2026-11-11 속도 0.2 주행: -0.45 그대로라 반지름 44cm 로 크게 돌다 노란선 놓침)
                        twist.angular.z = -min(1.2, 0.45 * self.turn_scale)  # turning speed
                    else:  # use PID algorithm to correct turns on a straight road
                        self.count_turn = 0
                        if time.time() - self.start_turn_time_stamp > 2 / self.turn_scale and self.start_turn:
                            self.start_turn = False
                        if self.start_turn:
                            twist.linear.x = self.corner_speed
                        if not self.start_turn:
                            self.pid.SetPoint = self.setpoint  # [우리 팀] 원본 130
                            self.pid.update(lane_x)
                            lim = self.steer_limit  # [우리 팀] 원본 0.1
                            # [우리 팀] 노란선 핸들(PID)은 속도와 상관없이 그대로 (02:58 주행: 속도 비례로 2배 키웠더니
                            #   핸들 중간값 0.047 → 0.274, 좌우로 크게 뒤집힘 1 → 15번 = 와리가리) → 모서리 꺾기만 비례
                            twist.angular.z = common.set_range(self.pid.output, -lim, lim)
                    # [우리 팀] 핸들: 노란선 PID 일 때만 부드럽게 (모서리 꺾기는 그대로, 끝나면 0 에서 다시)
                    if straight_z is not None:
                        pid_active = True       # 방향 고정 직진도 핸들 부드럽게
                    elif self.corner_mode == 'smooth':
                        pid_active = smooth_z is None
                    else:
                        pid_active = not self.start_turn and not (lane_x > self.turn_threshold and not far_only
                                                                  and not lane_follow and not settling)
                    twist.angular.z = self.smooth.steer(twist.angular.z, pid_active)
                    # [우리 팀] 빠를 때만: 모서리 앞뒤 · 횡단보도 정지 자리 앞에서 속도 낮춤 (speed_guard.py)
                    #   직선은 그대로 빠르게. 낮출 때는 예전에 맞춰 둔 속도(모서리 corner_speed, 횡단보도 cross_slow_speed)로
                    in_corner = self.start_turn or (lane_x > self.turn_threshold and not far_only
                                                    and not lane_follow and not settling)
                    # [우리 팀] smooth 모서리: 감속도 모서리가 '확정'(corner_confirm 장 연속)됐을 때만
                    #   (2026-11-16 06:17 0.6 주행: corner_confirm 3 은 핸들에만 적용 → 직선에서 노란선이 문턱을 1장만
                    #    넘어도 0.6 → 0.3 으로 뚝 · corner_exit_sec 뒤 다시 0.6 = '말타기'). corner_slow_confirmed:=false 면 예전
                    if self.corner_mode == 'smooth' and self.corner_slow_confirmed:
                        in_corner = self.start_turn or smooth_z is not None
                    far_x = centers[2] if len(centers) > 2 else -1
                    corner_zone = self.corner_slow.update(time.time(), in_corner, far_x)
                    if corner_zone is not None and twist.linear.x > self.corner_speed:
                        twist.linear.x = self.corner_speed
                        self.speed_note = f'모서리 {corner_zone} 감속'
                    pose = self.odom_pose
                    remaining = self.cross_dist.remaining(pose[:2]) if pose is not None else None
                    cap = cross_speed_cap(remaining, self.cross_slow_dist, self.cross_slow_speed)
                    if cap is not None and twist.linear.x > cap:
                        twist.linear.x = cap
                        self.speed_note = '횡단보도 앞 감속'
                    # [우리 팀] 모서리 꺾는 중이면 corner_speed 로 바로 (천천히 줄이면 빠른 채로 꺾어 크게 돎)
                    corner_brake = self.corner_brake and (smooth_z is not None or in_corner)
                    twist.linear.x = self.smooth.speed(twist.linear.x, time.time(), corner_brake)   # [우리 팀] 부드러운 가감속
                    self.mecanum_pub.publish(twist)
                    self.last_cmd_speed = twist.linear.x
                    self.recent_speed.add(time.time(), twist.linear.x)
                else:
                    self.pid.clear()
                    self.smooth.reset()
                    # [우리 팀] 노란선을 놓치면 정지 (원본은 아무 명령도 안 보내서 마지막 명령을 계속함)
                    #   모서리에서 · 막 돈 뒤에 놓쳤으면 제자리에서 돌며 찾기 (LostSearch), 직선에서는 예전처럼 정지
                    search_z = None
                    pose_now = self.fresh_pose()
                    yaw_now = pose_now[2] if pose_now is not None else None
                    self.corner_goal.update(time.time(), False, yaw_now, self.straight_hold.base, False)
                    self.corner_continue = (lane_x < 0 and not self.stop and not holding
                                            and self.right_entry.state == 'ready'
                                            and self.corner_goal.turning(yaw_now))
                    if self.corner_continue:
                        # [우리 팀] 모서리 도중 노란선 놓침 → 다음 90° 방향까지 멈추지 말고 계속 돎 (CornerGoal)
                        twist = Twist()
                        twist.linear.x = self.corner_speed
                        twist.angular.z = -self.smooth_corner.max_rate
                        self.mecanum_pub.publish(twist)
                        self.recent_speed.add(time.time(), twist.linear.x)
                    elif lane_x < 0 and not self.stop and not holding and (
                            self.lost_search.start is not None
                            or time.time() - self.corner_seen_t < self.lost_search_after):
                        search_z = self.lost_search.step(time.time())
                    self.searching = search_z is not None
                    if self.searching:
                        twist = Twist()
                        twist.angular.z = search_z
                        self.mecanum_pub.publish(twist)
                    elif self.stop_when_lost and lane_x < 0:
                        self.mecanum_pub.publish(Twist())

                # [우리 팀] ④ → ⑤ 우회전 중 · 진입 직후: 노란선 위치 · 돈 각도를 0.2초마다 로그 ([우회전])
                entry_state = self.right_entry.state
                if (lane_follow or entry_command is not None or time.time() < self.entry_settle_until)                         and time.time() - self.entry_log_t >= 0.2:
                    self.entry_log_t = time.time()
                    yaw = math.degrees(self.odom_pose[2]) if self.odom_pose is not None else float('nan')
                    phase = '진입 직후' if entry_state == 'done' else entry_state
                    if entry_state == 'approach':
                        phase += f' {self.right_entry.moved * 100:.0f}/{self.right_entry.goal() * 100:.0f}cm'
                    self.get_logger().info(
                        f'[우회전] {phase} 돈각 {math.degrees(self.right_entry.turned):.0f} 방향 {yaw:.0f} '
                        f'near/mid/far={[int(c) for c in centers]} lane_x={lane_x:.0f}{" (far)" if far_only else ""}')
                # [우리 팀] 지금 하는 행동 한 줄 (위의 판단 결과를 사람 말로). 위에 있을수록 우선
                if self.start_park:
                    act = ('주차 이동 완료 (시간 기준)' if self.park_done else
                           '주차 실패 → 정지' if self.side_parking.failed else '주차 중 (P)')
                elif holding:
                    act = ('신호등 정지 → 초록불 대기' if self.signal_waiting
                           else '횡단보도 정지 → 신호 색 확인 중' if time.time() >= self.hold_until
                           else f'횡단보도 정지 ({self.cross_stop_sec:g}초)')
                elif lane_follow:
                    act = '④ 정지 후 노란선 따라 교차로까지'
                elif entry_command is not None:
                    act = {
                        'approach': '④ 정지 후 교차로까지 전진',
                        'turn': '④ → ⑤ 우회전 중',
                        'acquire': '⑤ 진입 후 노란선 찾는 중',
                        'failed': '⑤ 진입 실패 (위치·노란선 확인) → 정지',
                    }.get(self.right_entry.state, '정지')
                elif middle_act is not None:
                    act = middle_act
                elif self.stop:
                    act = ('⑤ ' + self.park_approach.failed + ' → 정지'
                           if self.park_approach.failed else '정지')
                elif lane_x < 0:
                    act = ('모서리 노란선 안 보임 → 다음 방향(90°)까지 계속 돎' if self.corner_continue
                           else '노란선 놓침 → 돌며 찾는 중' if self.searching
                           else '노란선 놓침 → 정지' if self.stop_when_lost else '노란선 놓침')
                elif self.start_turn or (lane_x > self.turn_threshold and not far_only):
                    act = '모서리 우회전'
                elif far_only:
                    act = '가까운 노란선 안 보임 → 먼 선 보고 주행'
                elif self.speed_note:
                    act = f'차선 따라 주행 ({self.speed_note})'   # [우리 팀] 예: 모서리 앞 감속 · 횡단보도 앞 감속
                else:
                    act = '차선 따라 주행'
                self.set_act(act)

             
                if self.objects_info:
                    for i in self.objects_info:
                        box = i.box
                        class_name = i.class_name
                        cls_conf = i.score
                        cls_id = self.classes.index(class_name)
                        color = colors(cls_id, True)
                        plot_one_box(
                            box,
                            result_image,
                            color=color,
                            label="{}:{:.2f}".format(class_name, cls_conf),
                        )

            else:
                time.sleep(0.01)

            
            bgr_image = cv2.cvtColor(result_image, cv2.COLOR_RGB2BGR)
            if self.display:
                self.fps.update()
                bgr_image = self.fps.show_fps(bgr_image)

            
            self.result_publisher.publish(self.bridge.cv2_to_imgmsg(bgr_image, "bgr8"))

           
            time_d = 0.03 - (time.time() - time_start)
            if time_d > 0:
                time.sleep(time_d)
        self.mecanum_pub.publish(Twist())
        rclpy.shutdown()


    # Obtain the target detection result
    def get_object_callback(self, msg):
        # [우리 팀] 우리 판 yolo_detect.py 는 YOLO 화면마다 메시지 하나(물체 전부, 없으면 빈 목록)를 보냄
        self.process_objects(list(msg.objects), time.time())

    def process_objects(self, objects, now):
        """한 YOLO 화면의 물체 전부로 횡단보도·신호등·표지판 상태를 갱신"""
        self.objects_info = objects
        nearest = None
        lights = []
        note = {}   # [우리 팀] 판단 로그: 물체 → 판단 (id 로 구분)
        rights = []  # [우리 팀] 믿을 만한 우회전 표지판 → 같은 화면의 횡단보도 거리를 안 뒤 판단 (아래)
        # [우리 팀] 횡단보도에 멈춰 있는 중(1초 정지 · 신호 대기)이고 아직 ④ 우회전 전 → 이때 본 표지판도 씀
        stopped = (self.hold_until > 0 or self.signal_waiting) and self.right_entry.state == 'ready'
        for obj in objects:
            name = obj.class_name
            x1, y1, x2, y2 = obj.box
            w = obj.width or 640
            cx = (x1 + x2) / 2
            if name == 'right':
                if not self.cross_armed and not stopped:
                    note[id(obj)] = '무시(횡단보도 정지 준비 전)'
                    continue
                t_photo = now - self.cross_dist.lag
                turn = turn_rate_at(list(self.yaw_hist), t_photo)
                if self.sign_max_turn > 0 and turn is not None and turn > self.sign_max_turn:
                    note[id(obj)] = f'무시(도는 중 {turn:.0f}°/초 — 번진 사진)'
                    continue
                near, why = sign_is_near(list(self.depth_frames), t_photo, obj.box,
                                         (obj.width or 640, obj.height or 480), self.depth_fx, self.depth_cx,
                                         self.park_sign_valid, self.right_sign_max_dist)
                if near:   # 깊이로 멀다고 잰 것만 버림 (기본 꺼짐). 어디서 봤는지는 화면을 다 본 뒤 판단
                    rights.append((obj, why))
                else:
                    note[id(obj)] = f'무시({why})'
            elif name == 'park':
                if self.park_armed:
                    self.park_x = cx
                    note[id(obj)] = '사용(주차: P 보임)'
                    if (self.park_ref == 'depth' and self.right_entry.state == 'done'
                            and not self.start_park and obj.score >= 0.5):
                        note[id(obj)] += self.measure_park_depth(obj, now)
                else:
                    note[id(obj)] = '무시(주차 허용 전)'
            elif name in ('red', 'yellow', 'green'):
                lights.append(obj)
            elif name == 'crosswalk':
                # 주행 방향 앞을 가로지르는 넓은 박스만 후보로 삼는다.
                if not w * self.cross_front_ratio < cx < w * (1 - self.cross_front_ratio):
                    note[id(obj)] = '무시(옆쪽)'
                    continue
                if not x1 <= w / 2 <= x2:
                    note[id(obj)] = '무시(화면 가운데에 안 걸침)'
                    continue
                if x2 - x1 < self.cross_min_aspect * max(1, y2 - y1):
                    note[id(obj)] = f'무시(좁음 {x2 - x1}x{y2 - y1})'
                    continue
                if nearest is not None and y2 <= nearest.box[3]:
                    note[id(obj)] = '무시(더 먼 횡단보도)'
                    continue
                if nearest is not None:
                    note[id(nearest)] = '무시(더 먼 횡단보도)'
                nearest = obj
                note[id(obj)] = f'사용 아래끝 {y2}' + (' (정지선 안)' if y2 >= self.cross_stop_edge else '')

        edge = nearest.box[3] if nearest is not None else 0.0
        d = None
        if nearest is not None:
            # [우리 팀] 실제 거리로 바꿔 기록 (화면 맨 아래에 닿으면 앞쪽 끝이 안 보여 거리 못 씀)
            d = self.cross_dist.measure(edge, now)
            note[id(nearest)] = note.get(id(nearest), '사용') + (f' 거리 {d * 100:.0f}cm' if d is not None else ' (화면 아래 닿음)')
            if self.right_entry.state == 'done' and not self.start_park and self.park_x > 0:
                # [우리 팀] ⑤ 에서 P 를 본 뒤: 사진 찍은 순간 차 위치(⑤ 진행 거리) + 횡단보도 거리 → 주차 자리
                with self.lock:
                    photo = self.cross_dist.pose_at(now - self.cross_dist.lag)
                    progress = (self.park_approach.coordinates(photo)[0]
                                if photo is not None and self.park_approach.origin is not None else None)
                    self.park_goal.seen(d, progress)
                note[id(nearest)] += ' → ' + self.park_goal.note
        # [우리 팀] ④ 우회전 표지판: 횡단보도 바로 앞 화면 · 정지 중에 본 것만 우회전, 멀리서 본 건 힌트 (right_sign.py)
        for obj, why in rights:
            note[id(obj)] = self.right_sign.seen(now, obj.score, d, stopped) + why
        self.crosswalk_distance = ((nearest.box[1] + edge) / 2 if nearest is not None else 0.0)
        if nearest is not None:
            self.cross_box = (float(nearest.box[3]), float(nearest.box[1]), now)
        self.cross_frame = (edge, now)

        # 신호등 색은 정지선 가까운 횡단보도와 함께 보이거나(정지 · 다가가는 중 포함) 신호 대기 중일 때만 셈
        self.traffic_signs_status = max(lights, key=lambda obj: obj.score, default=None)
        color = (self.traffic_signs_status.class_name
                 if self.traffic_signs_status is not None
                 and (edge >= self.cross_stop_edge or self.signal_waiting or self.cross_stopping) else None)
        previous, count, stamp = self.signal_sample
        count = (count + 1 if color == previous and now - stamp <= self.yolo_window else 1) if color else 0
        self.signal_sample = (color, count, now)
        # [우리 팀] 출발 전 신호 확인용: 횡단보도와 상관없이 점수 높은 신호 색을 연속으로 셈
        good = [o for o in lights if o.score >= self.start_light_conf]
        start_color = max(good, key=lambda o: o.score).class_name if good else None
        p_color, p_count, p_stamp = self.start_light_sample
        s_count = ((p_count + 1 if start_color == p_color and now - p_stamp <= self.yolo_window else 1)
                   if start_color else 0)
        self.start_light_sample = (start_color, s_count, now)
        if self.yolo_log:
            self.log_yolo_frame(objects, note, lights, color, count, edge)

    def run_start_light(self, result_image):
        """[우리 팀] 출발 전 신호 확인: 제자리에서 신호를 보고(안 보이면 좌우로 찾고) 초록불이면 출발"""
        now = time.time()
        color, count, stamp = self.start_light_sample
        recent = now - stamp <= self.yolo_window
        seen = color if recent and count >= 1 else None
        confirmed = color if recent and count >= self.signal_confirm else None
        pose = self.odom_pose
        yaw = pose[2] if pose is not None and time.monotonic() - pose[3] <= 0.75 else None
        wz, act = self.start_light.step(now, yaw, seen, confirmed)
        twist = Twist()
        twist.angular.z = wz
        with self.lock:
            if self.start:
                self.mecanum_pub.publish(twist)
        if self.start_light.done:
            self.act_event('초록불 → 출발')
            self.pid.clear()
        else:
            self.set_act(act)
        cv2.putText(result_image, 'START: ' + self.start_light.state, (10, 450),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
        for i in self.objects_info:
            plot_one_box(i.box, result_image, color=colors(self.classes.index(i.class_name), True),
                         label="{}:{:.2f}".format(i.class_name, i.score))

    def log_yolo_frame(self, objects, note, lights, color, count, edge):
        """[우리 팀] YOLO 화면 하나의 판단을 한 줄로: 무엇을 봤고 → 썼는지 / 왜 무시했는지"""
        if not objects:
            if not self.yolo_log_empty:   # 빈 화면은 바뀔 때 한 번만
                self.get_logger().info('[YOLO판단] 아무것도 안 보임')
            self.yolo_log_empty = True
            return
        self.yolo_log_empty = False
        best = self.traffic_signs_status
        for obj in lights:
            if obj is not best:
                note[id(obj)] = '무시(더 낮은 점수의 신호)'
            elif color:
                note[id(obj)] = f'신호 {count}/{self.signal_confirm}' + (' 확정' if count >= self.signal_confirm else '')
            else:
                note[id(obj)] = (f'무시(정지선 횡단보도 없음: 아래끝 {edge:.0f} < {self.cross_stop_edge:.0f})'
                                 if edge else '무시(정지선 횡단보도 없음)')
        parts = [f'{o.class_name} {o.score:.2f} → {note.get(id(o), "표시만")}' for o in objects]
        state = ' [신호 대기 중]' if self.signal_waiting else ' [정지 중]' if self.cross_stopping else ''
        self.get_logger().info('[YOLO판단] ' + ' | '.join(parts) + state)


def main():
    node = SelfDrivingNode('self_driving')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
 
if __name__ == "__main__":
    main()
