import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from self_driving.light_launch import light_arguments, start_lights

def launch_setup(context):
    compiled = os.environ['need_compile']
    start = LaunchConfiguration('start', default='true')
    start_arg = DeclareLaunchArgument('start', default_value=start)
    only_line_follow = LaunchConfiguration('only_line_follow', default='false')
    only_line_follow_arg = DeclareLaunchArgument('only_line_follow', default_value=only_line_follow)
    # [우리 팀] 표지판 모델 이름을 실행할 때 고를 수 있게 함
    #   기본(강사님 모델): ros2 launch self_driving self_driving.launch.py
    #   우리 모델:         ros2 launch self_driving self_driving.launch.py model:=traffic_sign_custom
    model_arg = DeclareLaunchArgument('model', default_value='traffic_signs_640s_7_0')
    model = LaunchConfiguration('model', default='traffic_signs_640s_7_0').perform(context)
    # [우리 팀] YOLO 는 표지판을 "번호"로 알려 주고, 이 목록이 번호 → 이름을 정함.
    #   그래서 목록 순서가 모델을 학습할 때의 순서와 반드시 같아야 함.
    if model == 'traffic_signs_640s_7_0':
        # 강사님 원본 모델 (6종)
        classes = ['go', 'right', 'park', 'red', 'green', 'crosswalk']
    else:
        # 우리 모델: Roboflow 로 내보내면 알파벳순 (2026-11-10 v3 부터 8종)
        #   corner_right = 바닥에 그려진 우회전 화살표 (표지판 right 와 따로 학습)
        #   ⚠ 7종짜리 옛 모델(v1·v2)을 쓰면 번호가 밀림 → v3 이후 모델만 사용
        classes = ['corner_right', 'crosswalk', 'go', 'green', 'park', 'red', 'right', 'yellow']
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
        package_share_directory = get_package_share_directory('yolov5_ros2')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        package_share_directory = '/home/ubuntu/ros2_ws/src/yolov5_ros2'

    depth_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/depth_camera.launch.py')),
    )
    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
        condition=IfCondition(LaunchConfiguration('start_controller', default='true')),
    )

    web_video_server_node = Node(
        package='web_video_server',
        executable='web_video_server',
        output='screen',
    )
    # [우리 팀] YOLO 입력 크기 (기본 416, 원본 640). web_ui 추가 설정에 yolo_size:=640 처럼 넣어 비교 가능
    #   ⚠ 파이의 yolo_detect.py 가 우리 판(mobile_robot/yolov5_ros2_patch)이어야 적용됨 → send_to_robot.cmd
    yolo_size_arg = DeclareLaunchArgument('yolo_size', default_value='416')
    yolo_size = int(LaunchConfiguration('yolo_size', default='416').perform(context))
    yolov5_node = Node(
        package='yolov5_ros2',
        executable='yolo_detect',
        output='screen',
        parameters=[{'classes': classes},
            {"device": "cpu",
            "model": model,
            "img_size": yolo_size,
            "image_topic": "/ascamera/camera_publisher/rgb0/image",
            "camera_info_topic": "/camera/camera_info",
            "camera_info_file": f"{package_share_directory}/config/camera_info.yaml",
            # "show_result": True,
            "pub_result_img": True}]
    )

    # [우리 팀] 원본은 package='example' — 우리 패키지(self_driving)의 노드를 실행하도록 변경
    # [우리 팀] 차선 따라가기·횡단보도 정지 조정 인자
    #   기본값 = 우리 트랙에서 시험해서 잘 된 값 (원본: largest/all/130/150/0.1/false)
    #   예) ros2 launch self_driving self_driving.launch.py turn_threshold:=180 cross_stop_edge:=300
    lane_defaults = {
        'button_start': 'false',     # true면 초기화 뒤 보드 시작 버튼을 기다림
        'right_sign_max_dist': '0',   # ④ 우회전 표지판 깊이 거리 한도(m). 0 = 끔 (기본)
                                      #   2026-11-16 02:45: 진짜 ④ 표지판은 횡단보도 너머라 정지 직전 약 2.0m → 1.5 는 진짜를 막음.
                                      #   02:08 착각은 가까운 직진 표지판이라 거리로는 못 막음 → sign_max_turn(번진 사진 무시)만 씀
        'sign_max_turn': '30',        # 이보다 빠르게(°/초) 도는 중 찍힌 사진의 우회전 표지판은 안 믿음 (번짐 착각). 0 = 끔
        'wait_start': 'false',       # true면 준비만 끝내고 서서 기다림 → web_ui 가 출발 신호(~/set_running). 10초 안 출발용
        'start_button_id': '1',      # 실물 보드에서 ID 확인 필요
        'start_button_state': '1',   # 실물 버튼 메시지에서 짧게 누름 값 확인 필요
        'speed': '0.1',               # 주행 속도(m/s). web_ui 실행 칸에서 고름. 원본 0.1
        'corner_speed': '0.3',        # 바깥 모서리 회전 속도. 일반 속도보다 높으면 일반 속도로 제한  [11-16 웹 0.6 확정: 0.4 → 0.3]
                                      #   2026-11-16: 0.2 → 0.4 → (step 에서 끊겨 0.3) → smooth 로 0.4 다시: 03:20 완주 40초 · 놓침 0 (사용자 확정)
        'corner_mode': 'smooth',      # 모서리 꺾는 방식. smooth = 넘자마자 · 끊김 없이 (2026-11-16 03:20 확정), step = 예전(5장 연속이면 최대로)
        'corner_confirm': '2',        # smooth: 노란선이 threshold 를 넘은 화면이 이만큼 연속이어야 모서리 시작 (가짜 모서리 막기, 2026-11-16 03:32)
        'corner_slow_confirmed': 'true',  # smooth: 모서리 감속(0.6 → corner_speed)도 corner_confirm 장 연속 뒤에만. false = 1장만 넘어도 감속(예전, 직선 '말타기')
        'start_straight': 'true',     # 출발 ~ 첫 횡단보도 정지까지 출발 방향으로 곧게 (노란선 안 봄). false = 예전처럼 노란선 따라감
        'start_straight_max': '1.5',  # 출발 방향 직진 최대 거리(m). 넘으면 노란선 따라가기로
        'straight_hold': 'true',      # 직선에서 자이로 방향(출발 방향 + 90° 배수)으로 곧게, 노란선은 옆 위치만. false = 노란선 PID 만(예전)
        'straight_hold_window': '20', # 목표 방향에서 이 각도(°) 안일 때만 직선으로 봄 (모서리 도는 중엔 안 씀)
        'straight_hold_lane_gain': '0.0015',  # 노란선 1px 벗어날 때 더하는 회전 (60px → 0.09)
        'straight_hold_lane_limit': '0.15',   # 노란선 옆 보정 최대 (rad/s). 방향 보정이 주인공. 0.15 면 코스가 6° 비뚤어도 따라감
        'straight_hold_max_lane_px': '0',  # 노란선이 이만큼(px) 넘게 밀리면 방향 고정을 쉬고 노란선 PID 로(가짜 모서리 막기). 0 = 끔  [11-16 08:48 상태로 → 0(언제나 방향 고정)]
        'corner_gyro': 'false',        # 모서리 도중 노란선을 놓쳐도 다음 직선 방향(90°)까지 멈추지 않고 계속 돎. false = 예전(놓치면 정지 · 찾기)  [11-16 09:11 · 09:13 ② 뒤 코너에서 섬 진입 · 10초 정지 → 끔(08:48 상태)]
        'corner_gyro_done': '8',      # 목표 방향까지 이 각도(°) 안이면 모서리 끝 → 직선 방향 고정으로
        'corner_gyro_timeout': '3.0', # 모서리 시작 뒤 이 초가 지나면 목표 버림 (안전)
        'lost_search': 'true',        # 모서리에서 · 막 돈 뒤 노란선을 놓치면 제자리에서 돌며 찾기 (2026-11-16 7~12초 정지). false = 정지
        'lost_search_rate': '0.6',    # 찾을 때 도는 빠르기(rad/s, 약 34°/초)
        'lost_search_sec': '1.5',     # 먼저 마지막 노란선 쪽으로 이 초, 못 찾으면 반대쪽으로 2배, 그래도 없으면 정지
        'lost_search_after': '2.0',   # 모서리를 돈 뒤 이 초 안에 놓쳤을 때만 찾기 (직선에서 놓치면 예전처럼 정지)
        'corner_full_px': '60',       # smooth: 노란선이 turn_threshold 보다 이만큼(px) 더 가면 최대로 꺾음
        'corner_min_ratio': '1',      # smooth: 모서리 막 시작할 때 최대의 이 비율로 꺾음 (1 = 바로 최대로 '확', 03:20 확정)
        'corner_exit_px': '20',       # smooth: 노란선이 setpoint + 이만큼(px) 안으로 돌아오면 모서리 끝
        'corner_lost_sec': '0.6',     # smooth: 모서리 도중 노란선을 놓쳐도 이 초 동안 하던 대로 돎
        'corner_ramp_sec': '0',       # smooth: 회전 세기를 0 ↔ 최대 바꾸는 데 걸리는 시간(초). 0 = 한 번에 (03:20 확정)
        'speed_turn_scale': 'true',   # 모서리 꺾기(-0.45)를 속도에 비례해서 키움 (0.2 면 2배 → 0.1 일 때와 같은 반지름). 노란선 핸들은 그대로
        'right_entry_advance': '0.60',  # ④ 우회전: 횡단보도 거리를 못 쟀을 때 정지 뒤 노란선 따라 갈 거리(m). 정지선 → 횡단보도 앞 약 77cm + 폭 + 여유
        'right_entry_after': '-0.36',  # (… -0.03(반지름 21) → 03:15 그림: 일찍부터 크게 둥글게 · 10cm 덜 내려가게 → 반지름 45cm 에 맞춰 -0.36) → 03:09 '반경 길어, 샤프하게' 반지름 21cm → -0.03) ④ 우회전: 카메라가 횡단보도 끝(먼 쪽)을 지난 뒤 더 갈 거리(m). 멈출 때 상자로 실제 거리를 재서 씀. 일찍 돌면 늘리기
        'right_entry_max': '1.40',    # ④ 우회전: 잰 거리가 아무리 커도 이 이상(m)은 안 가고 돎 (상자가 먼 횡단보도까지 잡은 경우 대비)
        'right_turn_speed': '0.25',   # ④ → ⑤ 회전하는 동안 앞으로 가는 속도(m/s). 0 = 제자리
        'right_turn_rate': '1.1',     # ④ → ⑤ 회전 세기(rad/s). 반지름 ≈ 0.25 / 1.1 ≈ 23cm  [11-16 사용자 '확 깎아': 0.80(31cm) → 1.1, 왼쪽 섬 밟음]
                                      #   (2026-11-11 06:22 웹 추가 설정으로 시험 → 진입 잘 됨. 버튼 출발도 같은 값이 되게 기본값으로 옮김.
                                      #    예전 0.2 / 0.44 ≈ 45cm, 21cm 는 깊이 가서 확 꺾음)
        'right_turn_ref_speed': '0',  # 주행 속도가 이보다 빠르면 ④ 회전도 그만큼 빠르게(반지름 31cm 그대로, 세기 한도 1.2). 0 = 끔  [11-16 웹 0.6 확정: 0.4 → 0]
        'right_turn_min_deg': '80',   # 이만큼 돈 뒤부터 ⑤ 노란선이 보이면 회전 끝 → 평소 주행 (시뮬레이션: 60 은 19° 비뚤게 넘겨줌, 80 은 13° 이내)
        'right_turn_max_deg': '110',  # 이만큼 돌아도 노란선이 없으면 회전 멈추고 직진하며 찾기 (25cm 안에 못 찾으면 진입 실패 정지)
        'right_turn_target_deg': '90',  # 이만큼 돌면 선이 안 보여도 회전 끝 → 평소 주행 (2026-11-11: 선 기다리다 101~121° 까지 넘어감). 0 = 끔
        'right_settle_sec': '2.0',    # ⑤ 진입 직후 이 초 동안 '모서리 우회전' 꺾기 끔 (진입하자마자 한 번 더 꺾어 31° 넘어감)
        'lane_pick': 'leftmost',      # 가장 왼쪽 노란선(바깥 테두리)만 따라가기 (원본 largest)
        'yellow_strict_b': '155',     # 노란선만: 먼저 B>=155 로 찾고 못 찾은 띠만 원래 기준(B>=132). 0 = 끔(원본). 판자 B≈147, 선 B≈172
        'board_exclude': 'true',      # 나무 판자(판자색 + 꽉 찬 네모 덩어리)를 노란선 후보에서 빼기. 화면에 하늘색 테두리
        'turn_rois': 'near',          # 먼 띠 제외 → 모서리 전에 미리 돌지 않기 (원본 all)
        'setpoint': '130',            # 차선 가운데일 때 노란선 x
        'turn_threshold': '170',      # 이보다 크면 커브 (원본 150)
        'steer_limit': '0.3',         # PID 조향 최대값 (rad/s). 원본 0.1 은 크게 틀어지면 못 돌아옴 (2026-11-10 주행)
        'pid_p': '0.0033',             # P: 노란선 1px 벗어날 때 회전 0.005 rad/s (20px → 0.1, 60px → 0.3). 원본 0.4  [11-16 웹 0.6 확정: 0.005 → 0.0033]
        'pid_i': '0.0',               # I: 쓰지 않음
        'pid_d': '0.0007',             # D: 노란선이 1초에 100px 움직이면 0.1 rad/s 로 반대로 잡아 줌 (출렁임 줄이기). 원본 0.05  [11-16 웹 0.6 확정: 0.001 → 0.0007]
                                      #   2026-11-16: 0.0005 → 0.001 로 0.4 직선 흔들림 1m당 32° → 8.9° (03:01, 사용자 확정)
        'stop_when_lost': 'true',     # 노란선 놓치면 정지 (원본 false)
        'lost_use_far': 'true',       # 가까운 띠가 비면 먼 띠로 조향만 하고 계속 감 (횡단보도 옆에서 멈춰 버림 방지)
        'park_after_right': 'true',   # ④ 우회전 횡단보도를 지난 뒤에만 P 주차 (② 에서 주차해 버림 방지)
        'cross_stop_edge': '280',     # 횡단보도 박스 아래쪽 y 가 이 이상이면 "정지선" (④ 우회전 횡단보도 · odom 없을 때 · 신호등 색 세기)
        'cross_min_aspect': '1.5',    # 가로로 넓은 횡단보도만 인정
        'yolo_window': '1.5',         # "연속으로 봤다"로 칠 YOLO 화면 간격(초). YOLO 는 약 0.9초에 한 화면 → 원래 0.75 는 거의 안 채워짐
        'cross_stop_sec': '1.0',      # 횡단보도에서 신호와 상관없이 처음에 꼭 멈추는 시간(초)
        'signal_confirm': '2',        # 같은 신호 색을 YOLO 화면 이 횟수 연속으로 봐야 확정 (원래 3 ≈ 2.7초라 1초 정지 안에 못 채움)
        'signal_decide_sec': '3.0',   # 정지 시간이 끝나도 빨간·노란불이 보이는데 확정 전이면 이 초까지 더 서서 확인 (0 = 끔)
        'sign_memory': '3.0',         # 횡단보도 바로 앞에서 우회전 표지판을 본 뒤 몇 초 안에 멈추면 ④ 로 설지
        # [우리 팀] ④ 우회전 표지판을 "어디서 봤나"로 판단 (right_sign.py, 2026-11-16 02:54 · 3구역 착각 위험)
        'right_near_dist': '0.8',     # 같은 화면의 횡단보도가 이 거리(m) 안일 때 본 표지판만 바로 ④ (3구역은 0번, ④ 는 45~69cm)
        'right_hint_sec': '5.0',      # 멀리서 본 표지판(힌트) 뒤 이 초 안에 멈추면 정지를 늘려 다시 봄
        'right_stop_min_score': '0.5',  # 횡단보도에 멈춰 있는 동안 이 점수 이상 보이면 정지 끝에 ④ 우회전 (02:45 ④ 정지 중 0.53 · 0.77)
        'right_min_stop': '4',        # ④ 우회전은 횡단보도 이 번째 정지부터만 인정(① ② ③ 에서는 우회전 표지판 무시). 0 = 끔. 11-16 07:28 팔 앞 오인식 → ③ 에서 우회전
        'right_look_sec': '1.0',      # 힌트만 있고 정지 중에 확인 못 했을 때 더 서서 볼 시간(초). 0 = 안 늘림
        'cross_front_ratio': '0.15',  # 화면 좌우 끝 이 비율 안쪽의 횡단보도만 사용 (옆 횡단보도 무시)
        # [우리 팀] 횡단보도를 실제 거리로 멈추기 (cross_distance.py, 2026-11-11)
        #   상자 아래끝 y → 바닥 거리 D = cross_dist_k / (y - cross_dist_y0) [m] (주행 기록 3개로 맞춤: y 280 → 79cm, 400 → 42cm)
        #   odom 으로 (D - cross_stop_dist) 가서 정지, 멈춘 뒤 cross_lock_dist 갈 때까지 횡단보도 무시 (두 번 정지 방지)
        #   odom 이 끊기면 정지선(cross_stop_edge)에서 바로 정지. ④ 우회전 횡단보도는 right_entry 에 맞춰 정지선에서
        'cross_after_right': 'false', # ④ 우회전 뒤(⑤ 가운데 길)에도 횡단보도에서 설지. false = 안 섬 (⑤ 입구 통과 → 주차까지)
        'cross_stop_dist': '0.35',    # 멈췄을 때 카메라 ~ 횡단보도 앞쪽 끝 거리(m). 작을수록 가까이 (화면 맨 아래 ≈ 0.32)
        'cross_stop_dists': '0',      # 몇 번째 정지마다 따로 정할 거리(m), 밑줄(_)로. 예 0.35_0.30 = ② 만 30cm (웹 추가 설정은 쉼표를 못 씀). 빈 칸 = cross_stop_dist. ④ 는 cross_right_stop_dist
                                      #   2026-11-16 0.4 주행: 0.30 은 3번째 횡단보도를 약 5cm 밟음 → 0.35 로 하나도 안 밟음 (사용자 확정)
        'cross_right_stop_dist': '0.45',  # ④ 우회전 횡단보도(right 본 곳)에서 멈출 거리(m). 2026-11-11: 정지선이면 약 68cm → 15cm 더 가까이  [11-16 웹 0.6 확정: 0.38 → 0.45]
                                          #   2026-11-16 0.4 주행: 0.33 은 약 5cm 밟음 → 0.38 (사용자 확정, ④ 에서는 아직 시험 전)
        'park_straight_speed': '0.3',   # ⑤ 에서 P 판을 찾는 동안 속도(m/s). 0.25 → 0.3 (2026-11-16 사용자: 0.25 는 너무 느림). P 깊이 성공: 0.25 11/11 · 0.35 1/2
        'park_found_speed': '0.6',    # P 판(또는 횡단보도)으로 주차 자리를 정한 뒤 자리까지 속도. speed 보다 안 빠름. 0 = 끔
        'park_found_lead': '0.1',     # 빠르게 가다 설 때 (속도 × 이 초) 만큼 미리 정지 (0.5 면 5cm)
        'park_straight_max': '3.0',   # ⑤ 진입 뒤 주차 전까지 누적 이동 거리 한도(m). 공식 맵상 주차 자리까지 약 2.1~2.4 m
        'min_move_speed': '0.12',     # 저속 구간 최소 속도(m/s): ⑤ 주차 자리 앞 감속.
                                      #   06:56 주행에서 0.08 은 모터가 못 돌려 차가 서 있었음(odom 만 늘어남). 안 움직이면 올리기
        'park_ref': 'depth',          # 주차 자리 기준. depth = P 표지판 깊이 거리(기본, 못 재면 아래 횡단보도 방식으로) / cross = 횡단보도만
                                      #   2026-11-16 10:16 주행: 도로 끝 횡단보도가 한 번도 '화면 가운데 걸침' 이 안 돼 주차 못 함 → P 깊이로
        'park_sign_stop': '0.26',     # 주차 시작 때 카메라 ~ P 판 거리(m). 11-16 10:34 주행 0.16 에서 '10cm 덜 가야' → 0.26 (09:58 0.25 와도 맞음)
                                      #   늘리면 더 일찍(뒤에서), 줄이면 더 늦게(앞에서) 옆걸음
        'park_side_base': '0.50',     # P 깊이로 주차할 때 옆걸음 거리(m) 기준. 10:34 주행: P 옆 0.38m 에서 0.45m → '5cm 더' → 0.50
        'park_side_ref_right': '0.38',  # 위 기준일 때 P 판 옆 거리(m, 10:34 마지막으로 믿은 값). 실제 P 옆이 이보다 크면(차가 왼쪽) 그만큼 더 옆으로 (0.35~0.65m)
        'park_side_gain': '0.45',     # P 옆 거리 1cm 차이당 옆걸음 0.45cm. 11-16 10:34 (P 옆 0.38 → 50cm) · 11:58 (0.29 → 46cm, '5cm 더') 두 번으로 맞춤
        'park_sign_see': '1.8',       # 이 거리(m) 안의 P 깊이만 씀 (11-16 기록: 1.6 m 에서도 94~100% 재짐)
        'park_sign_valid': '0.5',     # P 상자 가운데 절반에서 깊이가 이 비율 이상 재졌을 때만 믿음
        'park_cross_stop': '0.52',    # 주차 시작 때 카메라 ~ P 칸 너머 횡단보도 앞쪽 끝 거리(m).
                                      #   공식 맵(3.26 × 2.98 m)으로 계산한 0.30 → 2026-11-13 02:13 · 02:14 주행에서 칸을 약 15cm 지나침 → 0.45
                                      #   → 03:12 주행에서 아직 약 7cm 지나침 → 0.52
        'park_slow_dist': '0.3',      # 주차 자리 앞 감속 거리(m). 0 = 감속 없이 쭉 가다가 바로 정지 (2026-11-13). 예전 동작은 0.31  [11-16 웹 0.6 확정: 0.0 → 0.3]
                                      #   늘리면 더 일찍(뒤에서), 줄이면 더 늦게(앞에서) 옆걸음
        'middle_heading_offset_deg': '-3.0',  # ⑤ 직진 방향 보정(도). - = 오른쪽, + = 왼쪽. ⑤ 약 2m 에서 1° ≈ 3.5cm
                                      #   2026-11-13 02:13 · 02:14 주행: ⑤ 에서 왼쪽으로 치우침 → -3° (약 10cm, 실측 전 추정)
        'park_cross_see': '1.0',      # 이 거리(m) 안으로 들어온 횡단보도만 주차 기준으로 씀 (멀면 거리 오차가 커서)
        'park_cross_min': '1.9',      # ⑤ 시작에서 이보다 가까운 횡단보도는 옆 갈림길 것으로 보고 무시(m). 지도상 P 칸 너머 횡단보도 ≈ 2.4~2.8 m
        'park_pixel_side_speed': '0.2',   # 주차: 옆걸음 속도(m/s, 오른쪽) (원본 0.2)
        'park_pixel_side_time': '2.5',    # 옆걸음 시간(초, P 옆 거리를 모를 때). 0.2 × 2.5 = 50cm (11-16 10:34 '5cm 더 들어가야' → 2.25 에서 늘림)
        'cross_lock_dist': '1.2',     # 멈춘 뒤 이 거리(m) 갈 때까지 횡단보도 무시 = 한 사거리(횡단보도 쌍)에서 한 번만 정지
                                      #   2026-11-11: 0.40 이면 같은 쌍의 다음 횡단보도(정지 간격 59~62cm)에서 또 섬 → 0.75
                                      #   2026-11-16 03:32: 정지 간격 0.79m 로 0.75 를 넘어 1구역에서 두 번 섬. 다른 구역까지는
                                      #   주행 5번 모두 2.05~3.06m → 1.2 (양쪽 0.4m 넘게 여유)
        'cross_plan_max': '1.1',      # 이 거리(m) 안으로 들어온 횡단보도부터 정지 계획  [11-16 웹 0.6 확정: 1.0 → 1.1]
        # [우리 팀] 빠르게 달릴 때(0.3 · 0.4)만 감속 (speed_guard.py, 2026-11-16: 0.3 에서 횡단보도 넘어 섬 · 모서리 크게 돎)
        #   직선은 speed 그대로. 아래 속도보다 느리게 달리면 아무것도 안 바뀜
        'cross_slow_dist': '0.3',     # 횡단보도 정지 자리 이 거리(m) 앞부터 cross_slow_speed 로 감속. 0 = 끔  [11-16 웹 0.6 확정: 0.6 → 0.3]
                                      #   2026-11-16 01:16 0.4 주행: 0.25 는 정지 직전 한 화면만 감속 → 아직 넘어 섬 → 0.6 (횡단보도 보이자마자 감속)
        'cross_slow_speed': '0.25',   # 횡단보도 앞 속도(m/s) = cross_stop_dist 를 맞춘 속도. 넘어 서면 낮추기
        'cross_brake_lead': '0.4',    # 그래도 이 속도보다 빠르면 (빠른 만큼 × 이 초) 일찍 정지. 0.4 로 달리면 6cm. 0 = 끔
        'cross_lead_window': '0.8',   # 일찍 정지는 최근 이 초 동안 실제로 달린 최고 속도로 계산(천천히 온 횡단보도는 덜 일찍). 0 = 예전(설정 속도)
        'corner_slow_far': '0',       # 먼 띠 노란선 x 가 이보다 크면 모서리 앞 → corner_speed 로 미리 감속. 0 = 끔
                                      #   2026-11-16 00:57 · 00:53 주행: 170 은 직선에서도 켜짐(직선 먼 띠 x ≈ 190~240) → 0.4 로도 평균 0.21. 꺼 둠
        'accel_limit': '0.8',         # 속도 올릴 때 최대 가속(m/s²). 0 → 0.4 약 0.5초. 0 = 끔(한 번에). 정지는 언제나 바로
        'decel_limit': '3.0',         # 속도 내릴 때(0 제외) 최대 감속(m/s²). 0.4 → 0.25 약 0.15초. 0 = 끔  [11-16 웹 0.6 확정: 1.0 → 3.0]
        'steer_smooth': '0.5',        # 노란선 핸들을 매 화면 목표의 이 비율만큼만 따라감 (0~1, 작을수록 부드럽고 늦음). 0 = 끔
        'corner_exit_sec': '1.0',     # 모서리 꺾기가 끝난 뒤 이 초 동안 corner_speed 유지. 0 = 끔. 일반 속도가 corner_speed 이하면 효과 없음  [11-16 웹 0.6 확정: 0.5 → 0.3]  [11-17 최종1: 0.3 → 1.0, ② 에 0.25 로 다가가 정확 · 37.60초]
                                      #   (11-16 0.4 확정 때 끔 = 그땐 0.4 = corner_speed 라 효과 없었음. 0.6 주행: 모서리 끝나자마자 0.6 으로 올려
                                      #    다 못 돌고 다시 모서리 · 노란선 놓침 → 0.5 초 유지)
        'corner_brake': 'true',       # 모서리 들어갈 때 바로 corner_speed 로 (false = decel_limit 로 천천히, 예전)
        'cross_dist_k': '106.9',      # 거리 공식 값 (카메라 각도가 바뀌면 다시 맞춤)
        'cross_dist_y0': '145',
        'cross_dist_lag': '0.40',     # YOLO 사진이 판단에 쓰이기까지 걸리는 시간(초)
        # [우리 팀] 출발 전 신호 확인 (start_light.py): 출발 지점(신호등 앞)에서 신호를 보고 출발
        #   빨간·노란불 → 초록불까지 대기 / 초록불 → 출발 / 안 보이면 출발 안 하고 기다림 (2026-11-11 좌우로 찾는 동작 지움)
        'start_light_check': 'true',  # false = 끔 (바로 출발, 예전처럼)
        'start_light_conf': '0.5',    # 이 점수 이상인 신호만 출발 판단에 씀
        'yolo_log': 'true',           # [YOLO판단] 로그 (주행 기록 yolo.txt). false = 끔
    }
    lane_args = [DeclareLaunchArgument(k, default_value=v) for k, v in lane_defaults.items()]
    lane_params = {k: LaunchConfiguration(k, default=v) for k, v in lane_defaults.items()}

    # [우리 팀 · 차↔팔 통신] 자율주행 속도 명령을 보낼 토픽. 기본은 바퀴로 바로(/controller/cmd_vel, 원본과 같음).
    #   팔 관문을 쓸 때는 arm_gate 의 launch 가 /arm_gate/cmd_vel_in 으로 바꿔서 켠다 (common/arm_gate)
    cmd_vel_out_arg = DeclareLaunchArgument('cmd_vel_out', default_value='/controller/cmd_vel')
    cmd_vel_out = LaunchConfiguration('cmd_vel_out', default='/controller/cmd_vel')

    self_driving_node = Node(
        package='self_driving',
        executable='self_driving',
        output='screen',
        parameters=[{'start': start}, {'only_line_follow': only_line_follow}, lane_params],
        remappings=[('/controller/cmd_vel', cmd_vel_out)],
    )

    return [start_arg,
            DeclareLaunchArgument('start_controller', default_value='true'),
            only_line_follow_arg,
            model_arg,
            cmd_vel_out_arg,
            yolo_size_arg,
            *lane_args,
            depth_camera_launch,
            controller_launch,
            #web_video_server_node,
            yolov5_node, 
            self_driving_node,
            ]

def generate_launch_description():
    return LaunchDescription([
        *light_arguments(),
        OpaqueFunction(function=launch_setup),
        OpaqueFunction(function=start_lights),
    ])

if __name__ == '__main__':
    # 创建一个LaunchDescription对象
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()

