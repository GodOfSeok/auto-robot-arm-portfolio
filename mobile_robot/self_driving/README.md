# self_driving — 자율주행 기준본

실습 때 돌려 본 강사님 `example` 패키지의 자율주행 코드를 **우리 패키지로 복사**한 것입니다.
앞으로 자율주행 팀은 이 코드를 고쳐 가며 개발합니다. (원본 `~/ros2_ws/src/example`은 건드리지 않음)

## 실행 (🐳 컨테이너 안)

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select self_driving
source ./install/setup.zsh

# 카메라 + 모터 제어 + YOLO + 자율주행을 한 번에
ros2 launch self_driving self_driving.launch.py

# 표지판 없이 차선만 따라가기
ros2 launch self_driving self_driving.launch.py only_line_follow:=true
```

### 🦾 팔과 같이 미션할 때 (대회 · 합동 시험) — 실행 명령이 다릅니다

위 명령은 **팔 신호를 듣지 않습니다**. 팔 앞 ③ 에서 멈추려면 관문(`arm_gate`)과 같이 켭니다.

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select self_driving arm_gate   # arm_gate 도 같이 빌드
source ./install/setup.zsh

ros2 launch arm_gate self_driving_with_arm.launch.py                    # 자율주행 + 관문
ros2 launch arm_gate self_driving_with_arm.launch.py model:=traffic_sign_custom   # 자율주행 인자도 그대로
```

| 상황 | 명령 |
| --- | --- |
| 차만 연습 (팔 없이) | `ros2 launch self_driving self_driving.launch.py` (예전 그대로) |
| **팔과 같이 미션 / 대회** | `ros2 launch arm_gate self_driving_with_arm.launch.py` |

관문이 하는 일: 팔이 `stop` 을 보내면 차를 세우고, `go` / `fail` 을 보내면 다시 출발시킵니다 (`self_driving.py` 는 그대로).
자세한 내용: [common/arm_gate](../../common/arm_gate/README.md) · 신호 약속: [docs/arm-car-interface.md](../../docs/arm-car-interface.md)

결과 영상: `rqt` → Image View → `/self_driving/image_result`

## 전체 흐름

```
 깊이 카메라 ──/ascamera/.../rgb0/image──┬──▶ yolov5_ros2 (표지판·신호등 찾기)
                                          │        │ /yolov5_ros2/object_detect
                                          ▼        ▼
                                   self_driving 노드 (이 패키지)
                                   ① 노란 차선 위치 찾기  (lane_detect.py)
                                   ② PID로 핸들 각도 계산
                                   ③ 표지판·신호등에 따라 속도 조절, 정지, 주차
                                          │ /controller/cmd_vel  (속도·회전 명령)
                                          ▼
                                    controller → 바퀴 모터
```

## 파일

| 파일 | 하는 일 |
|---|---|
| `self_driving/self_driving.py` | 메인 노드. 영상·인식 결과를 받아 판단하고 `/controller/cmd_vel`로 명령 |
| `self_driving/cross_distance.py` | 횡단보도를 실제 거리로 멈추기: 상자 아래끝 y → 바닥 거리 `D = cross_dist_k / (y - cross_dist_y0)`, odom 으로 `D - cross_stop_dist` 가서 정지, 멈춘 뒤 `cross_lock_dist` 동안 무시 (두 번 정지 방지) |
| `self_driving/parking_approach.py` | ⑤ 가운데 길 주행(⑤ 방향으로 곧게 · 거리 · 시간 · 이탈 한도) + 주차 자리 정하기(P 본 뒤 도로 끝 횡단보도 거리) + 시간 옆걸음 |
| `self_driving/start_light.py` | 출발 전 신호 확인: 출발 지점(신호등 앞, 신호등이 보이게 놓음)에서 빨간·노란불이면 초록불까지 대기, 초록불이면 출발, 안 보이면 출발 안 하고 기다림 (2026-11-11 좌우로 찾던 동작 지움) |
| `self_driving/lane_detect.py` | 차선 찾기. LAB 색 공간에서 노란색만 남기고, 화면 아래 3개 띠(ROI)에서 차선 중심 x좌표 계산 |
| `launch/self_driving.launch.py` | 카메라, 모터 제어, YOLO(`traffic_signs_640s_7_0` 모델), 자율주행 노드를 함께 실행 |

## 실행할 때 바꿀 수 있는 값 (launch 인자)

기본값은 우리 트랙에서 시험해 잘 된 값입니다. 예: `ros2 launch self_driving self_driving.launch.py turn_threshold:=180`

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `model` | `traffic_signs_640s_7_0` | 표지판 모델. 우리 모델은 `traffic_sign_custom` |
| `only_line_follow` | `false` | `true`면 표지판 끄고 라인만 |
| `lane_pick` | `leftmost` | 띠마다 가장 왼쪽 노란선(바깥 테두리)만 (원본 `largest`) |
| `yellow_strict_b` | `155` | 노란선만 고르기. 띠마다 먼저 노란 정도 B≥155 로 찾고, 못 찾은 띠만 원래 기준(`lab_config.yaml`, B≥132)으로 다시 찾음. `0` 이면 끔(원본) |
| `board_exclude` | `true` | 나무 판자(로봇팔 받침대 등)를 노란선 후보에서 뺌. 판자색이면서 속이 꽉 찬 네모 덩어리를 판자로 봄. 결과 화면에 하늘색 테두리 |

**노란선만 고르는 이유 (2026-11-10)**: `lab_config.yaml` 노란색 기준(L≥135, A≥129, B≥132)이 넓어서, 베이지색 나무 판자(B≈147)와 표지판 테두리도 노란색으로 잡혔고, `leftmost` 가 차선 왼쪽의 판자를 노란선으로 골랐습니다. 진짜 노란선은 B≈172 입니다. 다만 조명에 바랜 노란 테두리(P 근처)는 B 가 낮아서 엄격 기준만 쓰면 선을 잃기 때문에, 못 찾은 띠만 원래 기준으로 다시 찾습니다. 녹화 영상 239장 확인: 선을 잃은 프레임 0장, 판자를 고르던 장면은 노란선을 고름. 화면 아래 `lane_x=… SSL` 의 S/L/- 는 띠마다 엄격/원래 기준으로 찾음/못 찾음.
| `turn_rois` | `near` | 먼 띠를 빼고 커브 판단 → 모서리 전에 미리 돌지 않기 (원본 `all`) |
| `turn_threshold` | `170` | 노란선 x가 이보다 크면 커브 (원본 150). 일찍 돌면 ↑, 늦게 돌면 ↓ |
| `setpoint` | `130` | 차선 가운데일 때 노란선 x |
| `steer_limit` | `0.3` | 직선 조향 최대값 (원본 0.1) |
| `pid_p` | `0.005` | 노란선이 목표에서 1px 벗어날 때 회전 속도(rad/s). 흔들리면 ↓, 늦게 돌아오면 ↑ (원본 0.4) |
| `pid_i` | `0.0` | 쓰지 않음 |
| `pid_d` | `0.0005` | 노란선이 빨리 움직일 때 반대로 잡아 줌. 좌우로 출렁이면 조금 ↑ (원본 0.05) |

PID 를 원본으로 되돌리려면 `pid_p:=0.4 pid_d:=0.05 steer_limit:=0.1`. 원본 P=0.4 는 픽셀 오차 1px 에도 출력이 0.4 라 `steer_limit`에 항상 잘려서, 2026-11-10 주행 기록에서 회전 명령의 69% 가 ±0.1(켜고 끄기)이었습니다.
| `stop_when_lost` | `true` | 노란선을 놓치면 정지 (원본은 마지막 명령을 계속함) |
| `lost_use_far` | `true` | 가까운 두 띠가 비고 먼 띠에만 노란선이 있으면 그 값으로 **조향만** 하고 계속 감 (커브 판단은 안 함). 횡단보도 흰 줄이 노란선 옆을 가려서 출발 못 하던 문제. 화면에 `lane_x=.. (far)` 로 표시 |
| `right_entry_after` | `-0.36` (반지름 45cm 로 일찍 크게 돌기, 회전 끝은 예전보다 10cm 덜 내려감) | ④ 우회전: **횡단보도를 다 건넌 뒤** 이만큼(m) 더 가서 곡선 우회전. 멈출 때 YOLO 상자 아래끝 · 위끝으로 횡단보도 앞쪽 · 먼 쪽 끝까지 **실제 거리**를 재서(`cross_distance.py` 공식) `앞쪽 거리 + 폭(10~35cm) + 이 값` 만큼 노란선 따라 감. 2026-11-11: 정지선은 횡단보도보다 약 77cm 앞이라 예전 25cm · 10cm 는 건너기 전에 돎. 일찍 돌면 늘리고 늦게 돌면 줄이기 |
| `right_entry_advance` | `0.60` | 횡단보도 거리를 못 쟀을 때(상자 없음 · odom 끊김) 정지 뒤 노란선 따라 갈 거리(m) |
| `right_entry_max` | `1.40` | 잰 거리가 아무리 커도 이 이상(m)은 안 가고 돎 (상자가 먼 횡단보도까지 한 덩어리로 잡은 경우 대비) |
| `right_turn_speed` | `0.25` | ④ → ⑤ 회전하는 동안 앞으로 가는 속도(m/s) → **곡선 회전**. `0` = 제자리 회전(예전) |
| `right_turn_rate` | `0.80` | 회전 세기(rad/s). 반지름 ≈ 속도 ÷ 세기 (0.25/0.80 ≈ 31cm). 크게 돌리려면 세기를 낮추기 |
| `right_turn_min_deg` / `right_turn_max_deg` | `80` / `110` | 80° 이상 돈 뒤 ⑤ 노란선이 제자리에 2번 연속 보이면 회전 끝 → 평소 주행. 110° 까지 돌아도 없으면 멈추고 직진하며 찾기(25cm 안에 못 찾으면 '진입 실패' 정지) |
| `right_turn_target_deg` | `90` | 이만큼 돌면 노란선이 안 보여도 회전을 끝내고 평소 노란선 주행으로 넘김 (2026-11-11: 선을 기다리다 101~168° 까지 넘어감). `0` = 끔 |
| `right_settle_sec` | `2.0` | ⑤ 진입 직후 이 초 동안 '모서리 우회전'(-0.45 꺾기)을 끄고 노란선 PID 로만 맞춤 (진입하자마자 한 번 더 꺾어 31° 넘어감) |

**④ → ⑤ 우회전 로그**: ④ 에서 멈출 때 `[우회전] ④ 정지 → 노란선 따라 Ncm 간 뒤 회전 (횡단보도 앞 Ncm + 폭 Ncm + 여유 Ncm)` 한 줄, 우회전 중 · 진입 직후 2초 동안 0.2초마다 `[우회전] 단계 간거리/목표 돈각 방향 near/mid/far lane_x` 가 찍힘 → 이상하면 이 줄로 원인 확인. 시험: `python -m pytest mobile_robot/self_driving/test -q`

| `park_after_right` | `true` | **④ 우회전 횡단보도에서 멈춘 뒤에만** P 표지판을 보고 주차. 그 전에 본 P 는 무시 (② 를 지나며 P 를 보고 ② 횡단보도에서 주차해 버리던 문제). 로그에 하늘색 `park armed` |
| `cross_stop_edge` | `280` | 횡단보도 박스 아래쪽 y가 이 값에 닿으면 정지 판단. 값을 올리면 더 가까이서 섬 |
| `cross_stop_sec` | `1.0` | 횡단보도에서 **신호와 상관없이 처음에 꼭** 멈추는 시간 (2026-11-10 v3: 원래는 초록불이면 안 서고 통과) |
| `signal_confirm` | `2` | 같은 신호 색을 YOLO 화면 이 횟수 연속으로 봐야 확정 (원래 3 ≈ 2.7초라 1초 정지 안에 못 채워 빨간불에도 출발) |
| `speed` | `0.1` | 주행 속도(m/s, 0.05~0.6). **web_ui 실행 칸의 '속도'** 에서 고름. 평소 주행 · ④ 뒤 접근 · ⑤ 직진에 씀 (곡선 회전 `right_turn_speed` · 주차 옆걸음은 따로). 횡단보도 · 주차는 odom 거리로 정해서 속도가 바뀌어도 위치는 비슷, 대신 YOLO(약 0.5초/장) 사이에 더 많이 움직임 |
| `speed_turn_scale` | `true` | 모서리 꺾기(-0.45)를 `speed / 0.1` 배로 키움 → 어떤 속도든 0.1 일 때와 같은 반지름. 노란선 핸들(PID)은 그대로 (02:58 주행: 핸들까지 키웠더니 와리가리) |
| `cross_after_right` | `false` | ④ 우회전을 시작한 뒤(⑤ 가운데 길)에도 횡단보도에서 설지. `false` = 안 섬 (⑤ 입구 횡단보도 통과 → 주차까지). ⑤ 주차 판단에 쓰는 횡단보도 상자는 그대로 봄 |
| `cross_stop_dist` | `0.30` | 멈췄을 때 카메라 ~ 횡단보도 앞쪽 끝 거리(m). 작을수록 가까이 (화면 맨 아래 ≈ 0.32) |
| `cross_right_stop_dist` | `0.33` (53 → 38 → 33, 더 가까이) | ④ 우회전 횡단보도(`right` 를 본 곳)에서 멈출 때 카메라 ~ 횡단보도 앞쪽 끝 거리(m). 다른 곳(`cross_stop_dist` 0.30)보다 멀리 서서 우회전 자리를 남김. 예전 정지선(280) 기준은 약 68cm. 우회전 시작 지점은 멈출 때 잰 거리로 정해서 이 값을 바꿔도 도는 자리는 그대로 |
| `park_straight_speed` | `0.25` | ⑤ 직진 최고 속도(m/s). 주행 속도(`speed`)보다 빠르지 않음. 올릴 때는 `park_slow_dist:=0.3` 을 같이 줘서 주차 자리 앞에서 줄이기 |
| `park_straight_max` | `3.0` | ⑤ 진입 뒤 주차 전까지 누적 이동 거리 한도(m). 공식 맵상 주차 자리까지 약 2.1~2.4m |
| `park_ref` · `park_sign_stop` · `park_sign_see` · `park_sign_valid` | `depth` · `0.26` · `1.8` · `0.5` | 주차 자리 기준(2026-11-16): `depth` = P 표지판까지 깊이 거리로 정하고 카메라가 P 판 `park_sign_stop` 앞에서 옆걸음(못 재면 횡단보도 방식), `cross` = 횡단보도만. `park_sign_see` 안, 상자 깊이 재진 비율 `park_sign_valid` 이상만 씀 |
| `park_cross_stop` · `park_cross_see` · `park_cross_min` | `0.52` · `1.0` · `1.9` | 주차 자리: P 를 본 뒤 P 칸 너머 횡단보도를 거리(m)로 재서, 카메라가 그 횡단보도 `park_cross_stop` 앞에 오면 옆걸음. `park_cross_see` 안의 측정만, ⑤ 시작에서 `park_cross_min` 보다 가까운 횡단보도(옆 갈림길)는 무시. 공식 맵 크기로 계산(0.30) 후 11-13 주행으로 0.45 → 0.52 | (P 깊이를 못 잴 때 예비)
| `park_slow_dist` | `0.0` | 주차 자리 앞 감속 거리(m). `0` = 감속 없이 쭉 가다가 바로 정지. 예전 동작(마지막에 0.12 까지 감속)은 `0.31` |
| `middle_heading_offset_deg` | `-3.0` | ⑤ 직진 방향 보정(도). `-` = 오른쪽, `+` = 왼쪽. ⑤ 약 2m 에서 1° ≈ 3.5cm 옆으로. 11-13 주행에서 왼쪽으로 치우쳐 -3° |
| `park_pixel_side_speed` · `park_pixel_side_time` | `0.2` · `2.5` | 오른쪽 옆걸음 속도(m/s) × 시간(초) ≈ 45cm (공식 맵: ⑤ 주행선 → 주차 칸 가운데) |
| `min_move_speed` | `0.12` | ⑤ 주차 자리 앞 감속의 최소 속도(m/s). 0.08 에서는 모터가 안 돌았음 |
| `cross_lock_dist` | `0.75` | 멈춘 뒤 이 거리(m) 갈 때까지 횡단보도 무시 = **한 사거리에서 한 번만** 정지 (사거리 안 다음 횡단보도는 약 60cm 뒤, 다른 곳은 90cm 이상). 서야 할 곳을 놓치면 줄이고, 두 번 서면 늘림 |
| `cross_plan_max` | `1.0` | 이 거리(m) 안으로 들어온 횡단보도부터 정지 계획 |
| `cross_dist_k` · `cross_dist_y0` · `cross_dist_lag` | `106.9` · `145` · `0.40` | 거리 공식 (2026-11-11 주행 기록 3개로 맞춤: y 280 → 79cm, 320 → 61cm, 400 → 42cm, 470 → 33cm). 카메라 각도가 바뀌면 다시 맞춤 |
| `start_light_check` | `true` | 출발 전 신호 확인 (`start_light.py`). `false` = 바로 출발 (예전처럼) |
| `start_light_conf` | `0.5` | 이 점수 이상인 신호만 출발 판단에 씀 |
| `yolo_log` | `true` | `[YOLO판단]` 로그 (주행 기록 `yolo.txt`). `false` = 끔 |
| `signal_decide_sec` | `3.0` | 정지 시간이 끝나도 빨간·노란불이 보이는데 확정 전이면 이 초까지 더 서서 확인. `0` = 끔 |
| `sign_memory` | `3.0` | 표지판을 본 뒤 몇 초 동안 기억할지 |
| `cross_min_aspect` | `1.5` | 화면 중앙을 가로지르는 후보 중 가로/세로 비율이 이 값 이상인 박스만 사용 |
| `yolo_window` | `1.5` | "연속으로 봤다"로 칠 YOLO 화면 간격(초). 신호등 3회 확인·횡단보도 사라짐 3회 확인·횡단보도 정보 최신 여부에 씀 (원래 0.75) |

**YOLO 화면 단위 (2026-11-11)**: 우리 판 YOLO 노드(`mobile_robot/yolov5_ros2_patch/yolo_detect.py`)가 화면마다 메시지 하나(물체 전부, 없으면 빈 목록)를 보내서 그대로 처리합니다. YOLO 는 입력 416 에서 약 0.5초에 한 화면이라 `yolo_window` 는 1.5초.
| `cross_front_ratio` | `0.15` | 화면 좌우 15% 끝에 걸친 횡단보도 무시 (안쪽 길 입구 등) |

**횡단보도 (2026-11-11)**: 상자 아래끝 y 를 바닥 거리로 바꿔(`cross_distance.py`) odom 으로 `cross_stop_dist` 앞까지 가서 `cross_stop_sec` 정지 → 빨간·노란불 확정이면 초록불 확정까지 대기 / 확정 전이면 `signal_decide_sec` 까지 더 확인 / 초록불·신호등 없음이면 출발. 멈춘 뒤 `cross_lock_dist` 동안 횡단보도 무시(한 사거리에서 한 번), ④ 우회전을 시작한 뒤에는 정지 안 함(`cross_after_right`). odom 이 끊기면 정지선(`cross_stop_edge`)에서 바로 정지. 예전 방식(정지선 + 더 가기 · 줄무늬 검사 `crosswalk_check.py`)은 2026-11-11 정리하며 지움.

화면(`/self_driving/image_result`) 아래에 `lane_x`와 띠별 x가, 정지 중에는 `CROSSWALK STOP`이 표시됩니다.
로그에 파란 `[ACT] ...` 로 찍히는 줄은 **지금 하는 행동** 한 줄 요약입니다 (`빨간불 → 정지`, `모서리 우회전` 등, 바뀔 때만 · 3프레임 이상 이어질 때만). web_ui 의 "🚗 지금 하는 행동" 칸이 이 줄을 모아 보여 줍니다.
정지 간격은 `cross_stop_dist` 로 조정합니다 (`[YOLO판단]` 로그에 횡단보도 거리가 cm 로 찍힘).

## 처음 고쳐 볼 만한 값 (`self_driving.py`)

| 값 | 위치 | 뜻 |
|---|---|---|
| `self.normal_speed = 0.1` | `param_init()` | 평소 속도 (m/s) |
| `self.slow_down_speed = 0.1` | `param_init()` | 주차 전 P 표지판을 볼 때 속도 |
| `pid.PID(0.4, 0.0, 0.05)` | `__init__()` | 핸들 반응. P를 키우면 빨리 꺾고, 너무 크면 좌우로 흔들림 |
| `self.pid.SetPoint = 130` | `main()` | 로봇이 차선 가운데일 때 차선의 x좌표 |
| `if lane_x > 150` | `main()` | 이보다 크면 "커브"로 보고 크게 회전 |

YOLO가 알아보는 표지판: 강사님 모델 6종 `go`, `right`, `park`, `red`, `green`, `crosswalk` / 우리 모델은 여기에 `yellow` 추가 7종

## 이 코드가 의존하는 것 (컨테이너에 이미 있음)

- 패키지: `sdk`(pid, fps, common), `interfaces`, `ros_robot_controller_msgs`, `peripherals`, `controller`, `yolov5_ros2`
- 환경 변수: `DEPTH_CAMERA_TYPE`, `MACHINE_TYPE`, `need_compile`
- 차선 색 설정 파일: `/home/ubuntu/software/lab_tool/lab_config.yaml`

## 원본과 다른 점

| 파일 | 변경 |
|---|---|
| `self_driving.py` | `from example.self_driving import lane_detect` → `from self_driving import lane_detect` |
| `self_driving.launch.py` | 자율주행 노드 `package='example'` → `package='self_driving'` |
| `self_driving.launch.py` | `model:=` 인자로 표지판 모델 선택. 우리 모델이면 클래스 순서를 알파벳순(7종)으로 |
| `self_driving.py` | **노란불(`yellow`)도 빨간불처럼 정지** (클래스 목록·신호등 판단·정지 조건에 추가) |

원본의 `yolov5_detect/`(TensorRT `.engine`, 젯슨용)는 파이에서 쓰지 않아 가져오지 않았습니다.

## ⑤ 주차 (2026-11-16: P 깊이 기준, 횡단보도는 예비)

⑤ 에서 P 표지판이 보이면 **깊이 카메라로 P 판까지 거리**를 재서 주차 자리를 정한다 (카메라가 P 판 0.26m 앞 → P 옆 거리에 맞춘 거리만큼 옆걸음, 기준 0.50m @ P 옆 0.38m).
11-16 기록에서 P 깊이는 1.6~0.6m 동안 정확했고(odom 과 1~5cm), 도로 끝 횡단보도는 차가 조금만 옆에 있어도 놓쳤다. P 깊이를 못 재면 아래 횡단보도 방식으로 한다.

⑤ 진입 뒤 노란 경계는 따라가지 않고 ⑤ 방향으로 곧게 가다가, P 를 본 다음 **도로 끝 횡단보도(P 칸 너머)의 거리(m)** 로 주차 자리를 정하고
바퀴 기록으로 그 자리까지 가서 시간으로 오른쪽 옆걸음. 거리 값은 Hiwonder 공식 맵(3.26 × 2.98m)과
`docs/course_layout.json` 으로 계산해서 현장에서 따로 맞추지 않아도 된다.
(MentorPi 원본의 "횡단보도 가운데 y > 180" 은 우리 카메라로 약 1.4m 앞이라 ⑤ 에 들어서자마자 주차했다.)

흐름 · 현장 설정 맞추기 · 로그 보는 법은 [PARKING_APPROACH.md](PARKING_APPROACH.md)를 참고한다.
