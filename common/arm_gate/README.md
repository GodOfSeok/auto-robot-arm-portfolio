# 🚦 arm_gate — 차 ↔ 팔 관문 (계획 A)

자율주행 코드(`self_driving`)를 거의 고치지 않고, **팔의 신호대로 차를 멈추고 · 늦추고 · 출발시키는** ROS2 패키지입니다.
비유하면 운전석(자율주행)과 바퀴 사이의 **검문소**입니다.

```
self_driving ──속도 명령──▶ /arm_gate/cmd_vel_in ──[관문]──▶ /controller/cmd_vel ──▶ 바퀴
                                                  ▲    │
                            팔: /arm/command ─────┘    └──▶ /car/state (stopped / moving) ──▶ 팔
```

| 팔 신호 | 관문이 하는 일 |
| --- | --- |
| (평소) | 자율주행 명령을 그대로 바퀴로 (통과) |
| `slow` | 속도를 `arm_slow_speed`(0.1 m/s) 이하로. 앞뒤 · 옆 · 회전을 같은 비율로 줄여서 가는 길 모양은 그대로. 15초 안에 `stop` 이 없으면 다시 통과 |
| `stop` | 자율주행 명령을 무시하고 정지(0)를 초당 20번 보냄. 0.3초 뒤부터 팔에게 `stopped` |
| `go` / `fail` | 다시 통과 → 팔에게 `moving` |
| (안전장치) | `stop` 후 60초 안에 `go` / `fail` 이 없으면 그냥 통과 |
| (보여 주기) | 0.2초마다 `/arm_gate/status` (JSON: 모드 · 남은 초 · 들어온 / 나간 속도) → 차 조종판(web_ui) 의 🚦 관문 띠 |

약속(토픽 · 글자)은 [docs/arm-car-interface.md](../../docs/arm-car-interface.md), `robot_arm/so_arm/config/car_link.json` 과 같습니다. 한쪽만 바꾸면 시험(`test_defaults_match_car_link_json`)이 실패합니다.

## ⚠️ 같은 차 Pi 를 두 사람이 동시에 쓰지 않기

관문(`arm_gate`)과 점검 도구(`selftest`)는 **바퀴로 속도 명령을 보냅니다**. 다른 사람이 자율주행을 돌리는 중에 켜면
점검 도구가 "0.2 로 가" 를 보내거나, 정지 중인 관문이 "0" 을 계속 보내 **자율주행 명령과 싸웁니다**.
- 관문은 **팔과 같이 미션할 때 보드 Button1 · 웹 "팔과 함께" 로** 켜고 (아래 "대회"), 점검할 때만 따로 켭니다
- 시작 전 `ros2 node list` 로 다른 사람이 켠 `/self_driving` 이 없는지 확인, 단톡에 "지금 로봇 씀"
- 끝나면 관문을 **꼭 끄기** (Ctrl+C)

## 차 Pi 에 처음 설치 (한 번만)

차 팀은 `self_driving` 폴더만 `~/ros2_ws/src/self_driving` 에 복사해서 씁니다 (`mobile_robot/pc_tools/send_to_robot.cmd`).
그래서 저장소를 `~/ros2_ws/src` **안에** 받으면 `self_driving` 패키지가 두 개가 되어 빌드가 깨집니다 (`Duplicate package names`).
→ **저장소는 `~/ros2_ws/auto-robot-arm` (src 밖)에 두고, 관문 폴더만 `src` 에 바로가기(심볼릭 링크)로 연결**합니다.
`~/ros2_ws` 는 컨테이너와 공유되므로 컨테이너 안(`/home/ubuntu/ros2_ws/...`)에서도 그대로 보입니다.

**1) 저장소 받기 · 관문 연결** (🍓 차 Pi, 컨테이너 밖)

```bash
find ~ -maxdepth 4 -name "auto-robot-arm" -type d     # 이미 받았는지 확인
cd ~/ros2_ws && git clone https://github.com/GodOfSeok/auto-robot-arm-portfolio.git      # 없을 때만
cd ~/ros2_ws/src && ln -s ../auto-robot-arm/common/arm_gate arm_gate            # 관문만 연결
ls -l ~/ros2_ws/src/arm_gate                          # arm_gate -> ../auto-robot-arm/common/arm_gate 면 OK
grep -c cmd_vel_out ~/ros2_ws/src/self_driving/launch/self_driving.launch.py   # 1 이상이어야 함 (0 이면 차 팀에 최신 self_driving 요청)
```

- `~/ros2_ws/src/auto-robot-arm` 에 이미 받아 버렸다면: `mv ~/ros2_ws/src/auto-robot-arm ~/ros2_ws/auto-robot-arm` 후 위 연결
- 다른 곳에 받은 저장소가 있으면 옮기기 전에 그 폴더에서 `git status` (커밋 안 한 작업 확인)

**2) 최신으로 받기** (🍓 차 Pi, 컨테이너 밖)

```bash
cd ~/ros2_ws/auto-robot-arm && git switch main && git pull
```

**3) 빌드** (🐳 컨테이너 안: `~/exec_ros.sh`)

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select arm_gate     # 관문만 (차 팀 self_driving 은 건드리지 않음)
source ./install/setup.zsh
ros2 pkg list | grep -E "arm_gate|self_driving"              # 둘 다 나오면 설치 성공
```

빌드 중 `SetuptoolsDeprecationWarning ... setup.py install is deprecated` 경고는 무시해도 됩니다 (차 팀 패키지도 똑같이 뜸).

**4) 관문 자동 점검** (⚠️ 차를 들어 올려 바퀴가 바닥에 안 닿게)

```bash
# 터미널 1 (켜 두고 아무것도 치지 않기)
ros2 run arm_gate arm_gate
# 터미널 2 (VS Code 터미널의 + 로 새로 열고 ~/exec_ros.sh 로 컨테이너에 들어간 뒤)
cd ~/ros2_ws && source ./install/setup.zsh
ros2 node list                    # /arm_gate 가 보이는지
ros2 run arm_gate selftest        # Enter 를 누르면 시작
```

바퀴 컨트롤러(`/controller`)가 꺼져 있으면 바퀴는 안 돕니다. 점검 도구는 **관문이 바퀴 쪽으로 보내는 숫자**를 보므로 그래도 점검은 됩니다.

결과가 이렇게 나오면 통과입니다:

```
✅ 평소 (신호 없음)  바퀴 속도 0.20 (기대 0.2 (그대로)), 상태 moving (기대 moving)
✅ slow          바퀴 속도 0.10 (기대 0 보다 크고 0.1 이하)
✅ stop          바퀴 속도 0.00 (기대 0 (정지)), 상태 stopped (기대 stopped)
✅ go            바퀴 속도 0.20 (기대 0.2 (그대로)), 상태 moving (기대 moving)
🎉 관문 점검 통과
```

## 🏁 대회 · 합동 시험: 보드 Button1 로 출발하면 관문이 자동으로 켜짐

대회 규정이 **버튼 눌러 출발**이라, 차 팀이 Button1 출발도 관문을 거치게 바꿨습니다 (`26c806b`, `mobile_robot/web_ui/web_ui.py` `BOARD_PRESSED_ARGS`).

```
보드 Button1 → 차 Pi 에 arm_gate 가 빌드돼 있으면 → arm_gate self_driving_with_arm.launch.py + 버튼용 설정 (관문 O)
             → 없으면                         → 웹 로그 "[경고] 관문(arm_gate) 없음" + 자율주행만 (관문 X, 팔 신호 무시)
```

- **사람이 따로 관문을 켜지 않습니다.** 웹 조종판의 "🚗🦾 팔과 함께" ▶ 실행도 같은 관문 launch 를 씁니다
- 버튼 출발 속도는 **0.25 m/s** (예전 시험 0.1) → 팔 정지 구역 · `stop_lead_sec` 를 이 속도로 다시 맞춤

**출발한 뒤 관문이 진짜 켜졌는지 — 팔 Pi 컨테이너에서 (차 Pi 를 건드리지 않고 보기만)**

```bash
ros2 node list | grep arm_gate && ros2 topic info /car/state | grep Publisher && ros2 node list | sort | uniq -d
```

| 결과 | 뜻 |
| --- | --- |
| `/arm_gate` · `Publisher count: 1` · 그 아래 **아무것도 없음** | ✅ 준비 끝 → 팔 `python3 mission/run.py` |
| 아무것도 안 나옴 | ❌ 관문 없이 달리는 중 → 차가 팔 `stop` 을 무시함. 웹 로그에 `관문(arm_gate) 없음` 이 있는지 |
| 마지막 명령에 `/ros_robot_controller` · `/odom_publisher` 등이 나옴 | ❌ 바퀴 컨트롤러가 **두 개** (아래) |

⚠️ `ros2 topic list` 에 `/car/state` · `/arm_gate/status` 가 보여도 관문이 켜진 게 아닐 수 있습니다 — 웹 조종판이 **듣기만** 해도 이름이 뜹니다.
보내는 쪽이 있는지는 `ros2 topic info /car/state` 의 `Publisher count` 로 봅니다.

## 차 Pi 에서 손으로 실행 (컨테이너 안, 점검 · 개발용)

차 Pi 는 **버튼 수신기(= 바퀴 컨트롤러)가 늘 켜져** 있습니다 (`board_button_controller.launch.py`).
그래서 손으로 켤 때는 **`start_controller:=false` 를 꼭** 붙입니다. 빼면 컨트롤러가 두 개가 되어 한 보드를 둘이 같이 붙잡습니다
(2026-11-16 실물: `ros2 node list` 에 `/ros_robot_controller` · `/odom_publisher` 가 두 개씩 → "share an exact name" 경고).
웹 조종판 · 버튼 출발에는 이미 들어 있습니다.

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select self_driving arm_gate   # self_driving = 차 팀 복사본(src/self_driving)
source ./install/setup.zsh
ros2 launch arm_gate self_driving_with_arm.launch.py start_controller:=false   # 자율주행 + 관문 (컨트롤러는 늘 켜진 것 사용)
```

- 웹 조종판 · 버튼으로 이미 주행 중이면 **켜지 않습니다** (자율주행이 두 개 → 하나는 관문을 안 거치고 바퀴로 바로 감)
- 관문 코드가 바뀌었으면 먼저 컨테이너 밖에서 `cd ~/ros2_ws/auto-robot-arm && git pull`

- 자율주행 인자는 그대로 쓸 수 있습니다: `... model:=traffic_sign_custom turn_threshold:=180`
- 관문 인자: `arm_slow_speed:=0.08`, `arm_safety_sec:=60.0`
- **팔 없이 자율주행만** 할 때는 예전처럼 `ros2 launch self_driving self_driving.launch.py` (관문 없이 바로 바퀴로)

### 자율주행 없이 관문만 시험 (손으로 하나씩)

자동 점검(`selftest`)이 실패했을 때 어디가 문제인지 직접 보는 방법입니다.

```bash
# 터미널 1: 관문만 (자율주행 명령 대신 아래에서 손으로 보냄)
ros2 run arm_gate arm_gate
# 터미널 2: 바퀴로 가는 명령 보기
ros2 topic echo /controller/cmd_vel
# 터미널 3: 자율주행인 척 0.3 m/s 를 계속 보냄
ros2 topic pub -r 10 /arm_gate/cmd_vel_in geometry_msgs/Twist "{linear: {x: 0.3}}"
# 터미널 4: 팔인 척 (robot_arm/so_arm 폴더에서)
python3 scripts/fake_arm.py          # s · l · g 를 눌러 보며 터미널 2 의 x 가 0 / 0.1 / 0.3 으로 바뀌는지
```

## 자율주행 코드에서 바뀐 것

`mobile_robot/self_driving/launch/self_driving.launch.py` 에 `cmd_vel_out` 인자 하나 (기본값 = 원래 토픽 `/controller/cmd_vel` → **관문 없이 켜면 예전과 똑같음**).
`self_driving.py` 는 고치지 않았습니다.

## 알아 둘 점

- 관문이 차를 붙잡고 있는 동안에도 자율주행은 "달리는 중" 이라고 생각합니다. 그래서 자율주행 안의 **시간으로 재는 동작**(횡단보도 감속 시간 `crosswalk_length / slow_down_speed`, 표지판 기억 `sign_memory`, `cross_cooldown`)은 그동안에도 시간이 흐릅니다. ③ 은 표지판 없는 횡단보도라 1초 정지는 없지만, 출발한 직후 감속이 일찍 끝날 수 있습니다 → 합동 시험에서 확인
- 자율주행은 횡단보도 근처에서 이미 `slow_down_speed`(0.1)로 줄입니다. ③ 도 횡단보도라 `slow` 가 겹칠 수 있는데, 둘 다 0.1 이라 문제없습니다
- 주차(`park_action`)의 옆걸음 명령도 관문을 지나갑니다. 평소엔 통과라 그대로 갑니다

## 노트북에서 시험 (ROS2 없이)

```bash
cd common/arm_gate
python -m pytest -q test        # 관문 판단 · 상태 보내기 · 자동 점검 24개
```
