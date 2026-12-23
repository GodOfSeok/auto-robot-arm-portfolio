# docker/ — 로봇 실행 환경

로봇카의 ROS2 환경은 라즈베리파이 위의 Docker 컨테이너(`ros:humble-export` 이미지, ROS2 Humble) 안에 있습니다.

| 파일 | 하는 일 | 상태 |
|---|---|---|
| `start_ros.sh` | 컨테이너 `IntelPi` 켜기 (한 번 켜면 재부팅해도 자동으로 다시 켜짐) | ✅ |
| `exec_ros.sh` | 켜진 컨테이너 안으로 들어가기 | ✅ |

`start_ros.sh`의 `ROS_DOMAIN_ID=01`은 **우리 팀 차와 팔이 같은 번호**(1), 다른 팀과는 다른 번호로 씁니다 (루트 README 번호표). 번호가 다르면 팔의 `stop` / `go` 를 차가 못 받습니다.

파이 홈 폴더에서 쓰려면:

```bash
cp ~/ros2_ws/src/auto-robot-arm/docker/*.sh ~/
chmod +x ~/start_ros.sh ~/exec_ros.sh
```

## 매일 로봇 켜는 순서

```bash
# 🍓 파이 화면(VNC/모니터)의 터미널에서 — 창 띄우기 권한 때문에 VS Code 터미널 말고 여기서
xhost +local:              # 재부팅하면 사라지는 화면 권한 다시 주기
./start_ros.sh             # docker ps 에 컨테이너가 없을 때만
tmux new -s ros            # 연결이 끊겨도 유지, 칸 나누기

# 각 칸에서 (Ctrl+b % 좌우, Ctrl+b " 위아래)
./exec_ros.sh              # 🐳 컨테이너 들어가기
cd ~/ros2_ws
source ./install/setup.zsh # 칸마다 해야 함
```

| 칸 | 명령 | 하는 일 |
|---|---|---|
| 1 | `ros2 launch peripherals depth_camera.launch.py` | 깊이 카메라 켜기 |
| 2 | 아래 `yolo_detect` 명령 | 카메라 영상에서 YOLO로 물체 찾기 |
| 3 | `ros2 topic list`, `rqt` | 토픽 확인, `/result_img` 보기 |

```bash
ros2 run yolov5_ros2 yolo_detect --ros-args \
  -p device:=cpu \
  -p pub_result:=true \
  -p image_topic:=/ascamera/camera_publisher/rgb0/image
```

## 🦾 팔과 같이 미션할 때 (대회 · 합동 시험)

자율주행만 켜면(`ros2 launch self_driving self_driving.launch.py`) **팔 신호를 듣지 않습니다.**

- **대회 · 합동 시험**: 보드 **Button1** (또는 웹 "🚗🦾 팔과 함께" ▶) → 관문이 자동으로 같이 켜짐. 따로 명령 없음
  → 확인 · 주의는 [common/arm_gate "대회"](../common/arm_gate/README.md)
- **손으로 켤 때만** (점검 · 개발, 웹 · 버튼 주행이 꺼져 있을 때):

```bash
# 🐳 컨테이너 안
cd ~/ros2_ws
colcon build --symlink-install --packages-select self_driving arm_gate
source ./install/setup.zsh
ros2 launch arm_gate self_driving_with_arm.launch.py start_controller:=false   # 자율주행 + 차↔팔 관문 (컨트롤러는 버튼 수신기가 늘 켜 둔 것)
```

- 관문은 저장소를 `~/ros2_ws/auto-robot-arm`(src 밖)에 두고 `~/ros2_ws/src/arm_gate` 로 연결해서 씀 (차 팀 `self_driving` 복사본과 겹치지 않게) → [common/arm_gate 첫 설치](../common/arm_gate/README.md)
- ⚠️ 관문 · 점검 도구는 바퀴로 속도를 보냄 → **다른 사람이 주행 중일 때 켜지 않기**
- 처음 한 번: 관문 자동 점검 `ros2 run arm_gate arm_gate` + 다른 칸에서 `ros2 run arm_gate selftest` (차를 들어 올리고)
- 팔 Pi 도 `ROS_DOMAIN_ID=1`, 두 Pi 가 **같은 와이파이**
- 신호가 오는지 확인: `ros2 topic echo /arm/command` (팔 → 차), `ros2 topic echo /car/state` (차 → 팔)
- 자세한 내용: [common/arm_gate/README.md](../common/arm_gate/README.md)

## 빌드 (🐳 컨테이너 안, `~/ros2_ws`에서)

```bash
# 우리 패키지만 빌드 (빠름)
colcon build --symlink-install --packages-select <패키지이름>

# 작업공간 전체
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

source ./install/setup.zsh
```

## 자주 만나는 오류

| 메시지 | 원인 / 해결 |
|---|---|
| `Package '...' not found` | 그 터미널 칸에서 `source ./install/setup.zsh`를 빠뜨림 |
| `Authorization required ...` | 화면 권한. 파이 화면 터미널에서 `xhost +local:` 후 다시 실행 |
| 다른 사람 로봇 토픽이 보임 | `ROS_DOMAIN_ID`가 겹침 → 루트 README의 번호표 확인 |
| 팔이 `stop` 을 보내도 차가 안 멈춤 | ① `self_driving.launch.py` 로 켬 → `arm_gate` 의 launch 로 켜기 ② 두 Pi 의 `ROS_DOMAIN_ID` 가 다름 ③ 다른 와이파이 |
| `Package 'arm_gate' not found` | `--packages-select self_driving arm_gate` 로 빌드 안 함, 또는 `source` 빠뜨림 |
