# auto-robot-arm 🚗🦾 (포트폴리오용 사본)

자율주행 차량과 로봇팔을 연계한 공 배달 시스템입니다. 인텔 AI for X 과정에서 4인 팀 "팔자주행"이 6일 동안 만들었습니다.

> 팀 비공개 저장소에서 코드와 문서를 옮긴 **포트폴리오용 사본**입니다. 커밋 기록은 옮기지 않았고, 네트워크 주소와 계정 이름은 예시 값으로 바꿨습니다.

## 코드 출처

- `mobile_robot/self_driving`: 수업에서 받은 `example` 패키지의 자율주행 코드를 바탕으로 팀이 코스에 맞게 고치고 기능을 더한 것입니다. 원본의 저작권은 원저작자에게 있습니다.
- `config/udev`: 수업에서 받은 장치 규칙의 오타를 고친 것입니다.
- `mobile_robot/yolov5_ros2_patch`: 수업에서 받은 `yolov5_ros2` 패키지의 인식 코드를 고친 것입니다.
- `robot_arm/so_arm/model`: SO-101 로봇팔의 공개 모델 자료를 바탕으로 한 것입니다.
- 그 밖의 로봇팔 미션, 웹 조종판, 차량·로봇팔 신호 연동 코드는 4인 팀이 함께 만들었습니다.
- 별도의 오픈소스 라이선스를 부여하지 않았습니다.

## 결과 (팀 발표 자료 기준)

- 로봇팔을 포함한 마지막 리허설 6회 모두 완주, 미션 수행 43~45초
- 최종 설정 주행 시험 12회 중 10회 완주
- 표지판 검출 mAP@0.5 0.96
- 로봇팔 STOP → GO 신호 간격 29초 → 약 6초

## 🏁 대회 미션 한눈에 보기

```
🚗 차가 맵을 시계 방향으로 주행
   ↓
🦾 맵 밖 받침대의 로봇팔 앞 정지 구역에서 멈춤 (팔이 "stop" 신호)
   ↓
🦾 팔이 카메라로 바구니 안 공 색(빨강/파랑)을 읽고, 같은 색 공을 바구니에 넣음
   ↓
🚗 팔이 "go" 신호 → 차가 다시 출발 → ⑥ 주차 칸에서 골인
```

- 공 색은 사람이 입력하지 않고, 팔이 카메라로 스스로 읽습니다.
- 경기 중 외부 통신은 금지이고, **차 Pi ↔ 팔 Pi의 ROS2 통신만** 허용됩니다.
- 차와 팔이 주고받는 신호는 **[docs/arm-car-interface.md](docs/arm-car-interface.md)** 에 정리되어 있습니다.
- ⚠️ **팔과 같이 미션할 때 차는 보드 Button1 (또는 웹 "🚗🦾 팔과 함께") 로 출발합니다 → 관문(`arm_gate`)이 같이 켜져 팔의 `stop` · `go` 를 듣습니다.** `self_driving.launch.py` 만 켜면 팔 신호를 듣지 않습니다. 관문이 켜졌는지 확인하는 법: [common/arm_gate](common/arm_gate/README.md)

## 개발 환경

| 어디서 | 무엇 | 하는 일 |
|---|---|---|
| 💻 노트북 (Windows + WSL) | VS Code, Python 가상환경 | 코드 작성, YOLO 테스트 |
| 🍓 라즈베리파이 5 (차) | Docker | 로봇에 올라가는 컴퓨터 |
| 🐳 파이 안의 컨테이너 `IntelPi` | ROS2 Humble (`ros:humble-export`) | 로봇 노드 실행 |
| 🦾 팔 Pi | ROS2 Humble, `soarm`, OpenCV | SO-ARM101 + 그리퍼 카메라 연결, `robot_arm/so_arm/arm_node.py` 실행 |
| 🖥️ GPU 서버 | YOLOv5 학습 | 모델 학습 → `best.pt` |

로봇 켜는 순서와 빌드 방법은 **[docker/README.md](docker/README.md)** 에 있습니다.

### ROS_DOMAIN_ID 번호표

ROS2는 **같은 번호끼리만** 서로의 토픽이 보입니다.

- **우리 팀 차와 팔은 같은 번호**를 씁니다. 번호가 다르면 팔이 보내는 `stop` / `go`를 차가 받지 못합니다.
- **다른 팀과는 다른 번호**를 씁니다. 같으면 다른 팀 로봇의 토픽과 섞입니다.

| 로봇 | 번호 | 설정하는 곳 |
|---|---|---|
| 🚗 자율주행 로봇 (차 Pi) | 1 | `docker/start_ros.sh` |
| 🦾 로봇암 (팔 Pi) | 1 (차와 같게) | `robot_arm/so_arm/run_arm.sh` |

## 폴더 구조

```
auto-robot-arm/
├── mobile_robot/        # 🚗 자율주행 로봇 — 바로 아래에 ROS2 패키지
│   └── self_driving/    #   자율주행 기준본 (노란 차선 → PID → 표지판·신호등 → 주차)
├── robot_arm/           # 🦾 로봇암
│   └── so_arm/          #   공 배달 미션 (차 감지 → 색 읽기 → 공 넣기 → 차 출발)
├── common/              # 🤝 두 팀이 실제로 같이 쓰게 된 코드만
│   └── arm_gate/        #   차↔팔 관문 (팔 신호대로 차 통과 · 감속 · 정지)
├── config/udev/         # USB 장치 이름 규칙 (오타 수정본)
├── docker/              # 컨테이너 켜기·들어가기 스크립트, 매일 실행 순서
├── docs/                # 설계 문서, 배선도, 회의록
│   └── arm-car-interface.md  # 차 ↔ 팔 신호 약속
└── scripts/             # 설치 보조 스크립트
```

**규칙: 팀 폴더 바로 아래에 패키지 하나씩.** 빈 폴더를 미리 만들지 않고, 필요할 때 만듭니다. 각 폴더의 `README.md`에 무엇이 있는지 적어 둡니다.

## 시작하기

### 💻 노트북에서

```bash
git clone https://github.com/GodOfSeok/auto-robot-arm-portfolio.git
cd auto-robot-arm-portfolio
```

🚗 **차 조종판(web_ui)을 내 노트북에서 켜기** → [`mobile_robot/pc_tools/README.md`](mobile_robot/pc_tools/README.md) (Git 설치 · `git pull` · 더블클릭 도구 3개)

### 🍓 로봇(파이)에서

저장소를 컨테이너와 공유되는 **`~/ros2_ws/src/` 안에** 받습니다. 그래야 `colcon build`가 강사님 패키지(`peripherals`, `yolov5_ros2`, `example`)와 함께 우리 패키지도 찾아서 빌드합니다.

```bash
cd ~/ros2_ws/src
git clone https://github.com/GodOfSeok/auto-robot-arm-portfolio.git
```

> ⚠️ **차 Pi는 지금 이 방식이 아닙니다.** 차 팀은 `self_driving` 폴더만 `~/ros2_ws/src/self_driving` 에 복사해서 쓰고(`pc_tools/send_to_robot.cmd`),
> 저장소는 `~/ros2_ws/auto-robot-arm`(src 밖)에 두고 관문만 `~/ros2_ws/src/arm_gate` 로 연결해 둡니다. 저장소를 src 안에 또 받으면 `self_driving` 이 두 개가 되어 빌드가 깨집니다 → [common/arm_gate 첫 설치](common/arm_gate/README.md)

- 강사님 패키지는 이 저장소에 넣지 않습니다. 고쳐 쓰고 싶은 코드는 우리 폴더(예: `mobile_robot/self_driving/`)로 **복사해서** 고칩니다. 원본은 그대로 둬야 문제가 생겼을 때 비교할 수 있습니다.
- 모델 가중치(`.pt`, `.engine`)는 Git에 올리지 않고 팀 공유 드라이브로 주고받습니다.


