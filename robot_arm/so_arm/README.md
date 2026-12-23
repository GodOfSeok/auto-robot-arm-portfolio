# 🦾 so_arm — 공 배달 미션 (SO-ARM101)

차가 팔 앞 정지 구역에 들어오면, 팔이 바구니 포스트잇 색(빨강/파랑)을 읽고 같은 색 공을 넣은 뒤 차를 출발시킨다.
ROS2 패키지가 아니라 **파이썬 스크립트**다 (`colcon build` 필요 없음).

## 🚧 진행 상황 (2026-11-10, 브랜치 `arm/car-auto`)

실제 팔(팔 Pi)로 시험하면서 만든 코드를 `mission/` · `scripts/` · `soarm/` 에 넣었다.
아래 `arm_node.py` 등 처음 틀은 아직 그대로 두었고, ROS2 통신은 다음에 `mission/run.py` 와 합친다.

| 단계 | 상태 | 쓰는 파일 |
| --- | --- | --- |
| 그리퍼 캘리브레이션 고치기 (범위 2016~3607 → 1059~2352, 과부하 원인) | ✅ 실물 | `scripts/gripper_range.py`, `scripts/check_motors.py` |
| 그리퍼 서보 안의 각도 제한도 새 범위로 (예전 제한 2017~3559 때문에 닫기 명령을 무시하던 문제) | ✅ 실물 | `scripts/gripper_range.py --apply`, `scripts/gripper_diag.py` |
| 대기 자세 `wait` (카메라 화면 보며 손으로 맞추고 s) | ✅ 실물 | `mission/basket.py view --free` |
| 공 자세 4개 티칭 + 집기 | ✅ 실물 (말랑한 공이라 '한 번 닫으면 잡음' 으로) | `mission/teach.py`, `mission/pick_test.py red` |
| 차 바구니 안 공 색 읽기 → 같은 색 공 집기 | ✅ 실물 | `mission/run.py` |
| 차 바구니 찾기 (공을 색으로 찾고 그 둘레에서 바구니 모양) | 🔄 실물 시험 중 — 회색 책상에서 가끔 틀림, 검은 바탕(실제 차)에서 다시 | `mission/basket.py learn` |
| 바구니 화면 위치 → 공 떨어뜨리는 자세 (손으로 가르친 예시 3개 이상으로 계산) | 🔄 코드 ✅, 실물 다시 가르치는 중 | `mission/basket.py teach` · `test` |
| 카메라를 가장 넓은 모드로 (MJPG 1280x720 30fps, 늘 최신 화면) | ✅ 코드 · 실물 모드 확인 | `soarm/vision.py` `LatestFrame` |
| YOLO 학습용 사진 모으기 (그리퍼 카메라, 키 · 자동 저장) | ✅ 실물 (334장 → Roboflow 라벨) | `mission/collect.py` |
| YOLOv8n 학습 (GPU 서버, 클래스 `car` · `basket` · `red_ball` · `blue_ball`) | ✅ v1: mAP50 car 0.99 · basket 0.93 (공은 사진이 적어 다음 버전) | 서버 `yolo detect train` |
| YOLO 를 팔 Pi CPU 로 (ONNX + onnxruntime, torch 없이) | ✅ 실물 확인 (잘 찾음) | `mission/detector.py`, `mission/yolo_view.py` |
| 차와 ROS2: 팔 Pi 컨테이너 안 가짜 팔 ↔ 가짜 차 | ✅ 실물 (`so101-lab:humble` 컨테이너, `ROS_DOMAIN_ID=1`) | `mission/car_link.py`, `scripts/fake_arm.py` · `fake_car.py` |
| 차와 ROS2: 팔 Pi → 차 Pi (같은 와이파이) | ✅ 실물 — 차 Pi 컨테이너에서 `slow` · `stop` · `go` 받음 | |
| 진짜 차가 신호대로 감속 · 정지 · 출발 (키보드 가짜 팔) | ✅ 실물 — 차가 slow · stop · go 대로 움직임 | `scripts/fake_arm.py` + 차 Pi `arm_gate` |
| `run.py` 에 YOLO + `CarLink` 연결: car 가 보이면 slow, 바구니 가운데가 정지 구역에 2장 연속이면 stop, 넣으면 go / 못 넣으면 fail | ✅ 코드 · 🔄 실물 시험 중 (색 판단 ✅, 파란 공 넣기 ✅, 빨간 공은 넣지 못하고 되돌려 놓음 → 원인 확인 중) | `mission/run.py` (`watch_car`, `report`) |
| 정지 구역 정하기 (화면에 네모, 차가 stop 뒤 더 가는 만큼 앞당겨 그림) | ✅ 실물 | `mission/basket.py zone` |
| 공을 든 그리퍼가 카메라를 가려 바구니를 못 보면 → 집기 전에 본 자리로 넣기 | ✅ 코드 · 실물 시험 전 | `mission/run.py` `place(before=)` |
| 미션 전체를 팔 Pi 컨테이너 안에서 (팔 · 카메라 · YOLO · ROS2) | ✅ 실물 (`onnxruntime` 은 `.pydeps` 에, 창은 X11) | 아래 "컨테이너에서 미션" |

### 미션 흐름 (`mission/run.py`)

```
wait 자세 ─▶ 카메라에 바구니가 5장 연속 보임 (= 차 도착) ─▶ 바구니 상자 안 공 색 (5장 연속 같은 색)
   ▲                                                                  │
   │                                                                  ▼
바구니가 사라질 때까지 대기 ◀─ wait ◀─ 떨어뜨리기 ◀─ 바구니 위치 다시 보기 (wait) ◀─ 같은 색 공 집기
```

- 바구니 찾기 (`mission/basket.py` `locate`): ① 빨강 · 파랑 공 후보를 색으로 → ② 후보 둘레에서만 배운 바구니 사진과 닮은 곳 (템플릿 매칭)
  → ③ 없으면 화면 전체 → ④ 그래도 없으면 공 자리. 화면 다른 곳의 '바구니 닮은 것' 에 속지 않는다
- 떨어뜨리는 자세 (`drop_plan`): 바구니를 여러 자리에 놓고 손으로 가르친 (화면 위치, 자세) 예시들로
  '화면 위치 → 손끝 앞뒤 · 좌우' 1차 식을 맞추고, 높이 · 기울기는 예시 평균 → 역기구학 → 위 5 cm 를 거쳐 내려감
- 팔이 혼자 1 cm 씩 움직이며 재는 방식(이전 버전)은 카메라가 그리퍼에 달려 회전까지 같이 일어나서 틀어졌다 → 버림

처음 틀(`arm_actions.py`)과 다르게 바꾼 것
- 표시물: 포스트잇 → **차 바구니 안의 공** (포스트잇은 `run.py --sticky` 로 남겨 둠)
- 잡았는지: 부하 → 그리퍼 % (`--check-grip`). 실제 공이 말랑해서 기본은 '한 번 닫으면 잡았다고 봄'
- 자세 이름: `pick_red` → `red`. 바구니에 놓는 자세는 고정이 아니라 카메라로 매번 계산
- 움직이기 전에 토크가 켜졌는지 확인 (`soarm/safety.py` `ensure_locked`), 그리퍼가 명령에 안 움직이면 오류로 멈춤,
  모든 스크립트가 끝날 때 3초 세고 토크 풀기
- 포트를 안 적어도 됨 (`SOARM_PORT` → 꽂힌 보드 하나), 속도 450 / 공 근처 180 틱/초

### 팔 Pi에서 실행

```bash
cd robot_arm/so_arm
mkdir -p data && cp ~/so101-lab/data/calibration.json data/   # 이 팔의 캘리브레이션 (Git 에 안 올라감)
python3 scripts/check_motors.py                                # 모든 관절 '범위 안' 인지
python3 scripts/gripper_range.py --apply                       # 그리퍼 서보 각도 제한 = 캘리브레이션 범위
python3 mission/basket.py view --free                          # wait 자세 (카메라 보며 손으로, s 로 저장)
python3 mission/teach.py above_red red above_blue blue         # 공 자세
python3 mission/pick_test.py red                               # 집기만
python3 mission/basket.py learn                                # 바구니 사진 (창에서 a 로 여러 장)
python3 mission/basket.py teach                                # 떨어뜨리는 자리 예시 3개 이상 (창에서 Enter / m)
python3 mission/basket.py test                                 # 바구니 놓고 Enter → 그 위로 가는지
python3 mission/run.py --once                                  # 전체
```

YOLO (팔 Pi): `data/models/best.onnx` 에 학습한 모델을 넣고

```bash
pip3 install --break-system-packages onnxruntime                # 처음 한 번 (torch 필요 없음)
python3 mission/collect.py                                     # 학습 사진 모으기 (Space · a)
python3 mission/yolo_view.py                                   # 찾은 차 · 바구니 · 공을 네모로, 초당 장수
```

`data/` (캘리브레이션 · 자세 · 그리퍼 기준 · 바구니 사진 · 예시) 와 `project/` 는 팔마다 달라서 Git 에 안 올린다.
PC 에서 시험: `pip install pytest numpy opencv-python pyserial` 후 이 폴더에서 `python -m pytest -q` (가상 팔 · 가짜 카메라, 105개).

### 컨테이너에서 미션 (팔 Pi)

ROS2 (차와 통신) 가 컨테이너 안에만 있어서, 미션 전체를 `so101-lab:humble` 컨테이너에서 돌린다 (팔 · 카메라는 `/dev` 로 보임).

```bash
# 🦾 팔 Pi 터미널 (VNC 화면 안 터미널)
xhost +local:
cd ~/so101-lab && ROS_DOMAIN_ID=1 docker compose -f docker/compose.yaml run --rm --name armros   -e DISPLAY=:0 -e PYTHONPATH=/root/so101-lab/.pydeps -v /tmp/.X11-unix:/tmp/.X11-unix so101

# 🦾 팔 Pi 컨테이너 armros
pip3 install --target /root/so101-lab/.pydeps "onnxruntime==1.19.2" "numpy<2"   # 처음 한 번
python3 mission/basket.py zone          # 정지 구역 (z 로 그리기)
python3 mission/run.py --once --no-car  # 차 신호 없이 (화면에만)
python3 mission/run.py --once           # 진짜 차 (차 Pi 에서 ros2 launch arm_gate self_driving_with_arm.launch.py)
```

### 추가한 폴더

| 폴더 | 하는 일 |
| --- | --- |
| `soarm/` | 실습 `soarm` 라이브러리를 복사해서 고친 것 (+ `safety.py` 토크 확인 · `vision.py` 색 물체 찾기 · 최신 화면 · `cartesian.py` cm 단위 이동 · 역기구학) |
| `model/` | 기구학용 URDF (`soarm/kinematics.py` 가 읽음) |
| `mission/` | `teach` 공 자세 · `grip_test` 집기 기준 · `pick_test` 집기 시험 · `basket` 바구니 찾기 · 떨어뜨리는 자리 · `run` 전체 · `sticky` 포스트잇 · `collect` 학습 사진 · `detector` YOLO · `yolo_view` YOLO 확인 창 · `car_link` 차 통신 |
| `scripts/` | 점검 도구: `check_motors` · `gripper_range` · `gripper_diag` · `gripper_watch` · `cam_view` · `jog` · `cam_check` · `arm_view` (팔 카메라만 차 조종판으로, `--yolo`) · `fake_arm` · `fake_car` |
| `tests/` | 가상 팔 · 가짜 카메라 시험 |

## 파일 (처음 틀)

| 파일 | 담당 | 하는 일 |
| --- | --- | --- |
| `vision.py` | A | 차 도착·떠남 감지, 포스트잇 색 읽기, 바구니 안 공 확인. 단독 실행하면 튜닝 화면 |
| `arm_actions.py` | B | 대기 자세, 집기(부하로 확인), 넣기. 단독 실행하면 빨간 공 1회 시험 |
| `arm_node.py` | A+B | 전체 순서(상태 머신) + 차와 ROS2 통신, 오류 복구, 로그 |
| `config/vision.json` | A | 색 범위, 화면 구역 숫자 (대회장 조명에서 다시 맞춤) |
| `config/README.md` | B | 티칭할 자세 목록과 그리퍼·부하 기록표 |
| `run_arm.sh` | | ROS2 환경 + `ROS_DOMAIN_ID` 설정 후 실행 |
| `so_arm.service` | | 전원 켜면 자동 실행 (systemd) |

차와 주고받는 신호는 **[docs/arm-car-interface.md](../../docs/arm-car-interface.md)** 에 있다.

## 흐름

```
A0 대기 자세 ─▶ A1 차 도착 (정지 구역에 3장 연속) ─▶ A2 stop 전송
   ▲                                                      │
   │                                                      ▼
차가 떠남 ◀─ A7 대기 자세로 올린 뒤 go / fail ◀─ A3 색 읽기 (10장 연속 같은 색)
                     ▲                                    │
                     │                                    ▼
             A6 공 확인 (못 보면 한 번 더) ◀─ A5 넣기 ◀─ A4 집기 (최대 3번)
```

- 오류가 나면: 팔을 대기 자세로 올리고, 차를 세워 둔 상태였으면 `fail`을 보내 차를 보낸 뒤 다시 대기한다.
- 신호는 최소 3번 보낸다. 차가 `/car/state`로 대답하면 대답이 올 때까지(최대 2초) 보낸다.

## 실행

```bash
# 처음 한 번
sudo usermod -aG dialout $USER     # 팔 USB 포트 권한 (다시 로그인해야 적용)
pip install -r requirements.txt

# 1) 카메라 튜닝: 클릭하면 HSV 값 출력, s 키로 사진 저장
python3 vision.py

# 2) 팔만 시험 (빨간 공 1회, 느린 속도)
python3 arm_actions.py

# 3) 전체 미션
bash run_arm.sh
```

기록은 화면과 `logs/arm_날짜.log`에 같이 남는다 (Git에는 안 올라감).

## 환경변수

| 이름 | 기본값 | 뜻 |
| --- | --- | --- |
| `ROS_DOMAIN_ID` | `1` | 차와 **같은** 번호 |
| `SOARM_PORT` | `/dev/ttyACM0` | 팔 USB 포트 (윈도우는 `COM4`) |
| `ARM_CAMERA` | `0` | 그리퍼 카메라 번호 (`ls /dev/video*`) |

## 대회 전 맞춰야 할 숫자

- [ ] `config/README.md`의 자세 전부 저장
- [ ] `arm_actions.py`: `GRIP_OPEN`, `GRIP_CLOSE`, `LOAD_MIN`
- [ ] `config/vision.json`: 색 범위, `stop_zone`, `basket_roi`, `check_roi`
- [ ] `config/vision.json`: `road_exclude`에 받침대 옆 공 자리 넣기 (공을 포스트잇으로 읽으면 -20)
- [ ] `so_arm.service`: `User`와 경로를 팔 Pi에 맞게
