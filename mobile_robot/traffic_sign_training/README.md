# traffic_sign_training — 교통 표지판·신호등 모델 학습

우리 트랙의 표지판을 로봇 카메라로 찍어 YOLOv5를 학습하고, `self_driving`에 적용하는 과정입니다.

```
1 촬영 → 2 라벨링 → 3 YOLO 변환 → 4 서버로 전송 → 5 학습 → 6 로봇 적용
 🐳컨테이너  🐳          🐳            🍓→🖥️          🖥️       🍓🐳
```

사진·라벨·`best.pt`는 용량이 커서 **Git에 올리지 않습니다** (팀 공유 드라이브 사용).
이 폴더에는 순서, `classes.names`, 학습 스크립트만 둡니다.

## ⚠️ 클래스 이름 규칙 (가장 중요)

라벨 이름은 [`classes.names`](classes.names)와 **철자·소문자·순서까지 똑같이** 씁니다.

```
go  right  park  red  green  crosswalk  yellow
```

⚠️ **`yellow`는 나중에 추가한 클래스입니다.** 강사님 `self_driving.py`의 클래스 목록에는 `yellow`가 없어서,
이 모델을 로봇에 넣기 전에 `self_driving.py`의 `self.classes`와 launch 의 `classes`에 `yellow`를 추가하고
노란불일 때의 동작을 코드로 정해야 합니다. (안 하면 `yellow`를 찾는 순간 노드가 오류로 멈춤)

Roboflow 로 내보내면 클래스 번호가 **알파벳순**(`crosswalk, go, green, park, red, right, yellow`)이 되므로,
launch 의 `classes` 순서도 그 순서에 맞춥니다.

`self_driving.py`가 이 이름(`'red'`, `'crosswalk'` …)으로 판단하기 때문에, `Red`나 `cross_walk`로 라벨링하면 학습은 돼도 **로봇이 신호를 무시합니다.**

---

## 1. 사진 촬영 (🐳 컨테이너)

```bash
# [파이] 컨테이너 들어가기
./exec_ros.sh
~/.stop_ros.sh                                   # 자동 실행 중인 앱 종료
ros2 launch peripherals depth_camera.launch.py   # 카메라 켜기

# [새 터미널 → 컨테이너 진입 후]
mkdir -p /shared/traffic_sign
python3 ~/software/collect_picture/main.py       # 스페이스 = 저장, Quit = 종료
```

`/shared`는 파이의 `~/docker/shared`와 같은 폴더라서, 컨테이너를 지워도 사진은 남습니다.

👉 **표지판별 상세 촬영 순서와 체크표: [PHOTO_PLAN.md](PHOTO_PLAN.md)**

### 촬영 기준 (요약)

| 조건 | 구성 |
|---|---|
| 거리 | 가까이(화면 1/2) / 중간(1/5) / 멀리(1/10 이하), 각 약 60장 |
| 각도 | 정면, 좌우 30°, 살짝 위에서 |
| 화면 위치 | 가운데, 왼쪽, 오른쪽, 위·아래 구석 |
| 조명 | 평소 / 어둡게 / 역광, 각 약 1/3 |
| 배경 | **실제 트랙 약 70%**, 벽·책상 20%, 흰 배경 10% |
| 어려운 상황 | 반쯤 가려짐, 화면 끝에 걸침, 약 20장 |
| 표지판 없는 사진 | 전체의 약 10% |

**로봇 카메라 높이에서, 로봇이 실제로 다닐 곳에서** 찍는 게 가장 중요합니다.

## 2. 라벨링 (🐳 컨테이너)

```bash
python3 ~/software/labelImg/labelImg.py
```

- Open Dir → `JPEGImages`, Change Save Dir → `Annotations`
- `W` = 박스 그리기, 이름 입력, `Ctrl + S` = 저장
- 신호등은 켜진 색으로: 빨간불 = `red`, 초록불 = `green`

## 3. YOLO 형식으로 변환 (🐳 컨테이너)

```bash
cp <저장소>/mobile_robot/traffic_sign_training/classes.names /shared/traffic_sign/classes.names
python3 ~/software/collect_picture/xml2yolo.py \
  --data /shared/traffic_sign --yaml /shared/traffic_sign/data.yaml
```

## 4. 서버로 보내기 (🍓 파이)

```bash
cd ~/docker/shared
tar czf traffic_sign.tar.gz ./traffic_sign/
scp ./traffic_sign.tar.gz <서버계정>@<서버IP>:~/Downloads/
```

서버에서 압축을 풀고, `data.yaml`의 `train:`/`val:` 경로를 **전체 경로**로 고칩니다.
(상대 경로면 `Dataset not found` 오류)

```bash
tar xzf ~/Downloads/traffic_sign.tar.gz -C ~/Downloads
nano ~/Downloads/traffic_sign/data.yaml
```

## 5. 학습 (🖥️ GPU 서버, yolov5 폴더·가상환경 켠 상태)

```bash
nvidia-smi                                  # 비어 있는 GPU 번호 확인
bash train.sh ~/Downloads/traffic_sign/data.yaml 0
```

[`train.sh`](train.sh)는 `yolov5s`, 이미지 640, 최대 100에폭, 15에폭 동안 안 나아지면 자동 종료로 학습합니다.
결과는 `runs/train/traffic_sign*/`에 쌓입니다. `results.png`(학습 곡선), `confusion_matrix.png`(헷갈린 표지판)를 꼭 확인합니다.

## 6. 로봇에 적용 (🍓 파이 · 🐳 컨테이너)

```bash
# [노트북 or 파이] 서버에서 best.pt 받아 yolov5_ros2 모델 폴더에 넣기
cp best.pt ~/ros2_ws/src/yolov5_ros2/config/traffic_sign_custom.pt

# [🐳 컨테이너]
cd ~/ros2_ws && colcon build --symlink-install --packages-select yolov5_ros2 self_driving
source ./install/setup.zsh

# 우리 모델로 자율주행
ros2 launch self_driving self_driving.launch.py model:=traffic_sign_custom

# 비교용: 강사님 원본 모델
ros2 launch self_driving self_driving.launch.py
```
