# 🚗 mobile_robot — 자율주행 로봇

이 폴더 바로 아래에 **ROS2 패키지를 하나씩** 둡니다. (패키지 = `package.xml`이 있는 폴더)

| 패키지 | 하는 일 | 실행 |
|---|---|---|
| [`self_driving`](self_driving/) | 자율주행 기준본: 노란 차선 → PID 조향 → 표지판·신호등 판단 → 주차 | `ros2 launch self_driving self_driving.launch.py` |
| [`traffic_sign_training`](traffic_sign_training/) | 표지판·신호등 YOLO 학습 순서와 스크립트 (ROS2 패키지 아님) | `bash train.sh` (GPU 서버) |

## 새 기능을 만들 때

- 자율주행 동작을 바꾸는 거면 → `self_driving` 안에서 작업
- 완전히 새로운 기능이면 → 이 폴더에 새 패키지 만들기
  ```bash
  cd mobile_robot
  ros2 pkg create --build-type ament_python <패키지이름>
  ```
- 강사님 원본(`~/ros2_ws/src/example` 등)은 직접 고치지 말고, 필요한 부분을 여기로 **복사해서** 고칩니다.
