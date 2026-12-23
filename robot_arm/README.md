# 🦾 robot_arm — 로봇암 (SO-ARM)

로봇암 팀 작업 공간입니다. 이 폴더 바로 아래에 패키지(또는 파이썬 프로젝트)를 하나씩 둡니다.

| 패키지 | 하는 일 |
|---|---|
| [so_arm](so_arm/README.md) | 차가 오면 포스트잇 색을 읽고 같은 색 공을 바구니에 넣은 뒤 차를 출발시킴 |

정한 것:
- 팔 제어: `soarm` 라이브러리 (각도 단위). 차와의 통신만 ROS2 (`rclpy`)
- 팔과 카메라는 **팔 전용 Pi**에 연결
- 차와 주고받는 신호: [docs/arm-car-interface.md](../docs/arm-car-interface.md)
