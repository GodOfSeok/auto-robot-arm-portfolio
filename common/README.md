# 🤝 common — 두 팀 공용

**두 팀이 실제로 같이 쓰게 된 코드만** 여기에 둡니다. (미리 만들어 두지 않기)

| 패키지 | 하는 일 |
|---|---|
| [arm_gate](arm_gate/README.md) | 🚦 차↔팔 관문: 팔 신호(`stop` · `slow` · `go` · `fail`)대로 자율주행 속도 명령을 통과 · 감속 · 정지. 팔과 같이 미션할 땐 `ros2 launch arm_gate self_driving_with_arm.launch.py` |

예시
- 카메라 캘리브레이션 값과 코드
- YOLO 공통 함수
- 팀 간에 주고받을 ROS2 메시지 형식

⚠️ 여기를 고치면 다른 팀 코드가 깨질 수 있습니다. PR은 **양 팀에서 1명씩** 확인합니다.
