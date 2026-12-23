# 💡 car_lights — 차 상태에 따라 불빛 켜기 (빵판 LED · 차 보드 RGB)

팔 팀원이 만든 차 쪽 불빛 코드입니다. **자율주행 코드(`self_driving`)를 고치지 않고 듣기만** 해서,
차가 지금 무엇을 하는지(주행 · 멈춤 · 우회전 · 주차)에 따라 불빛을 켭니다.

| 차 상태 | 빵판 LED (Pi GPIO 의 RGB LED) | 차 불빛 (확장 보드 RGB1 · RGB2) |
|---|---|---|
| 주행 중 | 빨강 · 파랑 번갈아 (사이렌) | 둘 다 초록 |
| 멈춤 | 꺼짐 | 둘 다 빨강 |
| 우회전 중 | 빨강 · 파랑 사이렌 | 왼쪽 꺼짐, 오른쪽 주황 깜빡 |
| 주차 중 | 주황 깜빡 | 둘 다 주황 깜빡 |
| 주차 완료 | 흰색 깜빡 | 둘 다 흰색 깜빡 |
| 자율주행 꺼짐 | 꺼짐 | 꺼짐 |

> 보드 무반응 원인은 미확정이다. 약 90초 동시 작동을 확인한 뒤 사용자 요청으로
> 모든 주행 경로에서 보드 RGB도 기본 실행한다. 장시간 안정성은 실물 확인이 남아 있다.

## 웹·버튼·팔과 함께 주행에 연결 (2026-11-13)

- `pc_tools/setup_button_start.cmd`가 불빛 파일을 `~/ros2_ws/car_lights/lights/`로 보내고,
  Pi 본체의 `car-lights-led-server.service`를 설치한다. GPIO 준비 실패 시 5초 간격으로 재시도하며,
  설치 도구에서 실행 상태를 확인한다. 서버 실패는 주행을 중단하지 않는다.
- 공통 `self_driving.launch.py`에서 빵판과 보드 RGB를 모두 기본 실행한다
  (`lights:=true car_lights:=true`). 웹·Button1·팔과 함께 자율주행에 동일하게 적용된다.
  버튼 wrapper에는 LED 실행을 따로 넣지 않아 중복 실행하지 않는다.
- 개별 시험에서 보드만 끄려면 `car_lights:=false`, 둘 다 끄려면
  `lights:=false car_lights:=false`. 웹에서는 추가 설정에 넣는다.
  실행 로그의 `breadboard_lights`, `car_board_lights` 프로세스 시작 줄로 확인한다.
- 노드는 `--exit-with-driver`로 실행돼 주행 노드가 사라진 뒤 약 3~4초에 끝난다.
  주행이 처음부터 안 켜지면 약 45초 뒤 종료한다. 수동 실행은 기존처럼 유지된다.
- 같은 종류의 새 불빛 노드는 컨테이너 안 파일 잠금으로 중복 실행을 막는다.
  예전 사본에는 잠금이 없으므로 업데이트 전에 손으로 켠 `car_light_node.py`,
  `breadboard_node.py`, `state_keys.py`는 종료한다. 빵판 서버도 중복 수동 실행하지 않는다.
- 팀원이 정한 주행/정지/우회전/주차 중 조건과 색은 그대로다.
  예외는 `주차 이동 완료` 또는 `주차 완료`이고 속도 명령이 0일 때의 전체 흰색 점멸뿐이다.
  실제 위치 도달이나 실제 모터 정지를 센서로 보장하는 기능은 아니다.
- RGB 전송 간격(0.35초)과 바퀴 통신 코드는 바꾸지 않았다. 이번 연결은
  SDK 동시 쓰기 충돌을 해결했다는 뜻이 아니다. 약 90초 동시 작동은 성공했지만,
  수동 시험의 Ctrl+C 후 정지 문제와 장시간 안정성은 별도 확인이 필요하다.

## 폴더

```
car_lights/
├─ COLCON_IGNORE           colcon build 에서 빼기 (ROS2 패키지 아님, python3 로 바로 실행)
├─ lights/
│  ├─ drive_state.py       차 상태 정하기 (/rosout 의 [ACT] 줄 + /controller/cmd_vel + 노드 목록)
│  ├─ patterns.py          상태 → 색
│  ├─ breadboard_node.py   빵판 ROS2 노드 (컨테이너 안) → 색을 led_server 로
│  ├─ led_server.py        빵판 LED 켜기 (Pi 본체, 컨테이너 밖 — 컨테이너에는 lgpio 가 없음)
│  ├─ udp_led.py · rgb_led.py   노드 → 서버 (UDP 127.0.0.1:47811) · GPIO (lgpio, Pi 5)
│  ├─ car_light_node.py · car_light.py   차 불빛 ROS2 노드 (/ros_robot_controller/set_rgb)
│  ├─ state_keys.py        손으로 상태 보내 불빛만 시험 (/car_work/light_state)
│  └─ led_test.py · car_light_test.py    배선 · 불빛 단독 시험
└─ tests/test_lights.py    PC 시험 (ROS 없이)
```

## 빵판 배선 (Pi 5, 공통 음극 RGB LED)

| 물리 핀 | GPIO | 연결 |
|---|---|---|
| 16 | GPIO23 | 저항 → 빨강 다리 |
| 18 | GPIO24 | 저항 → 초록 다리 |
| 20 | GND | 가장 긴 다리 |
| 22 | GPIO25 | 저항 → 파랑 다리 |

선은 Pi 전원을 끄고 꽂기. 색 다리는 서로 다른 칸에.

## 실행 (차 Pi, 저장소가 `~/ros2_ws/auto-robot-arm` 에 있을 때)

먼저 🚗 차 Pi 터미널 (컨테이너 밖)에서 최신으로: `cd ~/ros2_ws/auto-robot-arm && git switch main && git pull`

| 어디서 | 명령 |
|---|---|
| 🚗 차 Pi (컨테이너 밖) — 배선 시험 | `python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/led_test.py` |
| 🚗 차 Pi (컨테이너 밖) — 빵판 서버, 켜 둠 | `python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/led_server.py` |
| 🚗 컨테이너 `IntelPi` 안 — 빵판 노드 | `cd ~/ros2_ws && source ./install/setup.zsh && python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/breadboard_node.py` |
| 🚗 컨테이너 안 — 차 불빛 (시험할 때만) | `cd ~/ros2_ws && source ./install/setup.zsh && python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/car_light_node.py` |
| 🚗 컨테이너 안 — 손으로 상태 보내기 | `cd ~/ros2_ws && source ./install/setup.zsh && python3 ~/ros2_ws/auto-robot-arm/common/car_lights/lights/state_keys.py` (`1` 주행 `2` 멈춤 `3` 우회전 `4` 주차 `0` 꺼짐 `q` 끝) |

- 불빛 노드는 **바퀴에 아무것도 보내지 않습니다.** 끝낼 때 Ctrl+C → 불빛 끔.
- 컨테이너 밖(`pi@robot:~ $`)에서 노드를 켜면 `No module named 'rclpy'` → 컨테이너(`~/exec_ros.sh`) 안에서.
- 저장소를 다른 곳에 받았거나 PC 에서 `scp` 로 보낸 사본(`~/ros2_ws/car_work`)을 써도 됩니다. 파일끼리만 import 해서 위치는 상관없음.

## 시험 (💻 PC, 저장소 맨 위에서)

```bash
python -m pytest common/car_lights/tests -q
```

상태 판단(`[ACT]` 문장 → 주행 · 멈춤 · 우회전 · 주차)과 색 규칙, 보드로 보내는 간격만 봅니다. 실물 확인은 위 실행으로.

## 확인한 것 (2026-11-11 ~ 13, 실물)

- 빵판: `led_test.py` · `led_server.py` + `breadboard_node.py` + `state_keys.py` 로 모든 상태 색 확인
- 차 불빛: index 1 = 왼쪽, 2 = 오른쪽. 상태별 색 확인. 다만 위 ⚠ 의 보드 멈춤 문제가 남아 있음
- 아직 안 한 것: 실제 자율주행(Button1 출발)과 같이 돌리며 빵판 색 확인
