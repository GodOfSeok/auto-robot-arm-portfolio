# 🚗 ↔ 🦾 차와 팔의 약속 (인터페이스)

두 팀이 같이 지키는 약속입니다. 바꿀 때는 **양 팀 1명씩** 확인합니다.

> ⚠️ `제안` 표시는 아직 확정이 아닙니다. 차 팀과 정하면 `확정`으로 바꿉니다.
>
> 코스 전체와 ③ 상차 위치는 팀 기준 문서 **[mission.md](mission.md)** 를 따릅니다. 이 문서는 그중 ③에서 차와 팔이 주고받는 신호만 자세히 다룹니다.

## 계획 A → 안 되면 계획 B

두 가지 방식을 순서대로 시험합니다. **먼저 계획 A**를 해 보고, 잘 안 되면 계획 B로 바꿉니다.

| | **계획 A (먼저)**: 팔이 신호를 보냄 | 계획 B (예비): 차가 신호를 보냄 |
| --- | --- | --- |
| 멈추는 시점은 누가 정하나 | 🦾 팔이 카메라로 차를 보고 `stop` | 🚗 차가 ③ 횡단보도를 찾아 스스로 멈추고 알림 |
| 토픽 | `/arm/command`: `stop` / `go` / `fail`<br>(선택) `/car/state`: `moving` / `stopped` | `/delivery/arrived`: 차 → 팔 "③ 도착"<br>`/delivery/result`: 팔 → 차 `done` / `fail` |
| 좋은 점 | 차가 ③을 몰라도 됨 (③ 바로 앞에 번호 없는 횡단보도가 있어 차가 헷갈리기 쉬움) | 정지 위치가 차 기준이라 매번 비슷함 |
| 걱정되는 점 | 신호가 늦으면 차가 지나쳐 멈춤 → 팔이 닿는 범위를 벗어날 수 있음 | 차가 ③을 한 번 놓치면 미션 전체 실패 |
| 자세한 내용 | 이 문서 아래 | [mission.md](mission.md) 통신 약속 |

**계획 B로 바꾸는 기준 (제안)**: 계획 A로 10번 시험해서 차가 팔이 닿는 범위 안에 멈추는 횟수가 8번보다 적으면 바꿉니다.

이 문서의 아래 내용은 **계획 A** 기준입니다.

## 전체 흐름

```
차: 맵 주행 ─▶ 팔 앞 정지 구역 진입
팔: 카메라로 바구니 안의 공(빨강/파랑)이 정지 구역에 들어온 것 확인 ─▶ "stop"
차: 즉시 정지 + 빨강 LED (선택: /car/state 에 "stopped")
팔: 바구니 안 공 색 읽기 → 같은 색 공 넣기 → 확인 → 팔을 위로 올림 ─▶ "go" (성공) / "fail" (3번 실패)
차: 출발 + 초록 LED (선택: /car/state 에 "moving") → 계속 주행 → ⑥ 주차
```

> 처음에는 바구니의 포스트잇을 표시로 생각했지만, 실물 시험(PR #5)에서 **바구니 안의 공**을 표시로 쓰는 쪽으로 바뀌었습니다.

## 약속 표

| 항목 | 값 | 상태 |
| --- | --- | --- |
| `ROS_DOMAIN_ID` | **차 Pi와 팔 Pi가 같은 번호** (예: `1`). 다른 팀과는 다르게 | 제안 |
| 팔 → 차 토픽 | `/arm/command` (`std_msgs/String`) | 제안 |
| 팔 → 차 값 | `stop` = 정지 구역 도착, 멈춰라 | 제안 |
| | `go` = 공 넣기 성공, 출발해라 | 제안 |
| | `fail` = 실패(3번 실패 또는 팔 오류), 공 없이 출발해라 | 제안 |
| 차 → 팔 토픽 (선택) | `/car/state` (`std_msgs/String`): `moving` / `stopped` | 제안 |
| 차의 행동 | `stop` → 즉시 정지 + 빨강 LED, `go`/`fail` → 출발 + 초록 LED | 제안 |
| 차의 안전장치 | `stop` 후 60초 안에 `go`/`fail`이 없으면 그냥 출발 | 제안 |
| 같은 신호 여러 번 | 팔은 신호가 빠지지 않게 **같은 값을 3번 이상** 보낸다. 차는 같은 값이 또 와도 문제없게 | 제안 |
| 팔 → 차 값 (추가) | `slow` = 접근 구역 도착, 천천히 와라 (아래 "2단계 정지") | 제안, 시험 전 |

## 2단계 정지: `slow` → `stop` (제안, 시험 전)

> ⚠️ 아직 실물로 시험하지 않은 제안입니다. 계획 A에서 차가 정지 구역을 지나쳐 멈출 때 쓰려는 방법입니다.

`stop` 하나만 쓰면, 차가 빠르게 오다가 신호를 받고 멈추는 사이에 몇 cm 더 미끄러져 정지 위치가 매번 달라질 수 있습니다. 그래서 신호를 두 번에 나눠 보냅니다.

```
팔 카메라 화면 (대기 자세에서 도로를 내려다봄)

   차 진행 방향 ──────────────────────────▶
   ┌────────────────────┬──────────────┐
   │   접근 구역         │   정지 구역   │
   │ 바구니 안 공이 여기  │ 공이 여기     │
   │ 들어오면 → "slow"   │ 들어오면 →    │
   │                    │ "stop"       │
   └────────────────────┴──────────────┘
```

| 신호 | 언제 보내나 | 차가 할 일 |
| --- | --- | --- |
| `slow` | 바구니 안 공이 **접근 구역**에 들어옴 | 주행 속도를 낮춤 (예: 횡단보도 감속 속도 `slow_down_speed = 0.1`과 비슷하게) |
| `stop` | 공이 **정지 구역**에 들어옴 | 즉시 정지 |

- 차가 `slow`를 못 받아도 `stop`은 그대로 동작하므로, 차 팀은 `slow`를 나중에 넣어도 됩니다.
- 시험 방법: 차를 같은 속도로 10번 보내고, `stop`을 받은 뒤 더 간 거리를 잽니다. `slow`가 있을 때와 없을 때를 비교합니다.

### ⚠️ ROS_DOMAIN_ID

ROS2는 같은 번호끼리만 서로 보입니다. 지금 `docker/start_ros.sh`는 차가 `01`로 되어 있으므로, **팔 Pi도 1**로 맞춰야 `stop`/`go`가 전달됩니다. (README 번호표의 "로봇마다 다르게"는 *다른 팀 로봇과* 다르게라는 뜻으로 고쳐야 합니다.)

## 통신 확인 (코드 없이)

```bash
# 차 Pi (컨테이너 안)
ros2 topic echo /arm/command
# 팔 Pi
ros2 topic pub --once /arm/command std_msgs/String "data: stop"
```

차 쪽에 `data: stop`이 뜨면 성공.

## 차 쪽에서 받기: 관문 `arm_gate` (계획 A, 이걸 씁니다)

차 쪽 받는 코드는 `self_driving.py`에 넣지 않고 **관문(검문소) 패키지 [common/arm_gate](../common/arm_gate/README.md)** 로 만들었습니다 (통신은 로봇암 쪽이 맡음).
자율주행 속도 명령이 관문을 거쳐 바퀴로 가고, 관문이 팔 신호대로 통과 · 감속 · 정지시키며 `/car/state`도 대신 보냅니다.

대회 · 합동 시험에서는 보드 **Button1** 출발이 관문을 같이 켭니다 (웹 "🚗🦾 팔과 함께" 도 같음). 손으로 켤 때만:

```bash
ros2 launch arm_gate self_driving_with_arm.launch.py start_controller:=false   # 차 Pi 컨테이너: 자율주행 + 관문
```

### (참고) 관문 없이 `self_driving.py`에 직접 넣는 예시

관문을 쓰지 않기로 바뀔 때만 참고합니다 (이름·구조는 차 팀 코드에 맞게).

```python
from std_msgs.msg import String

# __init__ 안
self.arm_hold = False          # True면 팔 작업 중 → 멈춰 있어야 함
self.arm_hold_since = 0.0
self.car_state_pub = self.create_publisher(String, '/car/state', 10)   # 선택
self.create_subscription(String, '/arm/command', self.arm_command_callback, 10)

def arm_command_callback(self, msg):
    if msg.data == 'stop' and not self.arm_hold:
        self.arm_hold = True
        self.arm_hold_since = time.time()
        self.mecanum_pub.publish(Twist())          # 즉시 정지
        self.car_state_pub.publish(String(data='stopped'))
    elif msg.data in ('go', 'fail') and self.arm_hold:
        self.arm_hold = False
        self.car_state_pub.publish(String(data='moving'))

# 주행 루프에서 속도를 보내기 전에
if self.arm_hold:
    if time.time() - self.arm_hold_since > 60:     # 안전장치
        self.arm_hold = False
    else:
        self.mecanum_pub.publish(Twist())
        self.car_state_pub.publish(String(data='stopped'))
        return
```
