"""차가 지금 무엇을 하는지 한 단어로 정하기.

ROS 없이 계산만 하는 파일이라 PC 에서 pytest 로 시험할 수 있다.
빵판 LED(breadboard_node.py)와 나중에 만들 차 불빛이 같이 쓴다.

재료 두 가지 (둘 다 '듣기만' 하고, 팀원 코드는 고치지 않음)
1) self_driving 이 남기는 행동 한 줄 로그  '[ACT] 차선 따라 주행'  (/rosout 토픽으로 들어옴)
   → 우회전 중인지, 주차 중인지 안다
2) 바퀴로 가는 속도 명령 /controller/cmd_vel
   → 실제로 움직이는지 멈췄는지 안다
     (팔이 stop 을 보내 관문이 차를 세우면 로그는 여전히 '주행'이라서, 속도로 한 번 더 확인)
"""
import re

# 상태 이름
OFF = 'off'                # self_driving 이 안 켜져 있음
DRIVING = 'driving'        # 주행 중
STOPPED = 'stopped'        # 멈춤 (신호 대기, 횡단보도, 팔 앞 정지 ...)
RIGHT_TURN = 'right_turn'  # 우회전 중
PARKING = 'parking'        # 주차 중
PARKED = 'parked'          # 주차 완료 후 전체 점멸

# self_driving 의 [ACT] 문장에 이 말이 들어 있으면 그 상태로 본다 (self_driving.py 의 set_act / act_event 문장)
RIGHT_TURN_WORDS = ('우회전 중', '모서리 우회전')  # '④ → ⑤ 우회전 중', '모서리 우회전'
PARK_WORD = '주차'                               # '주차 중 (P)', 'P 접근 ... → 주차 시작', 'P 표지판 보고 주차 자리까지 직진'
PARK_END_WORDS = ('완료', '실패', '정지')        # '주차 이동 완료 ...', '주차 실패 → 정지', '주차 중 멈춤 → 정지' 는 주차 끝 → 멈춤으로

STATES = (OFF, DRIVING, STOPPED, RIGHT_TURN, PARKING, PARKED)

# 손으로 상태를 보내 불빛만 시험하는 토픽 (state_keys.py 가 보냄, std_msgs/String)
MANUAL_TOPIC = '/car_work/light_state'

ANSI_COLOR = re.compile(r'\x1b\[[0-9;]*m')       # 로그 글자색 코드 '\033[1;34m' 같은 것


def act_from_log(text):
    """로그 한 줄에서 [ACT] 뒤 문장만 꺼냄. ACT 줄이 아니면 None.

    '\\x1b[1;34m[ACT] 차선 따라 주행\\x1b[0m' → '차선 따라 주행'
    """
    text = ANSI_COLOR.sub('', text)
    if '[ACT] ' not in text:
        return None
    return text.split('[ACT] ', 1)[1].strip()


class DriveState:
    """들어온 로그 · 속도를 모아 두었다가 state() 로 지금 상태 하나를 돌려줌"""

    def __init__(self, move_eps=0.001):
        self.move_eps = move_eps   # 이보다 작은 속도는 0(멈춤)으로 봄
        self.act = ''              # 마지막 [ACT] 문장
        self.moving = False        # 마지막 바퀴 명령이 0 이 아니었나
        self.running = False       # self_driving 노드가 살아 있나

    def on_act(self, act):
        self.act = act or ''

    def on_cmd_vel(self, vx, vy, wz):
        # vx 앞뒤, vy 옆(주차 옆걸음), wz 회전. 하나라도 0 이 아니면 움직이는 중
        self.moving = max(abs(vx), abs(vy), abs(wz)) > self.move_eps

    def on_running(self, running):
        self.running = running
        if not running:            # 껐다 다시 켜면 예전 문장이 남아 있지 않게
            self.act = ''
            self.moving = False

    def state(self):
        """우선순위: 꺼짐 > 주차 완료 > 주차 > 멈춤 > 우회전 > 주행"""
        if not self.running:
            return OFF
        act = self.act
        # 주차 완료 표시만 추가하고 기존 주행/우회전/주차 중 규칙은 그대로 둔다.
        if not self.moving and ('주차 이동 완료' in act or '주차 완료' in act):
            return PARKED
        # 주차는 옆걸음 사이사이 잠깐 멈춰도 계속 '주차'로 (깜빡임이 끊기지 않게)
        if PARK_WORD in act and not any(w in act for w in PARK_END_WORDS):
            return PARKING
        if not self.moving:
            return STOPPED
        if any(w in act for w in RIGHT_TURN_WORDS):
            return RIGHT_TURN
        return DRIVING


class ManualState:
    """손으로 보낸 상태 (state_keys.py). 마지막으로 받은 지 hold 초 안이면 그 상태를 씀.

    보내는 프로그램을 끄면 hold 초 뒤 저절로 원래(자율주행 상태)로 돌아감.
    """

    def __init__(self, hold=1.0):
        self.hold = hold
        self.value = None
        self.time = None

    def on_msg(self, text, now):
        text = (text or '').strip()
        if text in STATES:          # 모르는 글자는 무시
            self.value, self.time = text, now

    def get(self, now):
        """지금 쓸 손 상태. 없거나 오래됐으면 None"""
        if self.time is None or now - self.time > self.hold:
            return None
        return self.value
