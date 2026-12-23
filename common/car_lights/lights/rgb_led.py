"""빵판 RGB LED 를 Pi 5 GPIO 로 켜고 끄기 (lgpio 사용).

배선 (2026-11-11)
  물리 16번 = GPIO23 → 저항 → LED 빨강 다리
  물리 18번 = GPIO24 → 저항 → LED 초록 다리
  물리 22번 = GPIO25 → 저항 → LED 파랑 다리
  물리 20번 = GND    → LED 가장 긴 다리 (공통 음극)

왜 lgpio 인가: Pi 5 는 GPIO 칩(RP1)이 바뀌어서 옛 RPi.GPIO 방식이 그대로는 안 됨.
lgpio 는 Pi 5 에서 되고, 밝기 조절(PWM)도 돼서 주황(빨강 + 초록 조금)을 만들 수 있음.
lgpio 를 못 쓰면 GPIO 는 안 건드리고 화면에 색만 찍는 '연습 모드'로 돈다.
"""
import os

# lgpio 는 작업 폴더에 임시 파일(.lgd-nfy*)을 만든다 → 쓸 수 있는 /tmp 로
os.environ.setdefault('LG_WD', '/tmp')

PINS = (23, 24, 25)   # (빨강, 초록, 파랑) GPIO 번호 (물리 핀 16, 18, 22)
PWM_HZ = 500          # 밝기 조절을 1초에 500번 깜빡여서 함 (눈에는 안 보임)


def _gpiochip():
    """Pi 5 핀 줄은 커널에 따라 gpiochip4 또는 gpiochip0. gpiochip4 가 있으면 그쪽(새 커널에선 0 을 가리키는 바로가기)"""
    return 4 if os.path.exists('/dev/gpiochip4') else 0


class RgbLed:
    def __init__(self, pins=PINS, common_anode=False, dry_run=False):
        self.pins = pins
        self.common_anode = common_anode   # 긴 다리가 + 에 가는 LED 면 True (켜짐/꺼짐이 반대)
        self.last = None
        self.lg = None
        self.h = None
        self.error = None
        if dry_run:
            self.error = '연습 모드 (--dry-run)'
            return
        try:
            import lgpio
            self.h = lgpio.gpiochip_open(_gpiochip())
            off_level = 1 if common_anode else 0
            for pin in pins:
                lgpio.gpio_claim_output(self.h, pin, off_level)
            self.lg = lgpio
        except Exception as e:   # lgpio 없음 · 권한 없음 · 핀을 다른 프로그램이 씀
            self.error = f'{type(e).__name__}: {e}'
            if self.h is not None:
                try:
                    lgpio.gpiochip_close(self.h)
                except Exception:
                    pass
                self.h = None

    @property
    def real(self):
        """진짜 GPIO 를 쓰는 중이면 True, 연습 모드면 False"""
        return self.lg is not None

    def set(self, rgb):
        """rgb = (빨강, 초록, 파랑) 각 0.0~1.0. 같은 색이 또 오면 아무것도 안 함"""
        rgb = tuple(min(1.0, max(0.0, float(v))) for v in rgb)
        if rgb == self.last:
            return
        self.last = rgb
        if not self.real:
            return
        for pin, v in zip(self.pins, rgb):
            if self.common_anode:
                v = 1.0 - v
            # 언제나 같은 500Hz PWM, 밝기(duty = 켜져 있는 시간 %)만 바꿈.
            # 0% = 계속 꺼짐, 100% = 계속 켜짐.
            # (주파수 0 으로 PWM 을 멈추는 방법은 Pi 의 lgpio 가 'bad PWM micros' 로 거절함)
            self.lg.tx_pwm(self.h, pin, PWM_HZ, v * 100.0)

    def close(self):
        """끝낼 때 꼭: LED 끄고 핀 돌려주기"""
        if not self.real:
            return
        try:
            self.last = None
            try:
                self.set((0, 0, 0))
            except Exception:
                pass   # 끄다가 실패해도 아래 핀 돌려주기는 꼭 함 (끝날 때 오류가 겹치지 않게)
            for pin in self.pins:
                try:
                    self.lg.gpio_free(self.h, pin)   # 핀을 돌려주면 PWM 도 멈춤
                except Exception:
                    pass
            self.lg.gpiochip_close(self.h)
        finally:
            self.lg = None
            self.h = None
