"""시작 버튼의 중복 신호를 걸러 준다. 실행 중인 주행은 다시 시작하지 않는다."""


class ButtonStart:
    def __init__(self, button_id=1, event_state=1, debounce_sec=0.5):
        self.button_id = button_id
        self.event_state = event_state
        self.debounce_sec = debounce_sec
        self.ready = False
        self.last_press = float('-inf')

    def accept(self, button_id, state, now, running):
        if not self.ready or running:
            return False
        if button_id != self.button_id or state != self.event_state:
            return False
        if now - self.last_press < self.debounce_sec:
            return False
        self.last_press = now
        return True
