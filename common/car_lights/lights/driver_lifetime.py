"""주행이 끝나면 불빛 노드도 끝내기. ROS 없이 시간 흐름을 시험한다."""
import time


class DriverLifetime:
    def __init__(self, enabled=False, clock=time.monotonic, startup_timeout=45.0, lost_timeout=3.0):
        self.enabled = enabled
        self.clock = clock
        self.started = clock()
        self.startup_timeout = startup_timeout
        self.lost_timeout = lost_timeout
        self.seen = False
        self.last_seen = None

    def should_exit(self, running):
        now = self.clock()
        if running:
            self.seen = True
            self.last_seen = now
            return False
        if not self.enabled:
            return False
        if self.seen:
            return now - self.last_seen >= self.lost_timeout
        return now - self.started >= self.startup_timeout
