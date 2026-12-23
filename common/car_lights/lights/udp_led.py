"""컨테이너 안 → Pi 본체로 빵판 색 넘기기 (UDP, 같은 Pi 안에서만).

왜: 빵판 노드는 ROS2 가 있는 컨테이너 안에서 돌아야 하는데, 컨테이너에는 lgpio 가 없음.
    Pi 본체(컨테이너 밖)에는 lgpio 가 있음 (led_test.py 가 거기서 잘 됨).
    팀이 같이 쓰는 컨테이너에 설치하지 않으려고, 색만 Pi 본체로 넘기고
    Pi 본체의 led_server.py 가 LED 를 켠다.
    컨테이너가 --network=host 라서 127.0.0.1 이 곧 Pi 본체.

보내는 글: 'r g b' (각 0~1 숫자, 예: '1 0.15 0')
"""
import socket

HOST = '127.0.0.1'   # 같은 Pi 안에서만 (밖에서는 못 보냄)
PORT = 47811         # web_ui(5000) 등과 안 겹치는 번호
KEEPALIVE = 0.5      # 색이 안 바뀌어도 0.5초마다 다시 보냄 → 서버가 '노드 살아 있음'을 앎


def encode(rgb):
    return ' '.join(f'{min(1.0, max(0.0, float(v))):.3f}' for v in rgb).encode()


def decode(data):
    """b'1 0.15 0' → (1.0, 0.15, 0.0). 이상한 글이면 None"""
    try:
        parts = [float(x) for x in data.decode().split()]
    except (UnicodeDecodeError, ValueError):
        return None
    if len(parts) != 3:
        return None
    return tuple(min(1.0, max(0.0, v)) for v in parts)


class UdpLed:
    """RgbLed 와 같은 모양 (real, error, set, close). 대신 색을 led_server.py 로 보냄"""

    def __init__(self, host=HOST, port=PORT, clock=None):
        import time
        self.clock = clock or time.monotonic
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.last = None
        self.sent_at = None
        self.error = None

    @property
    def real(self):
        return True

    def set(self, rgb):
        rgb = tuple(min(1.0, max(0.0, float(v))) for v in rgb)
        now = self.clock()
        if rgb == self.last and self.sent_at is not None and now - self.sent_at < KEEPALIVE:
            return
        self.last, self.sent_at = rgb, now
        try:
            self.sock.sendto(encode(rgb), self.addr)
        except OSError as e:
            self.error = str(e)

    def close(self):
        try:
            self.sock.sendto(encode((0, 0, 0)), self.addr)   # 끝낼 때 끄기
        except OSError:
            pass
        self.sock.close()
