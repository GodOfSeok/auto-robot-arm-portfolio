"""soarm.vision 시험 — 합성 이미지 (카메라 없이)"""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from soarm.vision import biggest, find_objects  # noqa: E402


def scene():
    """회색 바닥에 빨강 공(원) · 파랑 포스트잇(사각형) · 빨강 작은 점(잡음)"""
    img = np.full((480, 640, 3), (120, 120, 120), np.uint8)
    cv2.circle(img, (200, 240), 30, (30, 30, 200), -1)                # 빨강 공, 중심 (200, 240)
    cv2.circle(img, (192, 232), 5, (230, 230, 255), -1)               # 공의 반사광 (작은 구멍)
    cv2.rectangle(img, (420, 180), (500, 260), (200, 80, 20), -1)     # 파랑 사각형, 중심 (460, 220)
    img[50:53, 50:53] = (30, 30, 200)                                 # 3x3 빨강 점
    return img


def test_finds_ball_and_square_with_centers():
    blobs = find_objects(scene())
    assert [b.color for b in blobs] == ["blue", "red"]                # 큰 것부터 (사각형 6400 > 원 2800)
    red = biggest(blobs, "red")
    assert abs(red.cx - 200) < 1.5 and abs(red.cy - 240) < 1.5
    assert abs(red.radius - 30) < 2
    blue = biggest(blobs, "blue")
    assert abs(blue.cx - 460) < 1.5 and abs(blue.cy - 220) < 1.5


def test_circularity_tells_ball_from_square():
    blobs = find_objects(scene())
    assert biggest(blobs, "red").circularity > 0.85                  # 원 ≈ 1 (반사광 구멍은 닫기로 메움)
    assert biggest(blobs, "blue").circularity < 0.85                 # 사각형 ≈ 0.79


def test_small_noise_is_ignored():
    blobs = find_objects(scene())
    assert all(b.area > 150 for b in blobs)
    assert len([b for b in blobs if b.color == "red"]) == 1


def test_roi_returns_full_frame_coordinates():
    blobs = find_objects(scene(), roi=(100, 150, 200, 200))           # 빨강 공만 들어오는 영역
    assert [b.color for b in blobs] == ["red"]
    assert abs(blobs[0].cx - 200) < 1.5 and abs(blobs[0].cy - 240) < 1.5


def test_empty_scene():
    img = np.full((480, 640, 3), (120, 120, 120), np.uint8)
    assert find_objects(img) == []
    assert biggest([], "red") is None


class _SlowCam:
    """찍을 때마다 번호가 1씩 커지는 가짜 카메라 (화면 = 번호로 채운 사진)"""
    def __init__(self):
        self.n = 0
        self.released = False

    def read(self):
        import time
        time.sleep(0.005)
        self.n += 1
        return True, np.full((4, 4, 3), self.n % 256, np.uint8)

    def get(self, prop):
        return 640

    def release(self):
        self.released = True


def test_latest_frame_gives_newest_not_stale():
    import time

    from soarm.vision import LatestFrame
    cam = _SlowCam()
    lf = LatestFrame(cam)
    ok, a = lf.read()
    time.sleep(0.1)                                             # 그 사이 카메라는 여러 장 더 찍음
    ok, b = lf.read()
    assert ok and int(b[0, 0, 0]) - int(a[0, 0, 0]) >= 5        # 쌓인 옛 화면이 아니라 지금 화면
    ok, c = lf.read()
    assert int(c[0, 0, 0]) != int(b[0, 0, 0])                    # 같은 화면을 두 번 주지 않음
    assert lf.get(3) == 640
    lf.release()
    assert cam.released


def test_usb_cameras_picks_video_index0_only(tmp_path):
    """USB 를 다시 꽂아 번호가 바뀌어도 by-id 이름으로 카메라 화면 장치를 찾는다"""
    from soarm.vision import usb_cameras
    for name in ("usb-icSpring_icspring_camera-video-index0", "usb-icSpring_icspring_camera-video-index1"):
        (tmp_path / name).write_text("")
    assert usb_cameras(tmp_path) == [str(tmp_path / "usb-icSpring_icspring_camera-video-index0")]
    assert usb_cameras(tmp_path / "none") == []
