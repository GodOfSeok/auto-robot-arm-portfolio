"""팔 카메라 화면만 차 web_ui(조종판) 의 🦾 로봇팔 칸으로 보내기 — 미션(run.py) 을 켜지 않아도.

팔은 움직이지 않고 차에 신호(stop · go)도 보내지 않는다. 보여 주기만 한다.
카메라 각도 맞추기, 차가 화면 어디쯤 오는지 같이 보기, YOLO 가 차를 잘 찾는지 팀원이 조종판에서 보기 용.

  🦾 팔 Pi 에서 (run.py 를 켜는 그 폴더 · 컨테이너, ROS_DOMAIN_ID=1):
    python3 scripts/arm_view.py              팔을 기본 자세(wait, 미션과 같은 시점)로 옮긴 뒤 카메라 화면 보내기
    python3 scripts/arm_view.py --yolo       + YOLO 로 찾은 차 · 바구니 · 공에 네모 (data/models/best.onnx 필요)
    python3 scripts/arm_view.py --no-arm     팔은 건드리지 않고 지금 자세 그대로 (팔 전원이 없을 때 등)
    python3 scripts/arm_view.py --show       팔 Pi 화면에도 창 띄우기 (모니터 · VNC 가 있을 때)
  끝: Ctrl+C  (팔을 옮겼으면 3초 뒤 토크가 풀려 팔이 처짐 → 손으로 받치기)

화면은 이 파일이 직접 ROS2 로 보낸다 (mission/car_link.py 의 버전과 상관없이 — 팔 Pi 에 옛 car_link.py 가 있어도 됨).
토픽 · 장수 · 크기는 config/car_link.json 의 view (없으면 /arm/view/compressed · 5장/초 · 폭 480).

⚠ run.py 와 같이 켜지 않기 — 카메라는 한 프로그램만 쓸 수 있다 (run.py 도 같은 칸으로 화면을 보낸다).
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "mission"))
from common import say  # noqa: E402

CONFIG_FILE = ROOT / "config" / "car_link.json"
VIEW_DEFAULTS = {"image_topic": "/arm/view/compressed", "fps": 5, "width": 480}


def load_view(path=CONFIG_FILE) -> tuple[dict, str]:
    """(view 설정, 약속한 ROS_DOMAIN_ID). 파일이 없거나 view 가 없으면 기본값"""
    try:
        cfg = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        cfg = {}
    return {**VIEW_DEFAULTS, **(cfg.get("view") or {})}, str(cfg.get("domain_id", 1))


def stamp(img, text: str) -> None:
    """화면 위에 '보기 전용' 과 시각 (조종판에서 실시간인지 알아보게)"""
    import cv2
    cv2.rectangle(img, (0, 0), (img.shape[1], 36), (0, 0, 0), -1)
    cv2.putText(img, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)


def label(found) -> str:
    """찾은 것 요약 (영어: OpenCV 글자는 한글이 깨짐)"""
    return "  ".join(f"{d.name} {d.conf:.2f}" for d in found) or "nothing"


def to_jpeg(frame, width: int) -> bytes | None:
    """폭 width 로 줄여(더 작으면 그대로) jpeg 로. 와이파이를 덜 쓰게 품질 60"""
    import cv2
    h, w = frame.shape[:2]
    small = cv2.resize(frame, (width, int(h * width / w))) if w > width else frame
    ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 60])
    return buf.tobytes() if ok else None


def go_home(bot, speed: int = 200) -> bool:
    """기본 자세(wait)로. run.py 와 같은 go_wait(처진 팔이면 안전한 'up' 을 거침)를 쓰고,
    팔 Pi 의 common.py 가 옛 버전이라 go_wait 가 없으면 직접 (up →) wait. wait 가 없으면 False"""
    try:
        from common import go_wait
    except ImportError:
        go_wait = None
    poses = bot.poses()
    if "wait" not in poses:
        return False
    if go_wait is not None:
        go_wait(bot, speed)
        return True
    if "up" in poses:
        bot.go_pose("up", speed)
    bot.go_pose("wait", speed)
    return True


class ViewSender:
    """팔 카메라 화면을 ROS2 CompressedImage 로 보낸다 (차 조종판 🦾 칸이 받음)"""

    def __init__(self, view: dict, node_name: str = "arm_view"):
        import rclpy
        from sensor_msgs.msg import CompressedImage
        self.rclpy, self.Msg, self.view = rclpy, CompressedImage, view
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(node_name)
        self.pub = self.node.create_publisher(CompressedImage, view["image_topic"], 1)

    def send(self, frame) -> bool:
        data = to_jpeg(frame, int(self.view["width"]))
        if data is None:
            return False
        msg = self.Msg()
        msg.format = "jpeg"
        msg.data = data
        self.pub.publish(msg)
        return True

    def close(self) -> None:
        try:
            self.node.destroy_node()
            if self.rclpy.ok():
                self.rclpy.shutdown()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser(description="팔 카메라 화면만 차 조종판으로 보내기 (보여 주기만)")
    ap.add_argument("--yolo", action="store_true", help="YOLO 로 찾은 것에 네모 그리기")
    ap.add_argument("--no-arm", action="store_true", help="팔을 기본 자세로 옮기지 않고 지금 자세 그대로")
    ap.add_argument("--port", help="팔 포트. 빼면 SOARM_PORT · 꽂힌 보드")
    ap.add_argument("--show", action="store_true", help="팔 Pi 화면에도 창 띄우기")
    ap.add_argument("--fps", type=float, help="보낼 장수/초 (기본: config/car_link.json 의 view.fps 또는 5)")
    args = ap.parse_args()

    import cv2

    view, want_domain = load_view()
    if args.fps:
        view["fps"] = args.fps
    fps = float(view["fps"])
    have = os.environ.get("ROS_DOMAIN_ID", "0")
    if have.lstrip("0") != want_domain.lstrip("0"):
        say(f"⚠ ROS_DOMAIN_ID={have} 인데 차는 {want_domain} → 조종판에 안 보일 수 있음.  export ROS_DOMAIN_ID={want_domain}")

    try:
        sender = ViewSender(view)
    except ImportError:
        sys.exit("ROS2 가 없어서 조종판으로 보낼 수 없습니다 (run.py 를 켜는 컨테이너 안에서, source /opt/ros/humble/setup.bash)")

    det = None
    if args.yolo:
        from detector import MODEL_FILE, Detector, draw
        if not MODEL_FILE.exists():
            sys.exit(f"모델이 없습니다: {MODEL_FILE}  (PC 에서 scp 로 넣거나 --yolo 없이)")
        try:
            det = Detector(MODEL_FILE)
        except ImportError:
            sys.exit("onnxruntime 이 없습니다:  pip3 install --break-system-packages onnxruntime  (또는 --yolo 없이)")

    from basket import open_camera
    try:
        cap = open_camera()
    except RuntimeError as e:
        sys.exit(str(e))

    bot = None
    try:
        if not args.no_arm:
            from soarm import Robot
            bot = Robot(args.port)
            bot.torque(True)
            say("기본 자세(wait)로 갑니다")
            if not go_home(bot):
                say("⚠ wait 자세가 없습니다 (mission/teach.py 로 티칭). 지금 자세 그대로 보냅니다")
        say(f"조종판 🦾 칸으로 보내는 중: {view['image_topic']} {fps:g}장/초{' · YOLO' if det else ''}. 끝: Ctrl+C")
        sent, t0, next_t = 0, time.time(), 0.0
        while True:
            ok, frame = cap.read()
            now = time.time()
            if not ok or now < next_t:                # 아직 보낼 때가 아니면 잠깐 쉬기 (CPU · 와이파이 절약)
                time.sleep(0.01)
                continue
            next_t = now + 1.0 / fps
            text = "ARM VIEW (view only)  " + time.strftime("%H:%M:%S")
            if det is not None:
                found = det(frame)
                draw(frame, found)
                text += "   " + label(found)
            stamp(frame, text)
            if sender.send(frame):
                sent += 1
            if args.show:
                cv2.imshow("arm_view", frame)
                if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                    break
            if now - t0 >= 10:                        # 10초마다 살아 있다고 한 줄
                say(f"보내는 중… {sent / (now - t0):.1f}장/초")
                sent, t0 = 0, now
    except KeyboardInterrupt:
        say("끝 (Ctrl+C)")
    finally:
        cap.release()
        if args.show:
            cv2.destroyAllWindows()
        sender.close()
        if bot is not None:
            from soarm.safety import release
            release(bot)
            bot.close()


if __name__ == "__main__":
    main()
