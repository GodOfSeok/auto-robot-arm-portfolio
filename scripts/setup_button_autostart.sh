#!/bin/bash
# 파이 본체(pi)에서 실행. 로봇으로 전송만 해서는 설치되지 않는다.
set -euo pipefail
ACTION="${1:-install}"
HERE="$(cd "$(dirname "$0")" && pwd)"
STATE="$HOME/.local/state/robot-button-start"
SERVICE=robot-button-start.service
LIGHT_SERVICE=car-lights-led-server.service

if [ "$ACTION" = uninstall ]; then
    sudo systemctl disable --now "$SERVICE"
    if systemctl cat "$LIGHT_SERVICE" >/dev/null 2>&1; then
        sudo systemctl disable --now "$LIGHT_SERVICE" || true
    fi
    # 기존 앱은 자동으로 재시작하지 않는다. 다음 부팅 설정만 복원한다.
    if [ -f "$STATE/instructor-enabled" ] && grep -qx enabled "$STATE/instructor-enabled"; then
        sudo systemctl enable start_node.service
    fi
    echo '자동 실행을 해제했습니다. 기존 앱은 다음 부팅부터 복원됩니다.'
    exit 0
fi
if [ "$ACTION" != install ]; then
    echo '사용법: bash setup_button_autostart.sh install|uninstall' >&2
    exit 1
fi
if [ "$(id -un)" != pi ]; then
    echo '파이 본체의 pi 계정으로 실행하세요. 컨테이너 안에서 실행하지 마세요.' >&2
    exit 1
fi
if curl -fsS --max-time 2 http://127.0.0.1:5000/api/status >/dev/null 2>&1; then
    echo '기존 웹 UI가 실행 중입니다. stop_web_ui.cmd로 먼저 정지한 뒤 다시 설치하세요.' >&2
    exit 1
fi
UNIT="$HERE/robot-button-start.service"
if [ ! -f "$UNIT" ]; then
    UNIT="$HERE/../config/systemd/robot-button-start.service"
fi
test -f "$UNIT"
test -f "$HOME/ros2_ws/web_ui/web_ui.py"
# 새 옵션이 없는 웹 UI로 설치하면 기존 실행 방식과 혼동되므로 먼저 확인한다.
grep -q 'class BoardStandby' "$HOME/ros2_ws/web_ui/web_ui.py"
grep -q start_controller "$HOME/ros2_ws/web_ui/capture_all.launch.py"
docker inspect IntelPi >/dev/null
docker start IntelPi >/dev/null
docker exec -u ubuntu -e HOME=/home/ubuntu IntelPi /bin/zsh -ic \
    'cd /home/ubuntu/ros2_ws && source install/setup.zsh && colcon build --base-paths src --symlink-install --packages-select self_driving'
docker exec -u ubuntu -e HOME=/home/ubuntu IntelPi /bin/zsh -ic \
    'source /home/ubuntu/ros2_ws/install/setup.zsh && test -f "$(ros2 pkg prefix self_driving)/share/self_driving/launch/board_button_controller.launch.py" && test -f "$(ros2 pkg prefix self_driving)/share/self_driving/launch/board_pressed_driving.launch.py"'
mkdir -p "$STATE"
if [ ! -f "$STATE/instructor-enabled" ]; then
    systemctl is-enabled start_node.service > "$STATE/instructor-enabled" 2>/dev/null || true
fi
sudo -v
# 강사님 앱과 카메라·바퀴를 동시에 차지하지 않게 한다.
if systemctl cat start_node.service >/dev/null 2>&1; then
    sudo systemctl disable --now start_node.service
fi
sudo install -m 644 "$UNIT" "/etc/systemd/system/$SERVICE"
sudo systemctl daemon-reload
sudo systemctl enable --now "$SERVICE"
# 빵판 서버는 별도 서비스로 관리한다. 실패해도 버튼 출발은 유지한다.
LIGHT_UNIT="$HERE/$LIGHT_SERVICE"
if [ ! -f "$LIGHT_UNIT" ]; then
    LIGHT_UNIT="$HERE/../config/systemd/$LIGHT_SERVICE"
fi
if [ -f "$LIGHT_UNIT" ] && [ -f "$HOME/ros2_ws/car_lights/lights/led_server.py" ]; then
    if sudo install -m 644 "$LIGHT_UNIT" "/etc/systemd/system/$LIGHT_SERVICE" &&
        sudo systemctl daemon-reload &&
        sudo systemctl enable "$LIGHT_SERVICE" &&
        sudo systemctl restart "$LIGHT_SERVICE"; then
        # 시작 직후뿐 아니라 조금 기다린 뒤에도 실행 중인지 확인한다.
        sleep 2
        if sudo systemctl is-active --quiet "$LIGHT_SERVICE"; then
            echo '빵판 LED 서버 실행 확인 완료'
        else
            echo '경고: 빵판 LED 서버가 유지되지 않음. journalctl로 GPIO/포트 확인 필요' >&2
        fi
    else
        echo '경고: 빵판 LED 서버 설치 실패. 버튼 출발은 그대로 사용 가능' >&2
    fi
else
    echo '경고: 빵판 LED 파일 또는 서비스 파일 없음. 버튼 출발만 준비됨' >&2
fi
echo '설치 완료: 보드 버튼 수신기는 지금부터 상시 대기하며 다음 부팅에도 자동으로 켜집니다.'
echo 'Button1을 누르면 카메라·인식·출발 신호 확인을 시작합니다. 웹 정지 뒤에도 버튼을 다시 누를 수 있습니다.'
sudo systemctl --no-pager status "$SERVICE"
