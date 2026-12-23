#!/bin/bash
# 파이(pi 본체)에서 도는 도우미. 노트북의 .cmd 파일들이 ssh 로 보내서 실행한다:
#   ssh pi@<파이> "bash -s <할일>" < pi_web_ui.sh
# 할일
#   start    web_ui 가 이미 켜져 있으면 그대로 둠. 꺼져 있으면 자동 실행 앱을 끄고 web_ui 를 켬
#   restart  새 web_ui 파일로 다시 켬. 자율주행 · 촬영이 실행 중이면 끊지 않고 그만둠
#   stop     web_ui 끄기
#   build    self_driving 패키지 다시 빌드 (colcon)
# web_ui 는 컨테이너(IntelPi) 안에서 "뒤에서" 돈다 → 창을 닫아도 꺼지지 않음. 여러 명이 눌러도 하나만 뜸
set -u
ACT="${1:-start}"
C=IntelPi
URL=http://localhost:5000/api/status
LOG='~/ros2_ws/web_ui/web_ui_server.log'

say() { echo "[pi] $*"; }
up() { curl -s -m 3 "$URL" >/dev/null 2>&1; }
busy() { curl -s -m 3 "$URL" 2>/dev/null | grep -q '"running": true'; }
in_c() { docker exec -u ubuntu -w /home/ubuntu -e HOME=/home/ubuntu "$C" /bin/zsh -ic "$1"; }

ensure_container() {
    if [ "$(docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null)" != "true" ]; then
        say "컨테이너 $C 가 꺼져 있어서 켭니다"
        docker start "$C" >/dev/null || { say "컨테이너를 켤 수 없음"; exit 1; }
        sleep 3
    fi
}

# 자동 실행 앱(카메라 · 바퀴를 잡고 있는 ros 프로그램) 끄기. ~/.stop_ros.sh 와 같지만 web_ui 는 살려 둠
# (원래 .stop_ros.sh 는 'ros' 가 들어간 것을 다 죽여서 ros2_ws/web_ui/web_ui.py 도 같이 죽었음)
stop_apps() {
    in_c "ps aux | grep ros | grep -v grep | grep -v web_ui.py | awk '{print \$2}' | xargs -r kill -9" 2>/dev/null
}

stop_ui() {
    pkill -9 -f "web_ui/web_ui.py" 2>/dev/null
    for _ in $(seq 10); do up || return 0; sleep 0.5; done
}

start_ui() {
    if [ ! -f ~/ros2_ws/web_ui/web_ui.py ]; then
        say "~/ros2_ws/web_ui/web_ui.py 가 없음 → 먼저 send_web_ui.cmd"
        exit 1
    fi
    docker exec -d -u ubuntu -w /home/ubuntu -e HOME=/home/ubuntu "$C" /bin/zsh -ic \
        "cd ~/ros2_ws && source ./install/setup.zsh && python3 -u ~/ros2_ws/web_ui/web_ui.py > $LOG 2>&1"
    for _ in $(seq 30); do
        if up; then say "web_ui 켜짐 → http://$(hostname -I | awk '{print $1}'):5000"; return 0; fi
        sleep 1
    done
    say "30초가 지나도 안 켜짐. 로그 끝부분:"
    tail -15 ~/ros2_ws/web_ui/web_ui_server.log
    exit 1
}

# [우리 팀] yolo_detect.py 를 바꿨을 때(send_to_robot.cmd): 컨테이너 안에서 파이썬이 실제로 불러오는 파일을 확인.
#   src 의 파일을 바로 쓰면(링크 설치) 빌드 필요 없음, 설치 폴더의 복사본을 쓰면 yolov5_ros2 를 다시 빌드(복사 방식 그대로)
build_yolo() {
    in_c "$(cat <<'EOS'
cd ~/ros2_ws && source ./install/setup.zsh
src=$(readlink -f src/yolov5_ros2/yolov5_ros2/yolo_detect.py)
used=$(python3 -c "import importlib.util as u; print(u.find_spec('yolov5_ros2.yolo_detect').origin)" 2>/dev/null)
used=$(readlink -f "$used" 2>/dev/null)
if [ -n "$used" ] && [ "$used" = "$src" ]; then
    echo "[pi] yolov5_ros2: src 파일을 바로 씀 → 빌드 필요 없음"
else
    echo "[pi] yolov5_ros2 빌드 중... (지금 쓰는 파일: ${used:-못 찾음})"
    colcon build --base-paths src --packages-select yolov5_ros2 2>&1 | tail -5
fi
EOS
)"
}

ensure_container
if [ "$ACT" = start ] && systemctl is-enabled --quiet robot-button-start.service; then
    if ! systemctl is-active --quiet robot-button-start.service; then
        if ! sudo -n systemctl start robot-button-start.service; then
            say '자동 대기 서비스를 켤 권한 확인이 필요합니다. PC의 setup_button_start.cmd를 실행하세요.'
            exit 1
        fi
    fi
    say '보드 버튼 상시 대기 사용 → 웹 화면만 엽니다'
    exit 0
fi
# 자동 대기 서비스는 systemd가 종료를 관리한다. 기존 강제 종료 도우미와 섞지 않는다.
if systemctl is-active --quiet robot-button-start.service; then
    case "$ACT" in
        start)
            say '버튼 자동 대기 서비스 사용 중 → 웹 화면만 엽니다'
            exit 0
            ;;
        restart|stop|build)
            say '버튼 상시 대기 서비스 사용 중입니다. 갱신은 PC의 setup_button_start.cmd로 처리하세요.'
            exit 1
            ;;
    esac
fi
case "$ACT" in
    start)
        if up; then
            say "web_ui 는 이미 켜져 있음 (그대로 씀)"
        else
            stop_apps
            start_ui
        fi
        ;;
    restart)
        if busy; then
            say "자율주행 · 촬영이 실행 중이라 다시 켜지 않음 (파일은 바뀌었음). 끝난 뒤 start_web_ui.cmd 를 한 번 더"
            exit 0
        fi
        stop_ui
        start_ui
        ;;
    stop)
        if busy; then say "실행 중인 자율주행 · 촬영도 같이 꺼집니다"; fi
        stop_ui
        stop_apps
        say "web_ui 꺼짐"
        ;;
    build)
        say "self_driving 빌드 중..."
        in_c "cd ~/ros2_ws && colcon build --base-paths src --symlink-install --packages-select self_driving 2>&1 | tail -5"
        build_yolo
        ;;
    *)
        say "모르는 할일: $ACT (start · restart · stop · build)"
        exit 1
        ;;
esac
