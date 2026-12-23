#!/usr/bin/env bash
# 팔 Pi에서 arm_node.py를 실행한다. 손으로 실행해도 되고, systemd(부팅 시 자동 실행)도 이걸 부른다.
#   bash run_arm.sh
set -e
cd "$(dirname "$0")"

# ROS2 환경 불러오기
source /opt/ros/humble/setup.bash

# 차와 같은 번호여야 서로 메시지가 보인다 (docs/arm-car-interface.md)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"
# 팔 USB 포트, 카메라 번호
export SOARM_PORT="${SOARM_PORT:-/dev/ttyACM0}"
export ARM_CAMERA="${ARM_CAMERA:-0}"

exec python3 arm_node.py
