#!/bin/bash
# 켜져 있는 로봇 ROS2 컨테이너(ros:humble-export) 안으로 들어가는 스크립트
# 사용법 (파이에서):  ./exec_ros.sh
# 컨테이너가 꺼져 있으면 먼저 ./start_ros.sh 로 켜야 합니다.

IMAGE_NAME="ros:humble-export"
USER_NAME="ubuntu"
HOME_DIR="/home/${USER_NAME}"
SHELL_PATH="/bin/zsh"

# 이 이미지로 실행 중인 컨테이너 하나 찾기
CONTAINER_ID=$(docker ps -q --filter "ancestor=${IMAGE_NAME}" | head -n 1)

if [ -z "${CONTAINER_ID}" ]; then
  echo "${IMAGE_NAME} 컨테이너가 없습니다. 먼저 ./start_ros.sh 를 실행하세요."
  exit 1
fi

docker exec -it -u "${USER_NAME}" -w "${HOME_DIR}" -e HOME="${HOME_DIR}" \
  "${CONTAINER_ID}" "${SHELL_PATH}"
