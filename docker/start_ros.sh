#!/bin/bash
#start_ros.sh

# X server 접근 허용
xhost +local:docker

# 컨테이너 실행
docker run -dit --name IntelPi \
  --privileged \
  --restart always \
  --network=host \
  -e DISPLAY=:0 \
  -e ROS_DOMAIN_ID=01 \
  -v /dev:/dev \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v ${HOME}/ros2_ws:/home/ubuntu/ros2_ws \
  -v ${HOME}/docker/shared:/shared \
  ros:humble-export \
  tail -f /dev/null