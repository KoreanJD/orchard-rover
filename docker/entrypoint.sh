#!/usr/bin/env bash
# 컨테이너의 모든 명령에 ROS 환경을 적용한다.
set -e
# ROS setup 스크립트는 정의되지 않은 변수를 참조하므로 set -u 를 쓰지 않는다.
source /opt/ros/jazzy/setup.bash
exec "$@"
