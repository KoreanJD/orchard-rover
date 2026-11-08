#!/bin/sh
# python, pytest 를 가상환경에서 부른다. ROS setup 이 넣는 PYTHONPATH 를 지운다.
# 남아 있으면 pytest 가 ROS 의 launch_testing 플러그인을 읽다가 가상환경에 없는 lark 때문에 멈춘다.
unset PYTHONPATH
exec "/opt/orchard-venv/bin/$(basename "$0")" "$@"
