#!/usr/bin/env bash
# WSL Ubuntu 24.04 측 도구 설치 (WBS 3절). 다시 실행해도 안전하다.
#   wsl -d Ubuntu-24.04 -- bash /mnt/d/orchard-rover/scripts/setup_wsl.sh
# ROS 2 Jazzy 저장소는 이미 등록되어 있다고 가정한다.
set -euo pipefail

ZEPHYR_VERSION="v4.5.0"
ZEPHYR_HOME="$HOME/zephyrproject"
SDK_TOOLCHAIN="arm-zephyr-eabi"

ROS_PACKAGES=(
    ros-jazzy-moveit
    ros-jazzy-moveit-servo
    ros-jazzy-ros2-control
    ros-jazzy-ros2-controllers
    ros-jazzy-gz-ros2-control
    ros-jazzy-canopen-ros2-control
    ros-jazzy-foxglove-bridge
)
ELEC_PACKAGES=(ngspice can-utils)
ZEPHYR_DEPS=(
    git cmake ninja-build gperf ccache dfu-util device-tree-compiler wget
    python3-dev python3-venv python3-pip python3-setuptools python3-wheel
    xz-utils file make gcc g++ libmagic1
)

echo "== apt =="
sudo apt-get update -y
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
    "${ROS_PACKAGES[@]}" "${ELEC_PACKAGES[@]}" "${ZEPHYR_DEPS[@]}"

echo "== Zephyr ${ZEPHYR_VERSION} =="
if [ ! -x "$ZEPHYR_HOME/.venv/bin/west" ]; then
    mkdir -p "$ZEPHYR_HOME"
    python3 -m venv "$ZEPHYR_HOME/.venv"
    "$ZEPHYR_HOME/.venv/bin/pip" install --quiet west
fi
# shellcheck disable=SC1091
source "$ZEPHYR_HOME/.venv/bin/activate"

cd "$ZEPHYR_HOME"
if [ ! -d .west ]; then
    west init --mr "$ZEPHYR_VERSION" .
fi
west update --narrow -o=--depth=1
# west 확장 명령이 이 패키지들을 import하므로 zephyr-export보다 먼저 설치한다.
pip install --quiet -r zephyr/scripts/requirements.txt
west zephyr-export
west sdk install --toolchains "$SDK_TOOLCHAIN"

echo "== done =="
