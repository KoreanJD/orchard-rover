#!/usr/bin/env bash
# 이미지 안의 도구가 실제로 동작하는지 확인한다. 하나라도 실패하면 0 이 아닌 값으로 끝난다.
set -euo pipefail

echo "== ROS 패키지 =="
echo "ROS_DISTRO=${ROS_DISTRO}"
for pkg in nav2_bringup robot_localization ros_gz_sim rosbag2 moveit moveit_servo controller_manager \
           ros2_controllers gz_ros2_control canopen_ros2_control foxglove_bridge; do
    ros2 pkg prefix "$pkg" > /dev/null
    echo "ok $pkg"
done

echo "== rclpy =="
python3 -c "import rclpy; rclpy.init(); rclpy.shutdown(); print('ok rclpy')"

echo "== Gazebo =="
gz sim --version | head -1

echo "== 전장 도구 =="
ngspice --version | grep -m1 ngspice
command -v candump

echo "== Python CAD 환경 =="
python -c "import cadquery, ezdxf, cantools, wireviz, openpyxl; print('ok cadquery', cadquery.__version__)"

echo "== 상태 머신 시험 =="
python -m pytest tests/test_state_machine.py -q -p no:cacheprovider

echo "== 확인 끝 =="
