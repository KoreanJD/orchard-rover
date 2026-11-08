"""ros2_control 기동 (G4): robot_state_publisher + controller_manager (100 Hz) + 컨트롤러 3 개.

    ros2 launch orchard_bringup control.launch.py                      # 모의 MCU 게이트웨이 (하드웨어 없음)
    ros2 launch orchard_bringup control.launch.py sbc_bus:=can0        # MCU FDCAN3 에 붙은 SocketCAN
    ros2 launch orchard_bringup control.launch.py mock_fault:=J4:15.0  # 15 s 뒤 J4 침묵 (오류 전달 시연)
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from orchard_bringup.description import build, load_config


def _setup(context):
    share = Path(get_package_share_directory("orchard_bringup"))
    arm_urdf = LaunchConfiguration("arm_urdf").perform(context)
    if not arm_urdf:
        arm_urdf = str(Path(get_package_share_directory("orchard_rover_description")) / "urdf" / "orchard_rover.urdf")
    cfg_path = LaunchConfiguration("hardware_config").perform(context) or str(share / "config" / "hardware.toml")
    overrides = {k: LaunchConfiguration(k).perform(context) for k in ("sbc_bus", "mock_fault")}
    description = build(Path(arm_urdf).read_text(encoding="utf-8"), load_config(Path(cfg_path)),
                        hardware_overrides=overrides)
    controllers = str(share / "config" / "controllers.yaml")
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": description}]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[controllers], remappings=[("~/robot_description", "/robot_description")]),
    ]
    for name in ("joint_state_broadcaster", "arm_controller", "base_controller"):
        nodes.append(Node(package="controller_manager", executable="spawner", output="screen",
                          arguments=[name, "--controller-manager", "/controller_manager",
                                     "--controller-manager-timeout", "30"]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("arm_urdf", default_value="", description="urdf_export.py 가 만든 팔 URDF"),
        DeclareLaunchArgument("hardware_config", default_value="", description="hardware.toml"),
        DeclareLaunchArgument("sbc_bus", default_value="", description="mock 또는 SocketCAN 이름 (빈 값 = toml)"),
        DeclareLaunchArgument("mock_fault", default_value="", description="모의 고장 주입, 예: J4:15.0"),
        OpaqueFunction(function=_setup),
    ])
