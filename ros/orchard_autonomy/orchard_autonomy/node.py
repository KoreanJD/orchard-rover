"""ROS 2 노드 `autonomy_executive` (2026-11-24): mission.Executive 를 10 Hz 로 돌리는 얇은 껍데기.

판단은 모두 ROS 없는 모듈 (rows, control, guard, planner, mission) 에 있고 tests/test_autonomy.py 가 ROS 없이 시험한다.
이 파일은 메시지를 옮기기만 한다.

구독
- cloud_topic (sensor_msgs/PointCloud2, 기본 /livox/lidar): Mid-360. lidar_x·lidar_z 로 base_link 로 옮기고
  (기울기 없음 가정, 장착 뒤 TF 로 바꿈), 줄기 띠·장애물 띠로 잘라 평면 점으로
- odom_topic (nav_msgs/Odometry, 기본 /odometry/filtered): 주기 사이 dx, dyaw. 미끄럼 조향이라 방향은 휠이 아니라
  IMU 자이로여야 한다 → robot_localization ekf (휠 vx + IMU 각속도) 출력을 쓴다 (autonomy-plan 4절)
- fix_topic (sensor_msgs/NavSatFix, 기본 /fix): datum 둘레 지역 좌표 (등거리 근사, 구획 1 km 안)
- weeder_state_topic (std_msgs/Float64MultiArray [mode, slide_pos_mm, head_rpm]): GPIO orchard_weeder 상태.
  지금 이 토픽을 내는 GPIO 브로드캐스터는 없다 (teleop_bridge·command_gate 와 같이 남은 일, autonomy-plan 8절)
- ~/enable, ~/resume, ~/swap_done (std_msgs/Bool): 조작기 (2a: 누름 유지 데드맨, 재개, 팩 교체 끝)
발행
- cmd_topic (geometry_msgs/TwistStamped, 기본 /autonomy/cmd_vel): command_gate 가 받아 base_controller 로
- ~/request (std_msgs/UInt8): MCU 요청 번호 (3 DRIVE, 10 WEED)
- ~/weeder_cmd (std_msgs/Float64MultiArray [slide_target_mm, head_rpm])
- ~/status (std_msgs/String, JSON): 상태, 이유, 걸음, 감독 래치
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float64MultiArray, String, UInt8

from .mission import Executive, Sensors
from .params import DEFAULT
from .planner import plan_from_dict

R_EARTH = 6378137.0


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def slice_cloud(xyz: np.ndarray, lidar_x: float, lidar_z: float, z_band, keep_z: bool = False) -> np.ndarray:
    """라이다 좌표 점 (N, 3) → base_link 점 (높이 띠 안만). keep_z 면 (N, 3) (줄기 기둥 판정용), 아니면 (N, 2)."""
    if xyz.size == 0:
        return np.zeros((0, 3 if keep_z else 2))
    z = xyz[:, 2] + lidar_z
    m = (z >= z_band[0]) & (z <= z_band[1]) & np.isfinite(xyz).all(axis=1)
    out = np.c_[xyz[m, 0] + lidar_x, xyz[m, 1]]
    return np.c_[out, z[m]] if keep_z else out


class AutonomyNode(Node):
    def __init__(self) -> None:
        super().__init__("autonomy_executive")
        cfg = DEFAULT
        p = self.declare_parameter
        plan_file = p("plan_file", "").value
        self.datum = (p("datum_lat", 0.0).value, p("datum_lon", 0.0).value)
        self.lidar_x = p("lidar_x", cfg.robot.lidar_x).value
        self.lidar_z = p("lidar_z", cfg.robot.lidar_z).value
        self.rate = p("rate_hz", 10.0).value
        if not plan_file:
            raise RuntimeError("plan_file 파라미터 (planner 의 weekN.json) 가 필요하다")
        plan = plan_from_dict(json.loads(Path(plan_file).read_text(encoding="utf-8")))
        s0 = plan.steps[0]
        yaw0 = math.atan2(s0.end[1] - s0.start[1], s0.end[0] - s0.start[0])
        self.ex = Executive(plan.steps, (s0.start[0], s0.start[1], yaw0), cfg)
        self.cfg = cfg
        self.trunk: Optional[np.ndarray] = None
        self.obst: Optional[np.ndarray] = None
        self.cloud_t = -1.0
        self.odom_last = None
        self.odom_acc = [0.0, 0.0]
        self.gnss = None
        self.gnss_err = None
        self.weeder = (1.0, cfg.robot.slide_min * 1000.0, 0.0)
        self.flags = {"enable": False, "resume": False, "swap_done": False}
        self.create_subscription(PointCloud2, p("cloud_topic", "/livox/lidar").value, self.on_cloud, 5)
        self.create_subscription(Odometry, p("odom_topic", "/odometry/filtered").value, self.on_odom, 20)
        self.create_subscription(NavSatFix, p("fix_topic", "/fix").value, self.on_fix, 5)
        self.create_subscription(Float64MultiArray, p("weeder_state_topic", "/orchard_weeder/state").value,
                                 self.on_weeder, 10)
        for k in self.flags:
            self.create_subscription(Bool, f"~/{k}", lambda m, k=k: self.flags.__setitem__(k, bool(m.data)), 10)
        self.pub_cmd = self.create_publisher(TwistStamped, p("cmd_topic", "/autonomy/cmd_vel").value, 10)
        self.pub_req = self.create_publisher(UInt8, "~/request", 10)
        self.pub_weed = self.create_publisher(Float64MultiArray, "~/weeder_cmd", 10)
        self.pub_status = self.create_publisher(String, "~/status", 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(f"계획 {plan_file}: 걸음 {len(plan.steps)}, {plan.time_h:.2f} h")

    # ---- 받기 ----
    def on_cloud(self, msg: PointCloud2) -> None:
        xyz = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True).astype(float)
        self.trunk = slice_cloud(xyz, self.lidar_x, self.lidar_z, self.cfg.rows.slice_z, keep_z=True)
        self.obst = slice_cloud(xyz, self.lidar_x, self.lidar_z, self.cfg.guard.obstacle_z)
        self.cloud_t = self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg: Odometry) -> None:
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        yaw = yaw_of(msg.pose.pose.orientation)
        if self.odom_last is not None:
            x0, y0, yaw0 = self.odom_last
            dx, dy = x - x0, y - y0
            self.odom_acc[0] += dx * math.cos(yaw0) + dy * math.sin(yaw0)
            self.odom_acc[1] += (yaw - yaw0 + math.pi) % (2 * math.pi) - math.pi
        self.odom_last = (x, y, yaw)

    def on_fix(self, msg: NavSatFix) -> None:
        if msg.status.status < 0:
            self.gnss, self.gnss_err = None, None
            return
        lat0, lon0 = self.datum
        e = math.radians(msg.longitude - lon0) * R_EARTH * math.cos(math.radians(lat0))
        n = math.radians(msg.latitude - lat0) * R_EARTH
        self.gnss = (e, n)
        cov = msg.position_covariance
        self.gnss_err = math.sqrt(max(cov[0], cov[4], 0.0)) if msg.position_covariance_type > 0 else None

    def on_weeder(self, msg: Float64MultiArray) -> None:
        if len(msg.data) >= 3:
            self.weeder = tuple(msg.data[:3])

    # ---- 주기 ----
    def tick(self) -> None:
        dt = 1.0 / self.rate
        now = self.get_clock().now().nanoseconds * 1e-9
        fresh = self.cloud_t > 0 and now - self.cloud_t < 0.3
        mode, slide_mm, head = self.weeder
        sn = Sensors(dt, self.odom_acc[0], self.odom_acc[1], self.trunk if fresh else None,
                     self.obst if fresh else None, self.gnss, self.gnss_err, enable=self.flags["enable"],
                     resume=self.flags["resume"], swap_done=self.flags["swap_done"], mcu_mode=int(mode),
                     slide_pos=slide_mm / 1000.0, head_rpm=head)
        self.odom_acc = [0.0, 0.0]
        self.gnss = None
        self.flags["resume"] = self.flags["swap_done"] = False      # 누름은 한 번만
        c = self.ex.tick(sn)
        tw = TwistStamped()
        tw.header.stamp = self.get_clock().now().to_msg()
        tw.header.frame_id = "base_link"
        tw.twist.linear.x = float(c.v)
        tw.twist.angular.z = float(c.w)
        self.pub_cmd.publish(tw)
        self.pub_req.publish(UInt8(data=int(c.request)))
        self.pub_weed.publish(Float64MultiArray(data=[c.slide_m * 1000.0, float(c.head_rpm)]))
        self.pub_status.publish(String(data=json.dumps({"state": c.state, "reason": c.reason, "step": c.step,
                                                         "latched": self.ex.sup.latched, "stops": self.ex.sup.stops},
                                                        ensure_ascii=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AutonomyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
