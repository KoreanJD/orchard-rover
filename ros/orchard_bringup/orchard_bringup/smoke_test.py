"""모의 버스 통합 시험 (G4): control.launch.py 를 띄운 뒤 실행한다. 결과를 표로 찍고 실패가 있으면 종료 코드 1.

    ros2 launch orchard_bringup control.launch.py mock_fault:=J4:45.0 &
    ros2 run orchard_bringup smoke_test

확인 항목
  1. /joint_states 100 Hz 유지 (10 s 측정: 평균 주파수, 최대 간격)
  2. 시작 자세 = 운반 자세 T3 (모의 MCU 관절 위치 → 관절각, 부호 경로)
  3. arm_controller 궤적 (T3 → T5) 추종, 끝 오차 0.5° 이내
  4. 금지 구역 KF 로 가는 궤적: 하드웨어가 지령을 거부하고 실제 자세는 구역 밖 (keep_out_count 증가)
  5. base_controller: 전진 0.5 m/s → 6 휠 모두 +4 rad/s, 제자리 회전 → 왼쪽 −, 오른쪽 +, cmd_vel 끊김 → 정지
  6. 고장 전달: 모의 J4 침묵 → TIMEOUT → read() ERROR → 하드웨어·컨트롤러 비활성 (mock_fault 를 줬을 때)
"""

from __future__ import annotations

import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from geometry_msgs.msg import TwistStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ["J1", "J2", "J3", "J4", "J5", "J6"]
WHEELS_L = ["wheel_FL", "wheel_ML", "wheel_RL"]
WHEELS_R = ["wheel_FR", "wheel_MR", "wheel_RR"]
T3 = [180, 60, -120, 0, 60, 0]
T5 = [90, 80, -120, 0, 40, 0]
KF_GOAL = [0, 0, -100, 0, 0, 0]
D = math.pi / 180


def keep_out(q_deg):
    """motion_check.keep_out / orchard_hw keep_out.hpp 와 같은 식 (WSL 에는 cadquery 가 없어 옮겨 둠)."""
    j2, j23 = q_deg[1] * D, (q_deg[1] + q_deg[2]) * D
    j4, j5 = q_deg[3] * D, q_deg[4] * D
    z3 = 500 * math.sin(j2)
    z5 = z3 + 422 * math.sin(j23)
    dz = math.cos(j5) * math.sin(j23) + math.sin(j5) * math.cos(j4) * math.cos(j23)
    tip = z5 + 128 * dz - 31.5 * math.sqrt(max(0.0, 1 - dz * dz))
    out = []
    if abs(q_deg[0]) <= 90 and q_deg[1] + q_deg[2] <= -90:
        out.append("KF")
    if abs(q_deg[0]) > 90 and min(z3, z5, tip) < -120:
        out.append("KR")
    return out


class Smoke(Node):
    def __init__(self):
        super().__init__("orchard_smoke_test")
        self.js = None
        self.js_stamps = []
        self.dyn = {}
        self.ko_seen = []
        self.create_subscription(JointState, "/joint_states", self._js, 50)
        self.create_subscription(DynamicJointState, "/dynamic_joint_states", self._dyn, 10)
        self.cmd = self.create_publisher(TwistStamped, "/base_controller/cmd_vel", 10)
        self.traj = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.hw = self.create_client(ListHardwareComponents, "/controller_manager/list_hardware_components")
        self.ctl = self.create_client(ListControllers, "/controller_manager/list_controllers")

    def _js(self, m):
        self.js = {n: (p, v) for n, p, v in zip(m.name, m.position, m.velocity or [0.0] * len(m.name))}
        self.js_stamps.append(time.monotonic())
        q = [self.js[j][0] / D for j in ARM if j in self.js]
        if len(q) == 6 and keep_out(q):
            self.ko_seen.append(q)

    def _dyn(self, m):
        for name, iv in zip(m.joint_names, m.interface_values):
            self.dyn[name] = dict(zip(iv.interface_names, iv.values))

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def call(self, client, req, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def arm_q(self):
        return [self.js[j][0] / D for j in ARM]

    def send_traj(self, points, wait=True, timeout=30.0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM
        for t, q in points:
            p = JointTrajectoryPoint()
            p.positions = [v * D for v in q]
            p.time_from_start.sec = int(t)
            p.time_from_start.nanosec = int((t - int(t)) * 1e9)
            goal.trajectory.points.append(p)
        self.traj.wait_for_server(timeout_sec=10.0)
        fut = self.traj.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        handle = fut.result()
        if not wait:
            return handle, None
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=timeout)
        return handle, res.result()

    def drive(self, v, w, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.twist.linear.x = v
            m.twist.angular.z = w
            self.cmd.publish(m)
            self.spin_for(0.05)

    def hw_state(self):
        r = self.call(self.hw, ListHardwareComponents.Request())
        return {c.name: c.state.label for c in r.component} if r else {}

    def ctl_state(self):
        r = self.call(self.ctl, ListControllers.Request())
        return {c.name: c.state for c in r.controller} if r else {}


def main(argv=None):
    rclpy.init(args=argv)
    n = Smoke()
    results = []

    def check(name, ok, detail=""):
        results.append((name, bool(ok), detail))
        n.get_logger().info(f"{'OK' if ok else 'NG'} {name} {detail}")

    t0 = time.monotonic()
    while n.js is None and time.monotonic() - t0 < 30:
        n.spin_for(0.1)
    if n.js is None:
        print("NG /joint_states 없음")
        return 1
    while "arm_controller" not in n.ctl_state() or n.ctl_state().get("base_controller") != "active":
        n.spin_for(0.5)
        if time.monotonic() - t0 > 60:
            break
    # 1. 주기
    n.js_stamps.clear()
    n.spin_for(10.0)
    st = n.js_stamps
    gaps = [b - a for a, b in zip(st[:-1], st[1:])]
    rate = (len(st) - 1) / (st[-1] - st[0]) if len(st) > 1 else 0.0
    gaps_sorted = sorted(gaps)
    p99 = gaps_sorted[int(0.99 * (len(gaps) - 1))] if gaps else math.inf
    check("1 /joint_states 100 Hz", 99.0 <= rate <= 101.0,
          f"평균 {rate:.2f} Hz, 간격 p99 {p99 * 1000:.1f} ms, 최대 {max(gaps) * 1000:.1f} ms ({len(st)} 개)")
    # 2. 시작 자세
    err = max(abs(a - b) for a, b in zip(n.arm_q(), T3))
    check("2 시작 자세 = T3 (부호·감속비 경로)", err < 0.01, f"최대 오차 {err:.4f}°")
    # 3. 궤적
    _, res = n.send_traj([(3.0, [135, 70, -120, 0, 50, 0]), (6.0, T5)])
    n.spin_for(0.5)
    err = max(abs(a - b) for a, b in zip(n.arm_q(), T5))
    check("3 arm_controller T3 → T5", res is not None and res.result.error_code == 0 and err < 0.5,
          f"error_code {getattr(getattr(res, 'result', None), 'error_code', None)}, 끝 오차 {err:.3f}°")
    # 4. 금지 구역 지령
    n.ko_seen.clear()
    before = n.dyn.get("orchard_link", {}).get("keep_out_count", 0.0)
    handle, _ = n.send_traj([(8.0, KF_GOAL)], wait=False)
    n.spin_for(9.0)
    after = n.dyn.get("orchard_link", {}).get("keep_out_count", 0.0)
    q = n.arm_q()
    if handle is not None:
        cf = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(n, cf, timeout_sec=5.0)
    n.spin_for(1.0)
    check("4 KF 지령 거부, 실제 자세는 구역 밖", after > before and not n.ko_seen and not keep_out(q),
          f"거부 {int(after - before)} 주기, 멈춘 자세 J2+J3 = {q[1] + q[2]:.1f}°, 구역 안 표본 {len(n.ko_seen)}")
    # 5. 주행
    n.drive(0.5, 0.0, 3.0)
    wl = [n.js[w][1] for w in WHEELS_L + WHEELS_R]
    check("5a 전진 0.5 m/s → 6 휠 +4 rad/s", all(abs(v - 4.0) < 0.2 for v in wl), " ".join(f"{v:.2f}" for v in wl))
    n.drive(0.0, 0.3, 3.0)
    l = [n.js[w][1] for w in WHEELS_L]
    r = [n.js[w][1] for w in WHEELS_R]
    exp = 0.3 * 1.058 / 2 / 0.125
    check("5b 왼쪽 회전 → 왼쪽 −, 오른쪽 +", all(abs(v + exp) < 0.1 for v in l) and all(abs(v - exp) < 0.1 for v in r),
          f"L {[round(v, 2) for v in l]} R {[round(v, 2) for v in r]} (기대 ±{exp:.2f})")
    t_stop = time.monotonic()
    n.spin_for(1.5)
    vmax = max(abs(n.js[w][1]) for w in WHEELS_L + WHEELS_R)
    check("5c cmd_vel 끊김 → 정지 (cmd_vel_timeout 0.2 s)", vmax < 0.05, f"1.5 s 뒤 최대 휠 속도 {vmax:.3f} rad/s")
    # 6. 고장 전달
    if "--fault" in (argv or sys.argv):
        t_wait = time.monotonic()
        fault_t = None
        while time.monotonic() - t_wait < 60:
            n.spin_for(0.2)
            hw = n.hw_state()
            if hw and all(s != "active" for s in hw.values()):
                fault_t = time.monotonic()
                break
        ctl = n.ctl_state()
        check("6 J4 침묵 → 하드웨어 비활성", fault_t is not None, f"하드웨어 {n.hw_state()}")
        check("6 컨트롤러 비활성", ctl.get("arm_controller") != "active" and ctl.get("base_controller") != "active",
              f"{ctl}")
    del t_stop
    print("\n=== orchard_bringup smoke_test ===")
    for name, ok, detail in results:
        print(f"{'OK' if ok else 'NG'}  {name}: {detail}")
    passed = all(ok for _, ok, _ in results)
    print(f"{sum(ok for _, ok, _ in results)}/{len(results)} 통과")
    n.destroy_node()
    rclpy.shutdown()
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
