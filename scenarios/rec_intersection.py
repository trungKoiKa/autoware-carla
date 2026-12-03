#!/usr/bin/env python3
"""Ghi trạng thái module intersection + vị trí ego mỗi khi có thay đổi (chạy trong container Autoware)."""
import sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray

B = "/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/debug/intersection"
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0


class Rec(Node):
    def __init__(self):
        super().__init__("rec_intersection")
        self.t0 = time.time(); self.x = self.y = self.v = 0.0
        self.last_state = None; self.last_ns = None; self.n_state = 0
        self.create_subscription(Odometry, "/localization/kinematic_state", self.odom, 10)
        self.create_subscription(String, B + "/decision_state", self.state, 10)
        self.create_subscription(MarkerArray, B, self.markers, 10)

    def log(self, msg):
        print(f"t={time.time() - self.t0:6.1f}s x={self.x:7.2f} y={self.y:7.2f} v={self.v * 3.6:5.1f} km/h | {msg}", flush=True)

    def odom(self, m):
        p = m.pose.pose.position; self.x, self.y, self.v = p.x, p.y, m.twist.twist.linear.x

    def state(self, m):
        self.n_state += 1
        if m.data != self.last_state:
            self.last_state = m.data
            self.log("decision_state: " + (m.data.replace("\n", " ")[:400] or "(trống: không có scene intersection nào)"))

    def markers(self, m):
        ns = tuple(sorted({k.ns for k in m.markers if k.action != 3}))
        if ns != self.last_ns:
            self.last_ns = ns
            self.log(f"marker ns ({len(ns)}): {', '.join(ns)[:400] or '(không có)'}")


rclpy.init(); n = Rec()
end = time.time() + DUR
while rclpy.ok() and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
n.log(f"hết giờ ghi, đã nhận {n.n_state} tin decision_state")
