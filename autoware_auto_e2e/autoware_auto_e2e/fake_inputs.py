"""Node CHỈ ĐỂ TEST trên máy A (không CARLA, không GPU): giả lập xe + camera.

  - Xuất /localization/kinematic_state, /localization/acceleration như Autoware
  - Xuất 6 ảnh camera nhỏ (ảnh màu đơn sắc) + camera_info
  - "Lái" xe giả theo /planning/trajectory nhận được  ->  tạo thành một vòng kín mini:
        fake_inputs (xe giả) -> auto_e2e_node -> /planning/trajectory -> fake_inputs
Không dùng khi chạy với CARLA (CARLA tự xuất các topic này).
"""

from __future__ import annotations

import math

import numpy as np
import rclpy
from autoware_planning_msgs.msg import Trajectory
from geometry_msgs.msg import AccelWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class FakeInputs(Node):
    def __init__(self):
        super().__init__("auto_e2e_fake_inputs")
        self.cameras = list(self.declare_parameter("camera_names", ["CAM_FRONT"]).value)
        self.w = int(self.declare_parameter("image_width", 160).value)
        self.h = int(self.declare_parameter("image_height", 90).value)
        self.dt = 0.02  # 50 Hz cho odometry

        self.x = self.y = self.yaw = self.v = self.a = self.yaw_rate = 0.0
        self.t = 0.0
        self.target_v = 0.0
        self.target_yaw_rate = 0.0

        self.pub_odom = self.create_publisher(Odometry, "/localization/kinematic_state", 10)
        self.pub_acc = self.create_publisher(AccelWithCovarianceStamped, "/localization/acceleration", 10)
        self.pub_img = {n: self.create_publisher(Image, f"/sensing/camera/{n}/image_raw", qos_profile_sensor_data) for n in self.cameras}
        self.pub_info = {n: self.create_publisher(CameraInfo, f"/sensing/camera/{n}/camera_info", qos_profile_sensor_data) for n in self.cameras}
        self.create_subscription(Trajectory, "/planning/trajectory", self._on_traj, 1)
        self.create_timer(self.dt, self._step)
        self.create_timer(0.1, self._publish_cameras)
        self.get_logger().info(f"Xe giả + {len(self.cameras)} camera giả đang chạy")

    def _on_traj(self, msg: Trajectory):
        # Bộ điều khiển "đồ chơi": lấy vận tốc và tốc độ quay ở điểm ~0.5 s phía trước
        if len(msg.points) > 5:
            p = msg.points[5]
            self.target_v = p.longitudinal_velocity_mps
            self.target_yaw_rate = p.heading_rate_rps

    def _stamp(self):
        sec = int(self.t)
        return sec, int((self.t - sec) * 1e9)

    def _step(self):
        self.t += self.dt
        self.a = float(np.clip(2.0 * (self.target_v - self.v), -2.0, 1.5))
        self.v = max(0.0, self.v + self.a * self.dt)
        self.yaw_rate = self.target_yaw_rate
        self.yaw += self.yaw_rate * self.dt
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt

        sec, nsec = self._stamp()
        o = Odometry()
        o.header.stamp.sec, o.header.stamp.nanosec = sec, nsec
        o.header.frame_id, o.child_frame_id = "map", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.yaw_rate
        self.pub_odom.publish(o)

        acc = AccelWithCovarianceStamped()
        acc.header = o.header
        acc.accel.accel.linear.x = self.a
        self.pub_acc.publish(acc)

    def _publish_cameras(self):
        sec, nsec = self._stamp()
        for i, n in enumerate(self.cameras):
            img = Image()
            img.header.stamp.sec, img.header.stamp.nanosec = sec, nsec
            img.header.frame_id = f"{n}/camera_optical_link"
            img.height, img.width, img.encoding, img.step = self.h, self.w, "rgb8", self.w * 3
            color = np.array([40 * i % 255, 120, 200], dtype=np.uint8)
            img.data = np.tile(color, self.h * self.w).tobytes()
            self.pub_img[n].publish(img)

            info = CameraInfo()
            info.header = img.header
            info.width, info.height = self.w, self.h
            f = self.w / (2 * math.tan(math.radians(70) / 2))
            info.k = [f, 0.0, self.w / 2, 0.0, f, self.h / 2, 0.0, 0.0, 1.0]
            self.pub_info[n].publish(info)


def main(args=None):
    rclpy.init(args=args)
    node = FakeInputs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
