"""Node ROS 2: autoware_auto_e2e_node.

Luồng mỗi chu kỳ (mặc định 10 Hz):
  ① InputBuilder  : camera + lịch sử ego  -> ModelInputs
  ② Model         : ModelInputs           -> 64 x (gia tốc, độ cong)
  ③ Converter     : -> autoware_planning_msgs/Trajectory trên /planning/trajectory

Đầu ra /planning/trajectory là topic mà hạ tầng `use_e2e_planning:=true` của autoware_carla_interface
đọc vào bộ điều khiển (giống VAD).
"""

from __future__ import annotations

import math
import time
from typing import List

import numpy as np
import rclpy
from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import AccelWithCovarianceStamped, Point, Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

from .inference import make_model
from .input_builder import CameraIntrinsics, EgoSample, InputBuilder
from .trajectory_converter import is_sane, to_trajectory


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def image_to_rgb(msg: Image) -> np.ndarray:
    """sensor_msgs/Image -> (H, W, 3) uint8 RGB, không cần cv_bridge."""
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(msg.encoding)
    if channels is None:
        raise ValueError(f"encoding chưa hỗ trợ: {msg.encoding}")
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = buf[:, : msg.width * channels].reshape(msg.height, msg.width, channels)[:, :, :3]
    return img[:, :, ::-1].copy() if msg.encoding.startswith("bgr") else img.copy()


class AutoE2ENode(Node):
    def __init__(self):
        super().__init__("auto_e2e")
        p = self.declare_parameter

        self.camera_names: List[str] = list(p("camera_names", ["CAM_FRONT"]).value)
        image_topic_fmt = p("image_topic_format", "/sensing/camera/{name}/image_raw").value
        info_topic_fmt = p("camera_info_topic_format", "/sensing/camera/{name}/camera_info").value
        odom_topic = p("odometry_topic", "/localization/kinematic_state").value
        accel_topic = p("acceleration_topic", "/localization/acceleration").value
        output_topic = p("output_trajectory_topic", "/planning/trajectory").value
        rate_hz = float(p("rate_hz", 10.0).value)

        self.max_speed = float(p("max_speed_mps", 5.0).value)
        self.input_timeout = float(p("input_timeout_s", 0.5).value)
        self.publish_debug_marker = bool(p("publish_debug_marker", True).value)

        use_mock = bool(p("use_mock_model", True).value)
        front_camera = p("front_hi_res_camera", "").value or None
        self.builder = InputBuilder(
            camera_names=self.camera_names,
            camera_size=int(p("camera_size", 512).value),
            front_camera=front_camera,
            front_hi_res_size=int(p("front_hi_res_size", 1024).value),
            require_cameras=bool(p("require_cameras", not use_mock).value),
            allow_ego_padding=bool(p("allow_ego_padding", True).value),
        )
        self.model = make_model(
            use_mock,
            mock_target_speed=float(p("mock_target_speed_mps", 3.0).value),
            mock_curvature=float(p("mock_curvature", 0.0).value),
            checkpoint_path=p("checkpoint_path", "").value,
            auto_e2e_repo_path=p("auto_e2e_repo_path", "").value,
            device=p("device", "cuda").value,
        )

        self._odom: Odometry | None = None
        self._odom_rx_time = 0.0
        self._accel = 0.0
        self._stats = {"published": 0, "skipped": 0, "infer_ms": 0.0}

        for name in self.camera_names:
            self.create_subscription(
                Image, image_topic_fmt.format(name=name), lambda m, n=name: self._on_image(n, m), qos_profile_sensor_data
            )
            self.create_subscription(
                CameraInfo, info_topic_fmt.format(name=name), lambda m, n=name: self._on_info(n, m), qos_profile_sensor_data
            )
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_subscription(AccelWithCovarianceStamped, accel_topic, self._on_accel, 10)

        self.pub_traj = self.create_publisher(Trajectory, output_topic, QoSProfile(depth=1))
        self.pub_marker = self.create_publisher(MarkerArray, "~/debug/trajectory_marker", 1)
        self.create_timer(1.0 / rate_hz, self._on_timer)
        self.create_timer(2.0, self._report)

        self.get_logger().info(
            f"AutoE2E node | model={'MOCK (giả)' if use_mock else 'AutoE2E thật'} | cameras={self.camera_names} "
            f"| output={output_topic} | max_speed={self.max_speed} m/s"
        )

    # ---- callbacks đầu vào -----------------------------------------------------------------------
    def _on_image(self, name: str, msg: Image):
        try:
            self.builder.add_image(name, stamp_to_sec(msg.header.stamp), image_to_rgb(msg))
        except ValueError as e:
            self.get_logger().warn(f"{name}: {e}", throttle_duration_sec=5.0)

    def _on_info(self, name: str, msg: CameraInfo):
        self.builder.add_intrinsics(name, CameraIntrinsics(np.array(msg.k).reshape(3, 3), msg.width, msg.height))

    def _on_accel(self, msg: AccelWithCovarianceStamped):
        self._accel = msg.accel.accel.linear.x

    def _on_odom(self, msg: Odometry):
        self._odom = msg
        self._odom_rx_time = time.monotonic()
        self.builder.add_ego(
            EgoSample(
                stamp=stamp_to_sec(msg.header.stamp),
                speed=msg.twist.twist.linear.x,
                accel=self._accel,
                yaw_rate=msg.twist.twist.angular.z,
            )
        )

    # ---- chu kỳ chính ---------------------------------------------------------------------------
    def _on_timer(self):
        odom = self._odom
        if odom is None or time.monotonic() - self._odom_rx_time > self.input_timeout:
            self._skip("chưa có hoặc mất odometry")
            return
        now = stamp_to_sec(odom.header.stamp)
        self.builder.update_keyframes(now)
        if not self.builder.is_ready():
            self._skip(f"chưa đủ dữ liệu ({self.builder.status()}, thiếu camera: {self.builder.missing_cameras()})")
            return

        # ① -> ②
        t0 = time.perf_counter()
        inputs = self.builder.build(now)
        out = self.model.infer(inputs)
        self._stats["infer_ms"] = (time.perf_counter() - t0) * 1000.0

        # ③
        pose = odom.pose.pose
        points = to_trajectory(
            out, v0=inputs.current_speed, ego_x=pose.position.x, ego_y=pose.position.y,
            ego_yaw=yaw_from_quat(pose.orientation), max_speed=self.max_speed,
        )
        if not is_sane(points, self.max_speed):
            self._skip("quỹ đạo bất thường (NaN / quá nhanh / quá cong) - không xuất")
            return

        msg = Trajectory()
        msg.header.stamp = odom.header.stamp
        msg.header.frame_id = odom.header.frame_id or "map"
        z = pose.position.z
        for pt in points:
            tp = TrajectoryPoint()
            sec = int(pt.t)
            tp.time_from_start = Duration(sec=sec, nanosec=int(round((pt.t - sec) * 1e9)))
            tp.pose.position = Point(x=pt.x, y=pt.y, z=z)
            tp.pose.orientation = quat_from_yaw(pt.yaw)
            tp.longitudinal_velocity_mps = float(pt.v)
            tp.acceleration_mps2 = float(pt.a)
            tp.heading_rate_rps = float(pt.yaw_rate)
            msg.points.append(tp)
        self.pub_traj.publish(msg)
        self._stats["published"] += 1
        if self.publish_debug_marker:
            self._publish_marker(msg)

    def _skip(self, reason: str):
        self._stats["skipped"] += 1
        self.get_logger().info(f"bỏ qua chu kỳ: {reason}", throttle_duration_sec=3.0)

    def _publish_marker(self, traj: Trajectory):
        m = Marker()
        m.header = traj.header
        m.ns, m.id, m.type, m.action = "auto_e2e", 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.3
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.8, 0.9
        m.points = [tp.pose.position for tp in traj.points]
        self.pub_marker.publish(MarkerArray(markers=[m]))

    def _report(self):
        s = self._stats
        self.get_logger().info(
            f"published={s['published']} skipped={s['skipped']} infer={s['infer_ms']:.1f} ms | {self.builder.status()}",
            throttle_duration_sec=10.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = AutoE2ENode()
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
