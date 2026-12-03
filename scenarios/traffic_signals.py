#!/usr/bin/env python3
"""Phát trạng thái đèn giao thông cố định cho Autoware (phương án "đèn luôn xanh", không cần nhận diện đèn).

Autoware đọc /perception/traffic_light_recognition/traffic_signals; mỗi nhóm đèn ứng với id regulatory element
trong bản đồ lanelet2 (xem maps/Town10HD/traffic_lights_189.json).

  python3 traffic_signals.py --green 9841 9855 --red 9848 9862
Chạy trong container Autoware (đã source setup.bash), dùng thời gian mô phỏng.
"""
import argparse

import rclpy
from rclpy.node import Node
from autoware_perception_msgs.msg import TrafficLightElement, TrafficLightGroup, TrafficLightGroupArray

COLOR = {"green": TrafficLightElement.GREEN, "red": TrafficLightElement.RED, "amber": TrafficLightElement.AMBER}


def main():
    ap = argparse.ArgumentParser()
    for c in COLOR:
        ap.add_argument(f"--{c}", type=int, nargs="*", default=[], help=f"id regulatory element để {c}")
    ap.add_argument("--rate", type=float, default=10.0)
    a = ap.parse_args()
    state = {i: COLOR[c] for c in COLOR for i in getattr(a, c)}

    rclpy.init()
    node = Node("fixed_traffic_signals", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
    pub = node.create_publisher(TrafficLightGroupArray, "/perception/traffic_light_recognition/traffic_signals", 1)

    def tick():
        msg = TrafficLightGroupArray()
        msg.stamp = node.get_clock().now().to_msg()
        for gid, color in state.items():
            el = TrafficLightElement(color=color, shape=TrafficLightElement.CIRCLE,
                                     status=TrafficLightElement.SOLID_ON, confidence=1.0)
            msg.traffic_light_groups.append(TrafficLightGroup(traffic_light_group_id=gid, elements=[el]))
        pub.publish(msg)

    node.create_timer(1.0 / a.rate, tick)
    node.get_logger().info(f"Phát đèn cố định: {state}")
    rclpy.spin(node)


if __name__ == "__main__":
    main()
