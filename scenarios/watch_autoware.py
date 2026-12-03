#!/usr/bin/env python3
"""Theo dõi Autoware khi chạy kịch bản: mỗi giây in vị trí, tốc độ xe và module planning nào đang
đặt điểm dừng/giảm tốc (từ các topic /planning/planning_factors/*).

Chạy trong container Autoware:
  docker exec -it machine-a-autoware-1 bash -c 'source /opt/autoware/setup.bash; python3 /path/watch_autoware.py --engage'
"""
import argparse
import math
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry
from autoware_perception_msgs.msg import PredictedObjects

try:
    from autoware_internal_planning_msgs.msg import PlanningFactorArray
except ImportError:  # tên package cũ
    from autoware_planning_msgs.msg import PlanningFactorArray

BEHAVIOR = {0: "UNKNOWN", 1: "NONE", 2: "SLOW_DOWN", 3: "STOP", 4: "SHIFT_LEFT", 5: "SHIFT_RIGHT",
            6: "TURN_LEFT", 7: "TURN_RIGHT"}


class Watch(Node):
    def __init__(self):
        super().__init__("scenario_watch")
        self.odom = None
        self.objects = 0
        self.factors = {}
        self.create_subscription(Odometry, "/localization/kinematic_state", self._odom, 10)
        self.create_subscription(PredictedObjects, "/perception/object_recognition/objects", self._obj, 10)
        names = [n for n, _ in self.get_topic_names_and_types() if n.startswith("/planning/planning_factors/")]
        for name in names:
            self.create_subscription(PlanningFactorArray, name, lambda m, n=name: self._pf(n, m), 10)

    def _odom(self, m):
        self.odom = m

    def _obj(self, m):
        self.objects = len(m.objects)

    def _pf(self, name, m):
        out = []
        for f in m.factors:
            dist = f.control_points[0].distance if f.control_points else float("nan")
            out.append(f"{BEHAVIOR.get(f.behavior, f.behavior)}@{dist:.1f}m {f.detail[:40]}".strip())
        self.factors[name.rsplit("/", 1)[-1]] = (time.time(), out)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--engage", action="store_true", help="chuyển sang AUTO trước khi theo dõi")
    p.add_argument("--duration", type=float, default=90.0)
    p.add_argument("--max-still", type=float, default=20.0, help="dừng theo dõi khi xe đứng yên quá bao nhiêu giây")
    a = p.parse_args()
    rclpy.init()
    n = Watch()
    if a.engage:
        r = subprocess.run(["ros2", "service", "call", "/api/operation_mode/change_to_autonomous",
                            "autoware_adapi_v1_msgs/srv/ChangeOperationMode", "{}"], capture_output=True, text=True)
        print("Engage:", "OK" if "success=True" in r.stdout else r.stdout[-300:], flush=True)
    t0 = time.time()
    last = 0
    stopped_since = None
    while time.time() - t0 < a.duration:
        rclpy.spin_once(n, timeout_sec=0.1)
        now = time.time()
        if now - last < 1.0 or n.odom is None:
            continue
        last = now
        pos = n.odom.pose.pose.position
        v = n.odom.twist.twist.linear.x * 3.6
        active = {k: v_ for k, (ts, v_) in n.factors.items() if v_ and now - ts < 1.5}
        fs = "; ".join(f"{k}: {', '.join(v_)}" for k, v_ in sorted(active.items())) or "-"
        print(f"t={now - t0:5.1f}s x={pos.x:7.2f} y={pos.y:7.2f} v={v:5.1f} km/h vật cản={n.objects:2d} | {fs}", flush=True)
        if abs(v) < 0.2:
            stopped_since = stopped_since or now
            if now - stopped_since > a.max_still and now - t0 > 30:
                print(f"Xe đứng yên quá {a.max_still:g} giây, dừng theo dõi.")
                break
        else:
            stopped_since = None
    rclpy.shutdown()


if __name__ == "__main__":
    main()
