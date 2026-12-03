"""Khối ③: đổi đầu ra AutoE2E (gia tốc, độ cong) thành các điểm quỹ đạo trong hệ `map`.

Không phụ thuộc ROS (node.py mới đổi sang message autoware_planning_msgs/Trajectory).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List

import numpy as np

from .inference import OUTPUT_DT, ModelOutput


@dataclass
class TrajPoint:
    t: float  # thời gian kể từ bây giờ [s]
    x: float  # [m] trong hệ map
    y: float
    yaw: float  # [rad]
    v: float  # [m/s]
    a: float  # [m/s^2]
    yaw_rate: float  # [rad/s]


def integrate_ego_frame(accel: np.ndarray, curvature: np.ndarray, v0: float, dt: float = OUTPUT_DT):
    """Chép ĐÚNG công thức `integrate_trajectory` trong
    ~/autoware_src/auto_e2e/Model/evaluation/metrics.py (commit v1.0), có thêm yaw và v cho từng bước.

    Hệ tọa độ ego: x hướng về phía trước, y sang trái (giống base_link của Autoware).
    TODO(ai-thật): xác nhận hệ ego của AutoE2E/nuPlan đúng là x-trước/y-trái và gốc ở trục sau.
    """
    n = len(accel)
    xs, ys, yaws, vs = (np.zeros(n) for _ in range(4))
    v, theta, x, y = float(v0), 0.0, 0.0, 0.0
    for t in range(n):
        v = max(0.0, v + float(accel[t]) * dt)
        theta = theta + float(curvature[t]) * v * dt
        x = x + v * np.cos(theta) * dt
        y = y + v * np.sin(theta) * dt
        xs[t], ys[t], yaws[t], vs[t] = x, y, theta, v
    return xs, ys, yaws, vs


def to_trajectory(
    out: ModelOutput,
    v0: float,
    ego_x: float,
    ego_y: float,
    ego_yaw: float,
    max_speed: float,
    dt: float = OUTPUT_DT,
) -> List[TrajPoint]:
    """Tích phân trong hệ ego rồi xoay/tịnh tiến sang hệ map. Điểm đầu tiên là vị trí xe hiện tại."""
    accel = np.asarray(out.accel, dtype=np.float64)
    curv = np.asarray(out.curvature, dtype=np.float64)
    xs, ys, yaws, vs = integrate_ego_frame(accel, curv, v0, dt)

    c, s = np.cos(ego_yaw), np.sin(ego_yaw)
    points = [TrajPoint(0.0, ego_x, ego_y, ego_yaw, min(v0, max_speed), float(accel[0]), float(curv[0] * v0))]
    for i in range(len(xs)):
        v = min(float(vs[i]), max_speed)  # lớp an toàn: kẹp tốc độ tối đa
        points.append(
            TrajPoint(
                t=(i + 1) * dt,
                x=ego_x + c * xs[i] - s * ys[i],
                y=ego_y + s * xs[i] + c * ys[i],
                yaw=ego_yaw + yaws[i],
                v=v,
                a=float(accel[i]),
                yaw_rate=float(curv[i] * v),
            )
        )
    return points


def is_sane(points: List[TrajPoint], max_speed: float, max_abs_curvature: float = 0.5) -> bool:
    """Kiểm tra cơ bản trước khi xuất. Lớp an toàn thật vẫn là trajectory/planning validator của Autoware."""
    if not points:
        return False
    arr = np.array([[p.x, p.y, p.yaw, p.v] for p in points])
    if not np.all(np.isfinite(arr)):
        return False
    if np.any(arr[:, 3] > max_speed + 1e-6):
        return False
    yaw_rates = np.array([p.yaw_rate for p in points])
    speeds = np.maximum(arr[:, 3], 0.5)
    return bool(np.all(np.abs(yaw_rates / speeds) <= max_abs_curvature))
