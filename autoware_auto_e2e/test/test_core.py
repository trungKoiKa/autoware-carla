"""Test các khối không phụ thuộc ROS. Chạy: python3 -m pytest test/ -q"""

import math

import numpy as np

from autoware_auto_e2e.inference import OUTPUT_STEPS, MockModel, ModelOutput
from autoware_auto_e2e.input_builder import EGO_HISTORY_STEPS, EgoSample, InputBuilder
from autoware_auto_e2e.trajectory_converter import integrate_ego_frame, is_sane, to_trajectory


def reference_integrate(accel, curvature, v0, dt=0.1):
    """Bản sao nguyên văn integrate_trajectory của AutoE2E (Model/evaluation/metrics.py, v1.0)."""
    positions = np.zeros((len(accel), 2))
    v, theta, x, y = float(v0), 0.0, 0.0, 0.0
    for t in range(len(accel)):
        v = max(0.0, v + float(accel[t]) * dt)
        theta = theta + float(curvature[t]) * v * dt
        x = x + v * np.cos(theta) * dt
        y = y + v * np.sin(theta) * dt
        positions[t] = [x, y]
    return positions


def test_integration_matches_auto_e2e():
    rng = np.random.default_rng(0)
    accel, curv = rng.normal(0, 0.5, 64), rng.normal(0, 0.02, 64)
    xs, ys, _, _ = integrate_ego_frame(accel, curv, v0=5.0)
    np.testing.assert_allclose(np.stack([xs, ys], 1), reference_integrate(accel, curv, 5.0), atol=1e-9)


def test_straight_line_in_map_frame():
    out = ModelOutput(accel=np.zeros(64), curvature=np.zeros(64))
    pts = to_trajectory(out, v0=2.0, ego_x=10.0, ego_y=5.0, ego_yaw=math.pi / 2, max_speed=10.0)
    assert len(pts) == 65 and pts[0].x == 10.0
    # xe quay hướng +y: đi thẳng 6.4 s * 2 m/s = 12.8 m theo +y
    assert abs(pts[-1].x - 10.0) < 1e-6 and abs(pts[-1].y - (5.0 + 12.8)) < 1e-6


def test_speed_clamp_and_sanity():
    out = ModelOutput(accel=np.full(64, 3.0), curvature=np.zeros(64))
    pts = to_trajectory(out, v0=0.0, ego_x=0, ego_y=0, ego_yaw=0, max_speed=4.0)
    assert max(p.v for p in pts) <= 4.0
    assert is_sane(pts, max_speed=4.0)


def test_mock_model_reaches_target():
    mock = MockModel(target_speed=3.0)
    b = InputBuilder(["CAM_FRONT"], require_cameras=False)
    b.add_ego(EgoSample(0.0, 0.0, 0.0, 0.0))
    out = mock.infer(b.build(0.0))
    assert out.accel.shape == (OUTPUT_STEPS,) and out.accel[0] > 0


def test_ego_history_resample_shape_and_order():
    b = InputBuilder(["CAM_FRONT"], require_cameras=False)
    for i in range(100):  # 10 s @ 10 Hz, tốc độ tăng dần
        b.add_ego(EgoSample(i * 0.1, speed=i * 0.1, accel=1.0, yaw_rate=0.0))
    h = b.ego.resample(now=9.9)
    assert h.shape == (EGO_HISTORY_STEPS, 4)
    assert h[-1, 0] > h[0, 0]  # mẫu cuối là mới nhất


def test_curvature_matches_training_formula():
    assert EgoSample(0.0, speed=0.3, accel=0.0, yaw_rate=0.5).curvature == 0.0  # gần đứng yên
    assert abs(EgoSample(0.0, speed=5.0, accel=0.0, yaw_rate=0.5).curvature - 0.1) < 1e-9
    assert EgoSample(0.0, speed=1.0, accel=0.0, yaw_rate=2.0).curvature == 0.5  # bị kẹp


def test_camera_keyframes():
    b = InputBuilder(["A", "B"], camera_size=32, front_camera="A", front_hi_res_size=64, require_cameras=True)
    b.add_ego(EgoSample(0.0, 1.0, 0.0, 0.0))
    for k in range(8):
        t = k * 0.5
        for n in ("A", "B"):
            b.add_image(n, t, np.full((90, 160, 3), 100, np.uint8))
        b.update_keyframes(t)
    assert b.is_ready()
    inp = b.build(3.5)
    assert inp.camera_frames.shape == (8, 2, 3, 32, 32)
    assert inp.front_hi_res.shape == (8, 3, 64, 64)
