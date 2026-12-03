"""Khối ②: chạy model. Có 2 loại model cùng một giao diện `infer(inputs) -> ModelOutput`.

  - MockModel  : model GIẢ, chạy bằng CPU, không cần GPU/checkpoint. Dùng để test đường đi dữ liệu ROS 2.
  - AutoE2EModel: model THẬT (PyTorch). Hiện mới là khung, cần hoàn thiện trên máy B (có GPU).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .input_builder import ModelInputs

OUTPUT_STEPS = 64  # 6.4 s @ 10 Hz
OUTPUT_DT = 0.1


@dataclass
class ModelOutput:
    accel: np.ndarray  # (64,) gia tốc dọc [m/s^2]
    curvature: np.ndarray  # (64,) độ cong [1/m], dương = rẽ trái
    latency_s: float = 0.0


class MockModel:
    """Model giả: tăng/giảm tốc về `target_speed`, đi với độ cong cố định.

    Không nhìn camera. Mục đích duy nhất: sinh ra quỹ đạo hợp lệ để kiểm tra node, topic, RViz, control.
    """

    def __init__(self, target_speed: float = 3.0, curvature: float = 0.0, accel_gain: float = 0.5, max_accel: float = 1.0):
        self.target_speed = target_speed
        self.curvature = curvature
        self.accel_gain = accel_gain
        self.max_accel = max_accel

    def infer(self, inputs: ModelInputs) -> ModelOutput:
        v = inputs.current_speed
        accel = np.zeros(OUTPUT_STEPS, dtype=np.float32)
        for t in range(OUTPUT_STEPS):
            a = float(np.clip(self.accel_gain * (self.target_speed - v), -self.max_accel, self.max_accel))
            accel[t] = a
            v = max(0.0, v + a * OUTPUT_DT)
        curvature = np.full(OUTPUT_STEPS, self.curvature, dtype=np.float32)
        return ModelOutput(accel=accel, curvature=curvature)


class AutoE2EModel:
    """Model AutoE2E v1.0 thật. KHUNG - chưa chạy được.

    Việc cần làm (trên máy B, có GPU NVIDIA):
      1. pip cài torch==2.7.1 + requirements của ~/autoware_src/auto_e2e (offline: `pip download` ở máy A rồi chép sang).
      2. Tải checkpoint `models/nuplan-epoch-5/checkpoint.pt` từ huggingface.co/AutowareFoundation/auto_e2e (tag v1.0).
      3. Thêm `<auto_e2e_repo>/Model` vào sys.path, nạp bằng
         `evaluation.reactive_bev_checkpoint.load_reactive_bev_checkpoint(...)` (lớp `ReactiveE2E`).
      4. Chuyển ModelInputs -> tensor đúng hợp đồng (thứ tự camera nuPlan CAM_F0, CAM_L0, CAM_R0, CAM_L2, CAM_B0, CAM_R2;
         PinholeProjection từ intrinsics @ extrinsics; ego history; visual history; map/route raster hoặc cờ valid=False).
      5. Đọc đầu ra (64 x [accel, curvature]) -> ModelOutput.
      6. Đối chiếu với kết quả open-loop đã công bố trên mẫu `datasets/kitscenes-val` TRƯỚC khi chạy closed-loop.
    """

    def __init__(self, checkpoint_path: str, repo_path: str, device: str = "cuda"):
        self.checkpoint_path = checkpoint_path
        self.repo_path = repo_path
        self.device = device
        raise NotImplementedError(
            "AutoE2EModel chưa được hoàn thiện. Dùng use_mock_model:=true để test, "
            "hoặc làm theo checklist trong docstring của autoware_auto_e2e/inference.py."
        )

    def infer(self, inputs: ModelInputs) -> ModelOutput:  # pragma: no cover
        raise NotImplementedError


def make_model(use_mock: bool, **kwargs):
    if use_mock:
        return MockModel(
            target_speed=kwargs.get("mock_target_speed", 3.0),
            curvature=kwargs.get("mock_curvature", 0.0),
        )
    return AutoE2EModel(
        checkpoint_path=kwargs.get("checkpoint_path", ""),
        repo_path=kwargs.get("auto_e2e_repo_path", ""),
        device=kwargs.get("device", "cuda"),
    )
