"""Khối ①: gom dữ liệu cảm biến thành đầu vào cho AutoE2E.

File này KHÔNG phụ thuộc ROS, để test được bằng pytest thuần.

Hợp đồng dữ liệu của AutoE2E v1.0 (theo model card Hugging Face và contract v10):
  - Camera: 6 view 512x512 + front 1024x1024, 8 khung cách nhau 0.5 s
  - Ego history: 6.4 s @ 10 Hz = 64 mẫu x (speed, longitudinal accel, yaw rate, curvature)
  - Map/route raster: 14 + 2 kênh, 450x300 ô @ 0.4 m (tuỳ chọn, có thể để trống)

TODO(ai-thật): các con số và thứ tự trong file này PHẢI được đối chiếu với
  ~/autoware_src/auto_e2e/Model/data_parsing/nuplan/packing.py
  ~/autoware_src/auto_e2e/Model/data_processing/contract_versions.py
  và config.json đi kèm checkpoint. Model/README.md ở commit v1.0 ghi khác (7 cam 256 px) - đừng tin README.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

try:  # OpenCV có sẵn trong image Autoware; nếu thiếu thì dùng resize nearest bằng numpy
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

EGO_HISTORY_STEPS = 64  # 6.4 s @ 10 Hz
EGO_DT = 0.1
CAMERA_HISTORY_FRAMES = 8
CAMERA_HISTORY_DT = 0.5

# TODO(ai-thật): lấy mean/std đúng như lúc huấn luyện (packing.py / backbone). Tạm dùng ImageNet.
IMAGE_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGE_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


@dataclass
class EgoSample:
    stamp: float  # [s]
    speed: float  # [m/s]
    accel: float  # [m/s^2]
    yaw_rate: float  # [rad/s]

    @property
    def curvature(self) -> float:
        # Giống hệt lúc huấn luyện (auto_e2e Model/data_parsing/nuplan/packing.py ~dòng 878):
        #   kappa = yaw_rate / v nếu v > 0.5 m/s, ngược lại 0; sau đó kẹp trong [-0.5, 0.5]
        k = self.yaw_rate / self.speed if self.speed > 0.5 else 0.0
        return float(np.clip(k, -0.5, 0.5))


class EgoHistory:
    """Lưu lịch sử chuyển động xe, lấy mẫu lại thành lưới đều 10 Hz."""

    def __init__(self, horizon_s: float = EGO_HISTORY_STEPS * EGO_DT + 1.0):
        self._samples: deque[EgoSample] = deque()
        self._horizon_s = horizon_s

    def add(self, sample: EgoSample) -> None:
        if self._samples and sample.stamp <= self._samples[-1].stamp:
            return  # bỏ mẫu cũ/trùng thời gian
        self._samples.append(sample)
        while self._samples and sample.stamp - self._samples[0].stamp > self._horizon_s:
            self._samples.popleft()

    @property
    def latest(self) -> Optional[EgoSample]:
        return self._samples[-1] if self._samples else None

    def span(self) -> float:
        return self._samples[-1].stamp - self._samples[0].stamp if len(self._samples) > 1 else 0.0

    def is_ready(self, allow_padding: bool) -> bool:
        if not self._samples:
            return False
        return allow_padding or self.span() >= (EGO_HISTORY_STEPS - 1) * EGO_DT

    def resample(self, now: float) -> np.ndarray:
        """Trả về (64, 4): [speed, accel, yaw_rate, curvature], mẫu cuối = thời điểm `now`.

        Dùng giữ giá trị gần nhất (zero-order hold). Thiếu lịch sử thì lặp mẫu cũ nhất (padding).
        TODO(ai-thật): kiểm tra AutoE2E sắp xếp cũ->mới hay mới->cũ, và có chuẩn hoá các kênh không.
        """
        times = now - EGO_DT * np.arange(EGO_HISTORY_STEPS - 1, -1, -1)
        stamps = np.array([s.stamp for s in self._samples])
        out = np.zeros((EGO_HISTORY_STEPS, 4), dtype=np.float32)
        for i, t in enumerate(times):
            idx = int(np.searchsorted(stamps, t, side="right")) - 1
            s = self._samples[max(idx, 0)]
            out[i] = (s.speed, s.accel, s.yaw_rate, s.curvature)
        return out


@dataclass
class CameraFrame:
    stamp: float
    image_rgb: np.ndarray  # (H, W, 3) uint8


@dataclass
class CameraIntrinsics:
    k: np.ndarray  # (3, 3)
    width: int
    height: int


def resize_rgb(image: np.ndarray, size: int) -> np.ndarray:
    """Resize về size x size. TODO(ai-thật): AutoE2E crop/letterbox hay kéo giãn? Tạm kéo giãn."""
    if cv2 is not None:
        return cv2.resize(image, (size, size), interpolation=cv2.INTER_AREA)
    h, w = image.shape[:2]
    rows = (np.arange(size) * h / size).astype(int)
    cols = (np.arange(size) * w / size).astype(int)
    return image[rows][:, cols]


def normalize(image_rgb: np.ndarray) -> np.ndarray:
    """(H, W, 3) uint8 -> (3, H, W) float32 đã chuẩn hoá."""
    x = image_rgb.astype(np.float32) / 255.0
    x = (x - IMAGE_MEAN) / IMAGE_STD
    return np.ascontiguousarray(x.transpose(2, 0, 1))


@dataclass
class ModelInputs:
    """Mọi thứ model cần cho một lần chạy. Dạng numpy; khối inference tự chuyển sang tensor."""

    stamp: float
    camera_names: List[str]
    camera_frames: np.ndarray  # (T=8, V, 3, S, S) float32, khung cuối = mới nhất
    front_hi_res: Optional[np.ndarray]  # (T=8, 3, S_hi, S_hi) hoặc None
    intrinsics: Dict[str, CameraIntrinsics]
    ego_history: np.ndarray  # (64, 4)
    current_speed: float
    map_raster: Optional[np.ndarray] = None  # TODO(ai-thật): (14, 450, 300)
    route_raster: Optional[np.ndarray] = None  # TODO(ai-thật): (2, 450, 300)
    # TODO(ai-thật): extrinsics camera->base_link lấy từ TF, để dựng PinholeProjection
    extrinsics: Dict[str, np.ndarray] = field(default_factory=dict)


class InputBuilder:
    """Nhận dữ liệu từ node ROS, dựng ModelInputs khi đủ điều kiện."""

    def __init__(
        self,
        camera_names: List[str],
        camera_size: int = 512,
        front_camera: Optional[str] = None,
        front_hi_res_size: int = 1024,
        require_cameras: bool = True,
        allow_ego_padding: bool = True,
    ):
        self.camera_names = list(camera_names)
        self.camera_size = camera_size
        self.front_camera = front_camera
        self.front_hi_res_size = front_hi_res_size
        self.require_cameras = require_cameras
        self.allow_ego_padding = allow_ego_padding

        self.ego = EgoHistory()
        self._latest: Dict[str, CameraFrame] = {}
        self._intrinsics: Dict[str, CameraIntrinsics] = {}
        # Mỗi keyframe = (views (V,3,S,S), front_hi_res (3,S_hi,S_hi) | None), đã xử lý sẵn, cách nhau 0.5 s
        self._keyframes: deque = deque(maxlen=CAMERA_HISTORY_FRAMES)
        self._last_keyframe_stamp: Optional[float] = None

    # ---- nạp dữ liệu -------------------------------------------------------------------------
    def add_image(self, name: str, stamp: float, image_rgb: np.ndarray) -> None:
        self._latest[name] = CameraFrame(stamp, image_rgb)

    def add_intrinsics(self, name: str, intr: CameraIntrinsics) -> None:
        self._intrinsics[name] = intr

    def add_ego(self, sample: EgoSample) -> None:
        self.ego.add(sample)

    def update_keyframes(self, now: float) -> None:
        """Gọi mỗi chu kỳ. Chụp lại bộ ảnh mới nhất mỗi 0.5 s để làm lịch sử 8 khung."""
        if not self._all_cameras_present():
            return
        if self._last_keyframe_stamp is None or now - self._last_keyframe_stamp >= CAMERA_HISTORY_DT - 1e-3:
            # Xử lý (resize + chuẩn hoá) MỘT lần khi chụp, không làm lại mỗi chu kỳ
            s = self.camera_size
            views = np.stack([normalize(resize_rgb(self._latest[n].image_rgb, s)) for n in self.camera_names])
            hi = None
            if self.front_camera:
                hi = normalize(resize_rgb(self._latest[self.front_camera].image_rgb, self.front_hi_res_size))
            self._keyframes.append((views, hi))
            self._last_keyframe_stamp = now

    # ---- trạng thái --------------------------------------------------------------------------
    def _all_cameras_present(self) -> bool:
        return all(n in self._latest for n in self.camera_names)

    def missing_cameras(self) -> List[str]:
        return [n for n in self.camera_names if n not in self._latest]

    def status(self) -> str:
        return (
            f"ego_span={self.ego.span():.1f}s cams={len(self._latest)}/{len(self.camera_names)} "
            f"keyframes={len(self._keyframes)}/{CAMERA_HISTORY_FRAMES}"
        )

    def is_ready(self) -> bool:
        if not self.ego.is_ready(self.allow_ego_padding):
            return False
        if self.require_cameras:
            return len(self._keyframes) == CAMERA_HISTORY_FRAMES
        return True

    # ---- dựng đầu vào ------------------------------------------------------------------------
    def build(self, now: float) -> ModelInputs:
        latest = self.ego.latest
        assert latest is not None, "gọi is_ready() trước build()"
        frames, hi_res = self._build_camera_tensor()
        return ModelInputs(
            stamp=now,
            camera_names=self.camera_names,
            camera_frames=frames,
            front_hi_res=hi_res,
            intrinsics=dict(self._intrinsics),
            ego_history=self.ego.resample(now),
            current_speed=latest.speed,
        )

    def _build_camera_tensor(self):
        s = self.camera_size
        if not self._keyframes:  # chế độ không cần camera (model giả)
            return np.zeros((0, len(self.camera_names), 3, s, s), dtype=np.float32), None
        frames = np.stack([views for views, _ in self._keyframes])
        hi_res = np.stack([hi for _, hi in self._keyframes]) if self.front_camera else None
        return frames, hi_res
