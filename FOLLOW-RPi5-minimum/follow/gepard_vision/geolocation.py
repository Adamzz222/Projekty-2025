"""Pinhole calibration for synthetic tests; the Pi camera supplies measured intrinsics."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CameraCalibration:
    width: int = 960
    height: int = 540
    hfov_rad: float = 1.6
    pitch_down_rad: float = math.atan2(8, 10)
    offset_frd_m: tuple[float, float, float] = (0.2, 0.0, 0.15)
    max_ground_range_m: float = 150.0

    def __post_init__(self):
        if not isinstance(self.width, int) or not isinstance(self.height, int):
            raise ValueError("Camera dimensions must be integers")
        if not 0 < self.width <= 16384 or not 0 < self.height <= 16384:
            raise ValueError("Invalid camera image dimensions")
        if not math.isfinite(self.hfov_rad) or not 0 < self.hfov_rad < math.pi:
            raise ValueError("Horizontal field of view must be between 0 and pi")
        if not math.isfinite(self.pitch_down_rad) or not 0 <= self.pitch_down_rad <= math.pi / 2:
            raise ValueError("Camera pitch must be between horizontal and nadir")
        if len(self.offset_frd_m) != 3 or not all(math.isfinite(v) for v in self.offset_frd_m):
            raise ValueError("Camera lever arm must contain three finite metres")
        if not math.isfinite(self.max_ground_range_m) or self.max_ground_range_m <= 0:
            raise ValueError("Maximum ground range must be positive")

    @property
    def intrinsics(self) -> tuple[float, float, float, float]:
        # Gazebo's undistorted pinhole sensor has square pixels. Vertical FOV
        # follows image aspect ratio; setting fy from height/hfov would be wrong.
        focal = self.width / (2 * math.tan(self.hfov_rad / 2))
        return focal, focal, self.width / 2, self.height / 2

    @property
    def boresight_rpy_deg(self) -> tuple[float, float, float]:
        # Gepard starts at a nadir optical mount. A positive body-side pitch
        # tilts that optical axis forward. Gazebo's +X camera uses positive
        # pitch to look down, so these two pitch angles are complementary.
        return 0.0, math.degrees(math.pi / 2 - self.pitch_down_rad), 0.0

