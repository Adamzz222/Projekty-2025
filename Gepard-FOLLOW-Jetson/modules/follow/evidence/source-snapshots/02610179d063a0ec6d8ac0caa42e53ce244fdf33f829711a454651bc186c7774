"""Image pixels to ground positions through Gepard's existing C++ geometry.

No target pose enters this module. The caller must supply *the drone's own*
pose synchronized to the camera exposure. This is flat-ground geometry;
height above terrain and camera calibration must be known.
"""
from __future__ import annotations

import ctypes
from dataclasses import dataclass, replace
import math
from pathlib import Path
import sys


class GeolocationError(ValueError):
    """An image ray cannot provide a usable ground observation."""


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


@dataclass(frozen=True)
class DronePose:
    north_m: float
    east_m: float
    altitude_agl_m: float
    quaternion_wxyz: tuple[float, float, float, float]

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.north_m, self.east_m, self.altitude_agl_m)):
            raise ValueError("Drone position must be finite")
        if self.altitude_agl_m <= 0:
            raise GeolocationError("no_altitude")
        q = self.quaternion_wxyz
        if len(q) != 4 or not all(math.isfinite(v) for v in q):
            raise ValueError("Quaternion must contain four finite values [w,x,y,z]")
        length = math.sqrt(sum(v * v for v in q))
        if length < 1e-9 or abs(length - 1.0) > 0.1:
            raise ValueError("Drone attitude must be a unit quaternion")
        object.__setattr__(self, "quaternion_wxyz", tuple(v / length for v in q))

    @classmethod
    def from_gazebo(cls, x_east: float, y_north: float, z_up: float,
                    quaternion_wxyz: tuple[float, float, float, float]):
        """Convert own-aircraft FLU→ENU to FRD→NED; ground plane is z=0.

        Position/quaternion must describe the same exposure instant. For real
        aircraft use FC's body-FRD→NED quaternion and measured terrain AGL
        directly in DronePose instead of this ideal simulation adapter.
        """
        if len(quaternion_wxyz) != 4:
            raise ValueError("Gazebo quaternion must contain [w,x,y,z]")
        w, x, y, z = quaternion_wxyz
        k = math.sqrt(0.5)
        # q_NED_from_ENU * q_ENU_from_FLU * q_FLU_from_FRD, with a
        # harmless overall sign change. This changes coordinate conventions,
        # not camera geometry; the latter is implemented only in Gepard C++.
        q = ((w + z) * k, (x + y) * k, (x - y) * k, (w - z) * k)
        return cls(y_north, x_east, z_up, q)


@dataclass(frozen=True)
class GroundPoint:
    north_m: float
    east_m: float
    slant_m: float


class GroundProjector:
    """ctypes adapter using unmodified src/core/{geom,geo}.cpp from Gepard."""

    def __init__(self, calibration: CameraCalibration | None = None,
                 library: Path | None = None):
        self.calibration = calibration or CameraCalibration()
        if library is None:
            # Works both as an imported package and from a standalone addon
            # placed in an existing Gepard checkout.
            tools_dir = Path(__file__).resolve().parents[1] / "tools"
            if str(tools_dir) not in sys.path:
                sys.path.insert(0, str(tools_dir))
            from build_vision_geometry import build_geometry
            library = build_geometry()
        self.library_path = Path(library)
        self._lib = ctypes.CDLL(str(self.library_path))
        ptr = ctypes.POINTER(ctypes.c_double)
        self._lib.gepard_pixel_to_ground.argtypes = [ptr, ptr, ptr, ptr, ptr,
                                                     ctypes.c_double, ctypes.c_double, ptr]
        self._lib.gepard_pixel_to_ground.restype = ctypes.c_int
        self._lib.gepard_ground_to_pixel.argtypes = [ptr, ptr, ptr, ptr, ptr,
                                                     ctypes.c_double, ctypes.c_double, ptr]
        self._lib.gepard_ground_to_pixel.restype = ctypes.c_int
        self._lib.gepard_offset_ne.argtypes = [ctypes.c_double] * 4 + [ptr]
        self._lib.gepard_offset_ne.restype = ctypes.c_int

    @staticmethod
    def _array(values):
        return (ctypes.c_double * len(values))(*values)

    def _arguments(self, pose):
        return (self._array(self.calibration.intrinsics),
                self._array(pose.quaternion_wxyz),
                self._array(self.calibration.boresight_rpy_deg),
                self._array(self.calibration.offset_frd_m),
                self._array((pose.north_m, pose.east_m, pose.altitude_agl_m)))

    def project(self, u: float, v: float, pose: DronePose, surface_height_m: float = 0) -> GroundPoint:
        """Project a measured contact pixel; reject rays that miss the ground."""
        if not math.isfinite(u) or not math.isfinite(v):
            raise GeolocationError("nonfinite_pixel")
        if not 0 <= u < self.calibration.width or not 0 <= v < self.calibration.height:
            raise GeolocationError("pixel_outside_image")
        if not math.isfinite(surface_height_m):
            raise GeolocationError("invalid_surface_height")
        plane_pose = replace(pose, altitude_agl_m=pose.altitude_agl_m-surface_height_m)
        out = self._array((0, 0, 0))
        code = self._lib.gepard_pixel_to_ground(*self._arguments(plane_pose), u, v, out)
        if code != 0:
            reasons = {1: "no_altitude", 2: "above_horizon", 3: "ray_did_not_converge"}
            raise GeolocationError(reasons.get(code, "invalid_geometry"))
        if not all(math.isfinite(value) for value in out):
            raise GeolocationError("nonfinite_ground_point")
        if math.hypot(out[0] - pose.north_m, out[1] - pose.east_m) > self.calibration.max_ground_range_m:
            raise GeolocationError("ground_range_exceeded")
        return GroundPoint(*out)

    def project_bbox(self, bbox_xyxy, pose: DronePose) -> GroundPoint:
        """Use bbox bottom-center as a flat-ground vehicle contact estimate.

        A box cut off at the image bottom has no observed contact point and is
        rejected. Detection accuracy/occlusion must be gated by the caller.
        """
        if len(bbox_xyxy) != 4 or not all(math.isfinite(v) for v in bbox_xyxy):
            raise GeolocationError("invalid_bbox")
        x1, y1, x2, y2 = bbox_xyxy
        if not 0 <= x1 < x2 <= self.calibration.width or not 0 <= y1 < y2 < self.calibration.height - 1:
            raise GeolocationError("invalid_or_truncated_bbox")
        return self.project((x1 + x2) / 2, y2, pose)

    def pixel_for_ground(self, north_m: float, east_m: float,
                         pose: DronePose) -> tuple[float, float]:
        """Forward projection for calibration tests, never a target detector."""
        if not all(math.isfinite(v) for v in (north_m, east_m)):
            raise GeolocationError("nonfinite_ground_point")
        out = self._array((0, 0))
        code = self._lib.gepard_ground_to_pixel(*self._arguments(pose), north_m, east_m, out)
        if code:
            raise GeolocationError("ground_point_behind_camera")
        return out[0], out[1]

    def geodetic(self, point: GroundPoint, origin_lat: float = 50.0,
                 origin_lon: float = 19.0) -> tuple[float, float]:
        """Local N/E → latitude/longitude through Gepard geo::offsetNE."""
        if not all(math.isfinite(v) for v in (origin_lat, origin_lon, point.north_m, point.east_m)):
            raise GeolocationError("nonfinite_geodetic_input")
        if not -90 <= origin_lat <= 90 or not -180 <= origin_lon <= 180:
            raise GeolocationError("invalid_geodetic_origin")
        out = self._array((0, 0))
        code = self._lib.gepard_offset_ne(origin_lat, origin_lon, point.north_m, point.east_m, out)
        if code:
            raise GeolocationError("geodetic_conversion_failed")
        return out[0], out[1]
