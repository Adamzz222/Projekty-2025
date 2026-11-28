"""Metric ArUco landing observations, without GPS or target/world poses.

The board frame has x towards the printed right, y towards the printed top,
and z out of the printed face. Every marker has the same printed orientation.
OpenCV's optical frame is right/down/forward; outputs are camera-origin vectors
rotated into vehicle forward/right/down. The camera lever arm is NOT included
in ``position_body_m``: ArduPilot applies PLND_CAM_POS_* separately.

IPPE square ordering and multiple-solution handling follow OpenCV's API:
https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html
The supplied simulation camera calibration is an ideal rectified pinhole,
not a measured calibration of an AR0234 lens.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from numbers import Integral
import time

import cv2
import numpy as np

from gepard_vision.geolocation import CameraCalibration


@dataclass(frozen=True)
class MarkerSpec:
    marker_id: int
    code_size_m: float
    center_xy_m: tuple[float, float] = (0.0, 0.0)

    def __post_init__(self):
        if isinstance(self.marker_id, bool) or not isinstance(self.marker_id, Integral) or self.marker_id < 0:
            raise ValueError("Marker ID must be a nonnegative integer")
        if not math.isfinite(self.code_size_m) or self.code_size_m <= 0:
            raise ValueError("Code size must be positive metres")
        if len(self.center_xy_m) != 2 or not all(math.isfinite(v) for v in self.center_xy_m):
            raise ValueError("Marker center must contain two finite metres")

    @property
    def object_corners(self):
        """Marker-local corners in IPPE_SQUARE's required TL,TR,BR,BL order."""
        h = self.code_size_m / 2
        return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


# Landing uses one 64 cm code centered on an 80 cm white board. Additional
# markers remain an explicit caller option, never an implicit close-up aid.
DEFAULT_MARKERS = (MarkerSpec(0, .64),)


@dataclass(frozen=True)
class LandingObservation:
    capture_mono_ns: int
    marker_id: int
    position_body_m: tuple[float, float, float]
    body_origin_position_m: tuple[float, float, float]
    position_camera_m: tuple[float, float, float]
    reprojection_error_px: float
    min_edge_px: float
    corners: np.ndarray
    image_bounds_norm: tuple[float, float, float, float]

    @property
    def distance_m(self):
        return math.sqrt(sum(v * v for v in self.position_body_m))

    @property
    def image_margin_fraction(self):
        """Smallest border clearance as a fraction of that image dimension."""
        xmin, ymin, xmax, ymax = self.image_bounds_norm
        return min(xmin, ymin, 1-xmax, 1-ymax)


class RelativeLandingVision:
    """Decode one fresh exposure and estimate the common board center.

    ``pose_from_corners`` accepts already decoded marker corners for another
    image adapter or deterministic tests. Neither method uses previous target
    positions, world coordinates, own GPS, or simulated platform coordinates.
    ``last_reason`` explains why the latest exposure did not produce a fix.
    """

    def __init__(self, camera: CameraCalibration, markers=DEFAULT_MARKERS,
                 dictionary="DICT_5X5_1000", max_frame_age_s=.25,
                 min_edge_px=12.0, max_reprojection_error_px=1.5,
                 min_depth_m=.05, max_depth_m=80.0,
                 distortion_coefficients=None):
        if dictionary not in ("DICT_5X5_50", "DICT_5X5_100", "DICT_5X5_250", "DICT_5X5_1000"):
            raise ValueError("Unsupported marker dictionary")
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        specs = tuple(markers)
        if not specs or any(not isinstance(s, MarkerSpec) for s in specs):
            raise ValueError("At least one MarkerSpec is required")
        self.markers = {s.marker_id: s for s in specs}
        if len(self.markers) != len(specs) or max(self.markers) >= len(self.dictionary.bytesList):
            raise ValueError("Marker IDs must be unique and inside the dictionary")
        values = (max_frame_age_s, min_edge_px, max_reprojection_error_px, min_depth_m, max_depth_m)
        if not all(math.isfinite(v) and v > 0 for v in values) or min_depth_m >= max_depth_m:
            raise ValueError("Invalid observation gate")
        self.camera = camera
        self.max_frame_age_ns = int(max_frame_age_s * 1e9)
        self.min_edge_px = min_edge_px
        self.max_reprojection_error_px = max_reprojection_error_px
        self.min_depth_m = min_depth_m
        self.max_depth_m = max_depth_m
        fx, fy, cx, cy = camera.intrinsics
        self.camera_matrix = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
        self.distortion = np.zeros(5) if distortion_coefficients is None else np.asarray(distortion_coefficients, dtype=np.float64).reshape(-1)
        if self.distortion.size not in (4, 5, 8, 12, 14) or not np.isfinite(self.distortion).all():
            raise ValueError("Invalid OpenCV distortion coefficients")
        s, c = math.sin(camera.pitch_down_rad), math.cos(camera.pitch_down_rad)
        self.camera_to_body = np.array([[0, -s, c], [1, 0, 0], [0, c, s]], dtype=np.float64)
        modern = hasattr(cv2.aruco, "ArucoDetector")
        params = cv2.aruco.DetectorParameters() if modern else cv2.aruco.DetectorParameters_create()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 3
        params.adaptiveThreshWinSizeMax = 33
        params.minMarkerPerimeterRate = .015
        if modern:
            self._detect_markers = cv2.aruco.ArucoDetector(self.dictionary, params).detectMarkers
        else:
            # OpenCV 4.6 from Raspberry Pi OS Bookworm exposes the free function.
            self._detect_markers = lambda gray: cv2.aruco.detectMarkers(gray, self.dictionary, parameters=params)
        self.last_reason = "NO_FRAME"

    def _fresh(self, capture_ns, now_ns):
        if any(isinstance(v, bool) or not isinstance(v, Integral) or v < 0 for v in (capture_ns, now_ns)):
            raise ValueError("Capture and current timestamps must be nonnegative monotonic nanoseconds")
        if capture_ns > now_ns:
            self.last_reason = "FUTURE_FRAME"
            return False
        if now_ns - capture_ns > self.max_frame_age_ns:
            self.last_reason = "STALE_FRAME"
            return False
        return True

    def pose_from_corners(self, marker_id, corners, capture_ns, now_ns=None):
        """Pose from decoded TL,TR,BR,BL sensor-pixel corners; no image resize."""
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        if not self._fresh(capture_ns, now_ns):
            return None
        if marker_id not in self.markers:
            self.last_reason = "WRONG_ID"
            return None
        points = np.asarray(corners, dtype=np.float64)
        if points.shape != (4, 2) or not np.isfinite(points).all():
            self.last_reason = "INVALID_CORNERS"
            return None
        if np.any(points < 0) or np.any(points >= (self.camera.width, self.camera.height)):
            self.last_reason = "CLIPPED_MARKER"
            return None
        contour = points.astype(np.float32)
        if not cv2.isContourConvex(contour) or cv2.contourArea(contour, oriented=True) <= 0:
            self.last_reason = "DEGENERATE_MARKER"
            return None
        edge = float(np.min(np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1)))
        if edge < self.min_edge_px:
            self.last_reason = "MARKER_TOO_SMALL"
            return None
        spec = self.markers[marker_id]
        try:
            result = cv2.solvePnPGeneric(spec.object_corners, points, self.camera_matrix,
                                         self.distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error:
            self.last_reason = "PNP_FAILED"
            return None
        hypotheses = list(zip(result[1], result[2]))
        # OpenCV 4.11 IPPE degenerates for some exactly front-facing planes:
        # only one result can be NaN, or both finite results can be wrong. Add
        # an independent fresh planar initialization, rather than reusing a
        # previous pose or trusting IPPE merely because a result is finite.
        # Every hypothesis still passes the same physical/reprojection gates.
        try:
            ok, r, t = cv2.solvePnP(spec.object_corners, points, self.camera_matrix,
                                   self.distortion, flags=cv2.SOLVEPNP_ITERATIVE)
            if ok:
                hypotheses.append((r, t))
        except cv2.error:
            pass  # Valid IPPE hypotheses remain independently usable.
        candidates = []
        for rvec, tvec in hypotheses:
            if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
                continue
            rotation, _ = cv2.Rodrigues(rvec)
            tvec = tvec.reshape(3)
            corners_camera = (rotation @ spec.object_corners.T).T + tvec
            center = tvec - rotation @ np.array([*spec.center_xy_m, 0.0])
            # All four corners and the requested board center must be in front;
            # the visible printed face must point towards the camera.
            if (np.any(corners_camera[:, 2] < self.min_depth_m)
                    or not self.min_depth_m <= center[2] <= self.max_depth_m
                    or np.dot(rotation[:, 2], tvec) >= 0):
                continue
            projected, _ = cv2.projectPoints(spec.object_corners, rvec, tvec,
                                            self.camera_matrix, self.distortion)
            rms = float(np.sqrt(np.mean(np.sum((projected.reshape(4, 2) - points) ** 2, axis=1))))
            if math.isfinite(rms) and rms <= self.max_reprojection_error_px:
                candidates.append((rms, center))
        if not candidates:
            self.last_reason = "POSE_REJECTED"
            return None
        candidates.sort(key=lambda value: value[0])
        error, center = candidates[0]
        # A small off-center marker can have two nearly equivalent planar poses
        # but different inferred board centers. Reject material ambiguity instead
        # of selecting a random side of the pad. No temporal target truth is used.
        for other_error, other_center in candidates[1:]:
            if error > 1e-5 and other_error <= error + .15 and np.linalg.norm(other_center - center) > .15:
                self.last_reason = "AMBIGUOUS_POSE"
                return None
        body = self.camera_to_body @ center
        body_origin = body + np.asarray(self.camera.offset_frd_m)
        saved_corners = points.copy()
        saved_corners.setflags(write=False)
        # Bounds come from measured sensor corners, before display resizing or
        # overlays. They describe visibility only; flight acquisition is the
        # supervisor's decision and must not change this detector's result.
        low = points.min(axis=0) / (self.camera.width, self.camera.height)
        high = points.max(axis=0) / (self.camera.width, self.camera.height)
        bounds = tuple(float(v) for v in (*low, *high))
        self.last_reason = "OBSERVED"
        return LandingObservation(int(capture_ns), int(marker_id), tuple(body), tuple(body_origin),
                                  tuple(center), error, edge, saved_corners, bounds)

    def _decode(self, gray):
        """Decode the configured marker IDs from this exposure."""
        selected = {}
        rejected = []
        for view in (gray, cv2.GaussianBlur(gray, (3, 3), .5)):
            corners, ids, rejects = self._detect_markers(view)
            rejected.extend(rejects)
            if ids is not None:
                for index, identity in enumerate(ids.ravel()):
                    identity = int(identity)
                    if identity in self.markers:
                        points = corners[index].reshape(4, 2)
                        bucket = selected.setdefault(identity, [])
                        if not any(np.linalg.norm(points.mean(axis=0) - old.mean(axis=0)) < 4 for old in bucket):
                            bucket.append(points)
            if selected:
                break
        if not selected:
            # Same-exposure 3x candidate decoding aids ~20px distant markers.
            # It neither creates optical resolution nor carries old detections.
            tried = []
            for quad in rejected:
                points = quad.reshape(4, 2)
                edge = float(np.min(np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1)))
                center = points.mean(axis=0)
                if not self.min_edge_px <= edge <= 60 or any(np.linalg.norm(center - old) < 4 for old in tried):
                    continue
                tried.append(center)
                if len(tried) > 32:
                    break
                low = np.maximum(np.floor(points.min(axis=0)).astype(int) - 8, 0)
                high = np.minimum(np.ceil(points.max(axis=0)).astype(int) + 9, (gray.shape[1], gray.shape[0]))
                crop = gray[low[1]:high[1], low[0]:high[0]]
                enlarged = cv2.resize(crop, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
                corners, ids, _ = self._detect_markers(enlarged)
                if ids is not None:
                    for index, identity in enumerate(ids.ravel()):
                        identity = int(identity)
                        if identity in self.markers:
                            restored = (corners[index].reshape(4, 2) + .5) / 3 - .5 + low
                            bucket = selected.setdefault(identity, [])
                            if not any(np.linalg.norm(restored.mean(axis=0) - old.mean(axis=0)) < 4 for old in bucket):
                                bucket.append(restored)
        return selected

    def detect(self, rgb, capture_ns, now_ns=None):
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        if not self._fresh(capture_ns, now_ns):
            return None
        if (not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8
                or rgb.shape != (self.camera.height, self.camera.width, 3)):
            raise ValueError("Expected uint8 RGB image matching camera calibration")
        selected = self._decode(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
        if not selected:
            self.last_reason = "MARKER_LOST"
            return None
        if any(len(corners) != 1 for corners in selected.values()):
            self.last_reason = "AMBIGUOUS_ID"
            return None
        if len(selected) > 1:
            # Validate the printed layout jointly, even if the tiny marker's
            # independent planar solution is ambiguous. Otherwise discarding
            # that solution could silently accept a misplaced second marker.
            object_points = np.concatenate([self.markers[i].object_corners
                + np.array([*self.markers[i].center_xy_m, 0.0]) for i in selected])
            image_points = np.concatenate([p[0] for p in selected.values()]).astype(np.float64)
            result = cv2.solvePnPGeneric(object_points, image_points, self.camera_matrix,
                                         self.distortion, flags=cv2.SOLVEPNP_IPPE)
            joint_errors = []
            for r, t in zip(result[1], result[2]):
                projected, _ = cv2.projectPoints(object_points, r, t, self.camera_matrix, self.distortion)
                joint_errors.append(float(np.max(np.linalg.norm(projected.reshape(-1, 2)-image_points, axis=1))))
            if not joint_errors or min(joint_errors) > 4.0:
                self.last_reason = 'INCONSISTENT_BOARD'
                return None
        poses = [self.pose_from_corners(identity, points[0], capture_ns, now_ns)
                 for identity, points in selected.items()]
        poses = [pose for pose in poses if pose is not None]
        if not poses:
            return None
        if len(poses) > 1:
            best_depth = min(p.distance_m for p in poses)
            for first in poses:
                for second in poses:
                    separation = np.linalg.norm(np.asarray(first.position_body_m) - second.position_body_m)
                    if separation > max(.15, .05 * best_depth):
                        self.last_reason = "INCONSISTENT_BOARD"
                        return None
        # More sensor pixels give a stronger estimate. A correctly placed small
        # marker takes over when the large marker is clipped or absent.
        best = max(poses, key=lambda pose: pose.min_edge_px / (1 + pose.reprojection_error_px))
        self.last_reason = "OBSERVED"
        return best
