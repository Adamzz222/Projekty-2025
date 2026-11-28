"""OpenCV ArUco observations: explicit ID lock, with no target pose input.

Public implementation: https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html
OpenCV 4.11 is Apache-2.0. No detector implementation is copied here.
"""
from dataclasses import dataclass
import cv2
import numpy as np


@dataclass(frozen=True)
class MarkerObservation:
    marker_id: int
    corners: np.ndarray
    center: tuple[float, float]
    min_edge_px: float


class ArucoDetector:
    def __init__(self, marker_id=0, dictionary="DICT_5X5_1000", min_edge_px=12):
        if dictionary not in ("DICT_5X5_50", "DICT_5X5_100", "DICT_5X5_250", "DICT_5X5_1000"):
            raise ValueError("Unsupported marker dictionary")
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        if not isinstance(marker_id, int) or not 0 <= marker_id < len(self.dictionary.bytesList):
            raise ValueError("Marker ID outside dictionary")
        self.marker_id = marker_id
        self.min_edge_px = min_edge_px
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        parameters.cornerRefinementWinSize = 3
        parameters.adaptiveThreshWinSizeMax = 33
        parameters.minMarkerPerimeterRate = .015
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, parameters)
        self.last_reason = "NO_FRAME"

    def detect(self, rgb):
        if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
            raise ValueError("Expected uint8 RGB image")
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        corners, ids, rejected = self.detector.detectMarkers(gray)
        selected = [] if ids is None else [corners[i].reshape(4, 2) for i, value in enumerate(ids.ravel())
                                           if int(value) == self.marker_id]
        if not selected:
            # A second decoding attempt on the SAME exposure reduces single-frame
            # misses from noise at small bit edges. Never carry old detections forward.
            corners, ids, rejected_blur = self.detector.detectMarkers(cv2.GaussianBlur(gray, (3, 3), .5))
            rejected = list(rejected) + list(rejected_blur)
            selected = [] if ids is None else [corners[i].reshape(4, 2) for i, value in enumerate(ids.ravel())
                                               if int(value) == self.marker_id]
        if not selected:
            # Decode small candidate quads at 3x scale. Coordinates are converted
            # back to sensor pixels; interpolation adds no optical resolution.
            # Candidates and pixels come only from this exposure, never a route
            # or cached target. Retain full-frame identity checks above.
            tried = []
            for quad in rejected:
                points = quad.reshape(4, 2)
                edge = float(np.min(np.linalg.norm(points-np.roll(points, 1, axis=0), axis=1)))
                center = points.mean(axis=0)
                if not self.min_edge_px <= edge <= 60 or any(np.linalg.norm(center-p) < 4 for p in tried):
                    continue
                tried.append(center)
                if len(tried) > 32:
                    break
                low = np.maximum(np.floor(points.min(axis=0)).astype(int)-8, 0)
                high = np.minimum(np.ceil(points.max(axis=0)).astype(int)+9, (gray.shape[1], gray.shape[0]))
                crop = gray[low[1]:high[1], low[0]:high[0]]
                enlarged = cv2.resize(crop, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
                local_corners, local_ids, _ = self.detector.detectMarkers(enlarged)
                if local_ids is not None:
                    for index, identity in enumerate(local_ids.ravel()):
                        if int(identity) == self.marker_id:
                            restored = (local_corners[index].reshape(4, 2)+.5)/3-.5+low
                            if not any(np.linalg.norm(restored.mean(axis=0)-p.mean(axis=0)) < 4 for p in selected):
                                selected.append(restored)
        if len(selected) != 1:
            self.last_reason = "AMBIGUOUS_ID" if len(selected) > 1 else "MARKER_LOST"
            return None
        points = selected[0]
        edge = float(np.min(np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1)))
        if edge < self.min_edge_px:
            self.last_reason = "MARKER_TOO_SMALL"
            return None
        # Projective center is the intersection of diagonals, not the mean of
        # corners (which is biased under perspective).
        lines = [np.cross(np.r_[points[a], 1.0], np.r_[points[b], 1.0]) for a, b in ((0, 2), (1, 3))]
        intersection = np.cross(*lines)
        if abs(intersection[2]) < 1e-9:
            self.last_reason = "DEGENERATE_MARKER"
            return None
        center = tuple(float(v) for v in intersection[:2] / intersection[2])
        self.last_reason = "OBSERVED"
        return MarkerObservation(self.marker_id, points.copy(), center, edge)


def marker_image(marker_id=0, size=700, dictionary="DICT_5X5_1000"):
    return cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)), marker_id, size)
