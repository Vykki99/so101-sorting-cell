"""ArUco detection, solvePnP, and EMA smoothing.

Ported from opencv-3d-spatial-tracker tracker.py. Corner order, DICT_4X4_50,
SOLVEPNP_IPPE_SQUARE, and ALPHA are unchanged. Positions are in metres.
"""

from __future__ import annotations

import cv2
import numpy as np

ALPHA = 0.25
MARKER_SIZE_M = 0.05


def ema(previous, sample, alpha: float = ALPHA) -> np.ndarray:
    """Exponential moving average. The first sample is returned unchanged."""
    sample = np.asarray(sample, dtype=float)
    if previous is None:
        return sample.copy()
    return alpha * sample + (1.0 - alpha) * np.asarray(previous, dtype=float)


class ArucoTracker:
    def __init__(self, camera_matrix, dist_coeffs, marker_size_m: float = MARKER_SIZE_M, marker_id: int = 0):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        self.camera_matrix = np.asarray(camera_matrix, dtype=np.float64)
        self.dist_coeffs = np.asarray(dist_coeffs, dtype=np.float64)
        self.marker_id = int(marker_id)
        half = float(marker_size_m) / 2.0
        # Same corner order as tracker.py: top-left, top-right, bottom-right, bottom-left.
        self.obj_points = np.array(
            [
                [-half, half, 0.0],
                [half, half, 0.0],
                [half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=np.float32,
        )
        self.smoothed_tvec = None

    def detect(self, frame):
        """Return (rvec, tvec) in metres, or None when marker_id is not visible."""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return None
        for index, marker_id in enumerate(ids.flatten()):
            if int(marker_id) != self.marker_id:
                continue
            image_points = corners[index][0].astype(np.float32)
            success, rvec, tvec = cv2.solvePnP(
                self.obj_points,
                image_points,
                self.camera_matrix,
                self.dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if not success:
                return None
            self.smoothed_tvec = ema(self.smoothed_tvec, np.asarray(tvec, dtype=float).reshape(3))
            return np.asarray(rvec, dtype=float).reshape(3), self.smoothed_tvec.copy()
        return None
