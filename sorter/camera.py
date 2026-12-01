"""Camera intrinsics and pixel-to-base projection.

Ported from aruco-panda-servo-teleop camera_calibration.py.
Until step 1b, a missing file falls back to focal length = image width at 640x480.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml

DEFAULT_IMAGE_WIDTH = 640
DEFAULT_IMAGE_HEIGHT = 480
DEFAULT_DIST_COEFFS = np.zeros((5, 1), dtype=np.float64)


def default_camera_matrix(width: int = DEFAULT_IMAGE_WIDTH, height: int = DEFAULT_IMAGE_HEIGHT) -> np.ndarray:
    """Pinhole guess: focal length equals the image width, principal point at the centre."""
    focal = float(width)
    return np.array(
        [
            [focal, 0.0, width / 2.0],
            [0.0, focal, height / 2.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def _matrix_from_yaml(data: dict) -> np.ndarray:
    return np.array(data["data"], dtype=np.float64).reshape(int(data["rows"]), int(data["cols"]))


def load_intrinsics(path: str = "config/camera_intrinsics.yaml"):
    """Return camera matrix, distortion coefficients, width, and height."""
    calibration_path = Path(path)
    if not calibration_path.is_file():
        return (
            default_camera_matrix(),
            DEFAULT_DIST_COEFFS.copy(),
            DEFAULT_IMAGE_WIDTH,
            DEFAULT_IMAGE_HEIGHT,
        )

    with calibration_path.open(encoding="utf-8") as handle:
        payload = yaml.safe_load(handle)

    camera_matrix = _matrix_from_yaml(payload["camera_matrix"])
    distortion = payload["distortion_coefficients"]
    dist_coeffs = np.array(distortion["data"], dtype=np.float64).reshape(-1, 1)
    width = int(payload.get("image_width", DEFAULT_IMAGE_WIDTH))
    height = int(payload.get("image_height", DEFAULT_IMAGE_HEIGHT))
    return camera_matrix, dist_coeffs, width, height


def pixel_to_base(u, v, z_plane):
    raise NotImplementedError("pixel_to_base is not implemented")
