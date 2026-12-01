"""Marker mapping, deadband, slew, and a synthetic ArUco detection. No motors."""

import cv2
import numpy as np

from sorter.aruco import ALPHA, MARKER_SIZE_M, ArucoTracker, ema
from sorter.camera import default_camera_matrix, load_intrinsics
from sorter.workspace import (
    DEADBAND_M,
    MAX_SPEED_M_S,
    WorkspaceBounds,
    apply_deadband,
    camera_to_robot,
    is_stale,
    limit_slew,
)

SCALES = dict(scale_forward=0.5, scale_lateral=0.5, scale_vertical=0.5)
OFFSET = dict(offset_x=0.20, offset_y=0.0, offset_z=0.10)


def test_camera_axes_map_onto_the_robot_base():
    forward = camera_to_robot(0.0, 0.0, 0.60, reference_z=0.50, **SCALES, **OFFSET)
    right = camera_to_robot(0.10, 0.0, 0.50, reference_z=0.50, **SCALES, **OFFSET)
    down = camera_to_robot(0.0, 0.10, 0.50, reference_z=0.50, **SCALES, **OFFSET)

    assert forward == (0.25, 0.0, 0.10)
    assert right[1] == -0.05
    assert down[2] == 0.05


def test_camera_to_robot_clamps_with_the_measured_box():
    bounds = WorkspaceBounds(0.0, 0.2, -0.1, 0.1, 0.0, 0.1)
    x, y, z = camera_to_robot(
        0.0, 0.0, 2.0, reference_z=0.0, bounds=bounds, scale_forward=1.0, scale_lateral=1.0, scale_vertical=1.0,
        offset_x=0.0, offset_y=0.0, offset_z=0.0,
    )
    assert (x, y, z) == (0.2, 0.0, 0.0)


def test_deadband_ignores_a_move_under_5_mm():
    held = np.array([0.2, 0.0, 0.1])
    nudged = held + np.array([DEADBAND_M * 0.5, 0.0, 0.0])
    np.testing.assert_allclose(apply_deadband(held, nudged), held)
    stepped = held + np.array([0.02, 0.0, 0.0])
    np.testing.assert_allclose(apply_deadband(held, stepped), stepped)


def test_slew_limits_speed_to_5_cm_per_second():
    current = np.zeros(3)
    target = np.array([0.10, 0.0, 0.0])
    moved = limit_slew(current, target, dt_s=0.1)
    np.testing.assert_allclose(moved, [MAX_SPEED_M_S * 0.1, 0.0, 0.0])


def test_stale_after_0_3_seconds():
    assert is_stale(0.3) is False
    assert is_stale(0.31) is True


def test_ema_starts_at_the_sample_then_blends():
    first = ema(None, [1.0, 2.0, 3.0])
    second = ema(first, [1.0, 2.0, 7.0])
    np.testing.assert_allclose(first, [1.0, 2.0, 3.0])
    np.testing.assert_allclose(second[2], ALPHA * 7.0 + (1.0 - ALPHA) * 3.0)


def test_load_intrinsics_uses_the_640_placeholder():
    matrix, dist, width, height = load_intrinsics("config/camera_intrinsics.yaml")
    np.testing.assert_allclose(matrix, default_camera_matrix())
    assert dist.shape == (5, 1)
    assert (width, height) == (640, 480)


def test_synthetic_marker_is_detected_in_metres():
    matrix = default_camera_matrix()
    dist = np.zeros((5, 1))
    tracker = ArucoTracker(matrix, dist, marker_size_m=MARKER_SIZE_M)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = cv2.aruco.generateImageMarker(dictionary, 0, 200)
    frame = np.full((480, 640, 3), 255, dtype=np.uint8)
    frame[140:340, 220:420] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)

    detected = tracker.detect(frame)
    assert detected is not None
    _rvec, tvec = detected
    expected_z = 640.0 * MARKER_SIZE_M / 200.0
    assert abs(float(tvec[2]) - expected_z) < 0.02
    assert abs(float(tvec[2])) < 2.0
