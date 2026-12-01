"""Follow a hand-held DICT_4X4_50 marker with the follower gripper.

The camera may face you for this step. Move it back to the fixed mount before
step 1b. Run from anywhere, with the follower powered and a hand near the plug.
Nothing moves until you press Enter.
"""

from __future__ import annotations

import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.chdir(ROOT)

import cv2
import numpy as np

from sorter.aruco import MARKER_SIZE_M, ArucoTracker
from sorter.arm import Arm
from sorter.camera import load_intrinsics
from sorter.workspace import STALE_S, apply_deadband, camera_to_robot, is_stale, limit_slew

CAMERA = os.environ.get(
    "CAMERA_DEV",
    "/dev/v4l/by-id/usb-046d_Logitech_Webcam_C930e_C88D48BE-video-index0",
)
SCALE = 0.5
WINDOW = "Marker follow"


def _fmt(xyz) -> str:
    return f"x={xyz[0] * 1000:7.1f}  y={xyz[1] * 1000:7.1f}  z={xyz[2] * 1000:7.1f} mm"


def main() -> None:
    port = os.environ.get("FOLLOWER")
    if not port:
        sys.exit("FOLLOWER is not set. Export it, for example: export FOLLOWER=/dev/so101_follower")

    matrix, dist, width, height = load_intrinsics()
    tracker = ArucoTracker(matrix, dist, marker_size_m=MARKER_SIZE_M)
    capture = cv2.VideoCapture(CAMERA)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if not capture.isOpened():
        sys.exit(f"Camera not found at {CAMERA}. Plug in the C930e and open the privacy shutter.")

    arm = Arm(port)
    latched = False
    reference = None
    origin = None
    commanded = None
    orientation = None
    last_seen = None
    previous_tick = None
    samples = []
    try:
        arm.connect()
        print(f"Marker {MARKER_SIZE_M * 1000:.0f} mm, scale {SCALE}, deadband 5 mm, speed limit 5 cm/s.")
        print("Show marker ID 0. Press Enter to latch and follow.")
        print("When the gripper has stopped, press space to log that position. Five logs, then q.")
        input()
        while True:
            ok, frame = capture.read()
            if not ok:
                continue
            now = time.monotonic()
            detected = tracker.detect(frame)
            raw = None
            if detected is not None:
                _rvec, tvec = detected
                last_seen = now
                cv2.putText(
                    frame,
                    f"z={tvec[2] * 1000:.0f} mm",
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 255, 0),
                    2,
                )
                if not latched:
                    pose = arm.ee_pose()
                    reference = tvec.copy()
                    origin = np.array(pose[:3, 3], dtype=float)
                    commanded = origin.copy()
                    orientation = np.array(pose[:3, :3], dtype=float).copy()
                    latched = True
                    print(f"Latched marker {_fmt(reference)}")
                    print(f"Latched gripper {_fmt(origin)}")
                else:
                    raw = np.array(
                        camera_to_robot(
                            float(tvec[0]),
                            float(tvec[1]),
                            float(tvec[2]),
                            scale_forward=SCALE,
                            scale_lateral=SCALE,
                            scale_vertical=SCALE,
                            reference_x=float(reference[0]),
                            reference_y=float(reference[1]),
                            reference_z=float(reference[2]),
                            offset_x=float(origin[0]),
                            offset_y=float(origin[1]),
                            offset_z=float(origin[2]),
                            bounds=arm.bounds,
                        ),
                        dtype=float,
                    )
            cv2.imshow(WINDOW, frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" ") and latched and commanded is not None:
                actual = np.array(arm.ee_pose()[:3, 3], dtype=float)
                error_mm = float(np.linalg.norm(actual - commanded) * 1000.0)
                samples.append(error_mm)
                print(f"  {len(samples)}  commanded {_fmt(commanded)}")
                print(f"     gripper   {_fmt(actual)}   error {error_mm:.1f} mm")
            if not latched or raw is None or is_stale(now - last_seen, STALE_S):
                previous_tick = now
                continue
            dt = 0.0 if previous_tick is None else now - previous_tick
            previous_tick = now
            target = limit_slew(commanded, apply_deadband(commanded, raw), dt)
            if not np.allclose(target, commanded):
                arm.step_toward(target, orientation=orientation)
                commanded = np.asarray(target, dtype=float)
        if samples:
            print(f"Mean error {np.mean(samples):.1f} mm, max {np.max(samples):.1f} mm, over {len(samples)} positions.")
    finally:
        capture.release()
        cv2.destroyAllWindows()
        if arm.robot.is_connected:
            arm.disconnect()


if __name__ == "__main__":
    main()
