"""Camera-to-robot delta mapping and workspace clamp.

Ported from aruco-panda-servo-teleop teleop_mapping.camera_to_robot and
workspace_limits.WorkspaceBounds. The Panda clamp used one symmetric sideways
limit. This arm's measured box is not symmetric in Y, so each axis has its own
minimum and maximum from config/workcell.yaml.
"""

from __future__ import annotations

from dataclasses import dataclass, fields

import numpy as np
import yaml


# Guide values for marker following. The Panda bridge used 0.5 s and 0.25 m/s.
DEADBAND_M = 0.005
MAX_SPEED_M_S = 0.05
STALE_S = 0.3


def camera_to_robot(
    raw_x: float,
    raw_y: float,
    raw_z: float,
    *,
    scale_forward: float,
    scale_lateral: float,
    scale_vertical: float,
    reference_x: float = 0.0,
    reference_y: float = 0.0,
    reference_z: float = 0.5,
    offset_x: float,
    offset_y: float,
    offset_z: float,
    bounds: WorkspaceBounds | None = None,
) -> tuple[float, float, float]:
    """Map a camera-frame marker position into the robot base frame.

    Camera optical axes: X right, Y down, Z out of the lens.
    Robot base: X forward, Y left, Z up. The reference is the latched marker
    pose; the offset is the end-effector pose latched at the same moment.
    """
    x = ((raw_z - reference_z) * scale_forward) + offset_x
    y = (-(raw_x - reference_x) * scale_lateral) + offset_y
    z = (-(raw_y - reference_y) * scale_vertical) + offset_z
    if bounds is not None:
        return bounds.confine(x, y, z)
    return (x, y, z)


def apply_deadband(held, target, deadband_m: float = DEADBAND_M) -> np.ndarray:
    """Keep the held point when the new target moved less than deadband_m."""
    held = np.asarray(held, dtype=float)
    target = np.asarray(target, dtype=float)
    if float(np.linalg.norm(target - held)) < deadband_m:
        return held.copy()
    return target.copy()


def limit_slew(current, target, dt_s: float, max_speed_m_s: float = MAX_SPEED_M_S) -> np.ndarray:
    """Move from current toward target by at most max_speed_m_s * dt_s."""
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    if dt_s <= 0:
        return current.copy()
    delta = target - current
    distance = float(np.linalg.norm(delta))
    max_step = max_speed_m_s * float(dt_s)
    if distance <= max_step or distance < 1e-12:
        return target.copy()
    return current + delta * (max_step / distance)


def is_stale(age_s: float, timeout_s: float = STALE_S) -> bool:
    """True when the marker has been missing longer than timeout_s."""
    return float(age_s) > timeout_s


@dataclass(frozen=True)
class WorkspaceBounds:
    """Per-axis box in the robot base frame, in metres."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    def __post_init__(self):
        if self.x_min >= self.x_max or self.y_min >= self.y_max or self.z_min >= self.z_max:
            raise ValueError("each workspace minimum must be below its maximum")

    def confine(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        """Clamp each axis on its own, so a limit on one axis never moves the others."""
        x = max(self.x_min, min(self.x_max, float(x)))
        y = max(self.y_min, min(self.y_max, float(y)))
        z = max(self.z_min, min(self.z_max, float(z)))
        return (x, y, z)

    def clamp(self, xyz) -> np.ndarray:
        return np.array(self.confine(*xyz[:3]), dtype=float)


def load_workspace(path: str = "config/workcell.yaml") -> WorkspaceBounds:
    """Read the measured box from workcell.yaml."""
    with open(path) as fh:
        box = yaml.safe_load(fh)["workspace"]
    return WorkspaceBounds(**{f.name: float(box[f.name]) for f in fields(WorkspaceBounds)})
