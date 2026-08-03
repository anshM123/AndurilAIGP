"""
messages.py
-----------
Core data structures for the Anduril AI Grand Prix autonomy stack.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, List
import time
import numpy as np


def now() -> float:
    """High-resolution monotonic timestamp in seconds."""
    return time.perf_counter()


@dataclass
class CameraFrame:
    """Single camera image with metadata."""
    timestamp: float
    image: np.ndarray                   # HxWxC uint8 BGR
    frame_id: int = 0
    exposure_us: Optional[float] = None


@dataclass
class ImuMeasurement:
    """Single IMU sample."""
    timestamp: float
    angular_velocity: np.ndarray        # rad/s, shape (3,)
    linear_acceleration: np.ndarray     # m/s^2, shape (3,)
    temperature: Optional[float] = None


@dataclass
class BatteryStatus:
    timestamp: float
    voltage: float
    current: Optional[float] = None
    percentage: Optional[float] = None
    remaining_mah: Optional[float] = None


@dataclass
class ControlCommand:
    """
    High-level command sent to the flight controller.
    body_rates = [roll_rate, pitch_rate, yaw_rate] in rad/s
    thrust = collective thrust (normalized 0-1 or Newtons - match your platform)
    """
    timestamp: float
    body_rates: np.ndarray = field(default_factory=lambda: np.zeros(3))
    thrust: float = 0.0
    sequence: int = 0
    source: str = "main"


@dataclass
class GateDetection:
    """2D detection of a single gate in the image."""
    timestamp: float
    corners: np.ndarray                 # (4, 2) float32 - ordered TL, TR, BR, BL
    center: np.ndarray                  # (2,)
    area: float
    confidence: float
    gate_id: Optional[str] = None


@dataclass
class GatePose:
    """
    3D pose of a gate relative to the camera (from PnP).
    position is in the camera optical frame:
      X right, Y down, Z forward (OpenCV convention)
    """
    timestamp: float
    position: np.ndarray                # (3,) meters
    rvec: np.ndarray                    # (3,) rotation vector
    rotation_matrix: np.ndarray         # (3, 3)
    corners_2d: np.ndarray              # (4, 2) original image points
    confidence: float
    distance: float                     # Euclidean distance to gate center
    gate_id: Optional[str] = None
    line_hits: int = 0                  # cyan racing-line pixels in the ring
                                        # around this gate's bbox (0 = the
                                        # path does not pass through it)


@dataclass
class VehicleState:
    """Full estimated state (for later full VIO + map)."""
    timestamp: float
    position: np.ndarray
    velocity: np.ndarray
    orientation: np.ndarray
    angular_velocity: np.ndarray


@dataclass
class LineProfile:
    """Multi-row sampling of the rendered guide line -- unlike a single
    TrackLineReading (one row, one offset), this gives real curvature
    information: where the line is RIGHT NOW (near) vs. where it's
    HEADING (far). That's what makes genuine lookahead/anticipatory
    steering possible, instead of only reacting to the current offset."""
    near_offset: float | None    # offset at the closest sampled row, or None if not detected
    near_px: int
    mid_offset: float | None
    mid_px: int
    far_offset: float | None     # offset at the farthest sampled row -- the lookahead signal
    far_px: int

    @property
    def confident(self) -> bool:
        """Require cross-row consistency, not just a single good row.
        Confirmed in real flight logs: the near row alone flip-flopped
        between present/absent even when mid/far rows still clearly saw
        the line, causing rapid thrashing between line-primary and
        gate-fallback steering. Now requires near AND (mid present, OR
        far present with the same sign as near) before trusting the
        profile at all."""
        if self.near_offset is None or self.near_px < 15:
            return False
        mid_ok = self.mid_offset is not None and self.mid_px >= 15
        far_ok = (self.far_offset is not None and self.far_px >= 15
                  and (self.near_offset * self.far_offset) >= 0)
        return mid_ok or far_ok


@dataclass
class TrackLineReading:
    """A reading of the simulator's own rendered guide line, detected
    directly in the camera image via color thresholding -- NOT derived
    from gate positions or any world-frame estimate. This stack has no
    localization (no VIO), so this is the only way to track the actual
    reference line: find it in pixels, not in a coordinate system we
    don't have."""
    lateral_offset: float   # -1..1, 0 = line centered in frame, +right/-left
    heading_hint: float     # rough local slope of the line, same sign convention
    pixel_count: int        # diagnostic: how many line pixels were found
    row_used: int            # diagnostic: which image row the reading came from


@dataclass
class TimingStats:
    camera_to_command_ms: float = 0.0
    loop_rate_hz: float = 0.0
    last_camera_age_ms: float = 0.0
    last_imu_age_ms: float = 0.0
    dropped_frames: int = 0