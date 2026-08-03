"""
path_planner.py
Lightweight lookahead-point planner: blends primary and secondary gate
positions into a single steering target.

FIX: previously stopped blending toward the secondary inside 3.8m,
snapping the aim point back to pure primary-centre right at the doorstep.
That erased any entry-angle shaping exactly when it mattered, producing
a shallow, square-on pass that left no angle to carry into the next gate.
Blending now continues almost to the gate itself (CLOSE_CUTOFF_M), and
starts earlier / more strongly (larger blend_start_m), so the drone is
already angled toward the next gate well before crossing this one --
enter wide, exit toward where you're going next.
"""

from dataclasses import dataclass
from typing import Optional
import numpy as np

from messages import GatePose


@dataclass
class PathTarget:
    position: np.ndarray
    distance: float
    blend_weight: float


class LookaheadPlanner:
    """Blends the steering target from primary toward secondary as
    primary distance shrinks, holding the blend almost to the gate."""

    # Below this distance we finally commit to pure primary-centre --
    # kept small and separate from the controller's own COMMIT_STEER_M so
    # the entry angle is set well before commit-through takes over.
    CLOSE_CUTOFF_M = 1.2

    def __init__(self, blend_start_m: float = 16.0):
        self.blend_start_m = blend_start_m

    def plan(self, primary: Optional[GatePose], secondary: Optional[GatePose]) -> Optional[PathTarget]:
        if primary is None:
            return None

        if secondary is None or primary.distance < self.CLOSE_CUTOFF_M:
            return PathTarget(position=primary.position, distance=primary.distance, blend_weight=0.0)

        dist = max(primary.distance, 0.5)
        w = float(np.clip(1.0 - dist / self.blend_start_m, 0.0, 1.0))

        blended = (1.0 - w) * primary.position + w * secondary.position
        blended_dist = float(np.linalg.norm(blended))

        return PathTarget(position=blended, distance=blended_dist, blend_weight=w)