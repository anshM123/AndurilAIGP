"""
estimation.py
Gate estimator with proximity-based track matching and EMA smoothing.

BEARING-CONSISTENCY FIX (this revision): lock-switches and post-search
re-acquisition were vetoed only by DISTANCE ratio (TRACKJUMP_RATIO). A
candidate at a plausible distance but a wildly different bearing (i.e. a
different physical gate down the corridor) sailed through with no
warning printed, and the controller then chased that phantom for many
seconds -- this was the actual cause of the "too fast" / gate-2 misses
in the state-based controller, not a speed or roll gain problem. Now
both distance AND bearing consistency are required to accept a
lock/switch.
"""
from dataclasses import dataclass, field
import numpy as np
import config
from messages import GatePose, ImuMeasurement, now


@dataclass
class SimpleGateEstimator:
    alpha: float = 0.4
    match_radius_px: float = 80.0

    _primary_pose: GatePose | None = field(default=None, init=False)
    _primary_lock_until: float = field(default=0.0, init=False)
    _secondary_pose: GatePose | None = field(default=None, init=False)
    _last_veto_print_t: float = field(default=0.0, init=False)
    _last_primary_bearing: float | None = field(default=None, init=False)
    _prefer_next_after_advance: bool = field(default=False, init=False)

    _secondary_pose_prev: GatePose | None = field(default=None, init=False)
    _post_pass_until: float = field(default=0.0, init=False)
    POST_PASS_DURATION_S = 0.55
    POST_PASS_MAX_DIST_M = 30.0
    CLOSE_PASS_TRIGGER_M = 2.0
    VETO_PRINT_INTERVAL_S = 0.5

    def doorstep_drop(self, hold_s: float = 0.6) -> None:
        """v21: called by main's jump watchdog when the primary's distance
        jumps at close range -- a lock switch to a different object. Drop the
        lock and refuse re-acquisition briefly; commit owns the next 0.6s."""
        self._primary_pose = None
        self._prev_primary_dist = None
        self._suppress_until = now() + hold_s

    def on_gate_advance(self) -> None:
        # keep the secondary's last known image position: it IS the next
        # primary, and the handoff matches against it (see update()).
        self._secondary_pose_prev = self._secondary_pose
        self._primary_pose = None
        self._primary_lock_until = 0.0
        self._secondary_pose = None
        self._prefer_next_after_advance = True
        self._post_pass_until = now() + self.POST_PASS_DURATION_S
        # The next gate may be on the opposite side after a corner.  The
        # previous gate's bearing is not a valid prior across a confirmed
        # pass, so let handoff selection evaluate fresh candidates.
        self._last_primary_bearing = None

    @staticmethod
    def _bearing(p: GatePose) -> float:
        z = max(p.distance, 0.5)
        return float(p.position[0] / z)

    def _bearing_consistent(self, cand: GatePose) -> bool:
        """Reject a candidate whose bearing is wildly inconsistent with
        where we were last actually looking. Fails OPEN (returns True)
        when we have no prior bearing to check against -- e.g. right
        after a gate advance with no search history -- because refusing
        every acquisition forever would be worse than one bad one."""
        if self._last_primary_bearing is None:
            return True
        cand_b = self._bearing(cand)
        return abs(cand_b - self._last_primary_bearing) < config.BEARING_JUMP_MAX

    def update(self, poses: list[GatePose], imu: ImuMeasurement | None = None) -> GatePose | None:
        if now() < getattr(self, '_suppress_until', 0.0):
            # doorstep drop in effect: report no primary so the controller's
            # commit carries us through the gate we were aligned on, and the
            # far object that stole the lock cannot instantly re-steal it.
            self._primary_pose = None
            return None
        if not poses:
            self._secondary_pose = None
            return None

        t = now()

        if self._primary_pose is not None and self._primary_pose.distance < self.CLOSE_PASS_TRIGGER_M:
            self._post_pass_until = t + self.POST_PASS_DURATION_S

        in_post_pass = t < self._post_pass_until
        if in_post_pass:
            poses = [p for p in poses if p.distance <= self.POST_PASS_MAX_DIST_M]
            if not poses:
                self._secondary_pose = None
                return None

        if self._primary_pose is not None and t < self._primary_lock_until:
            in_commit = self._primary_pose.distance < config.COMMIT_RANGE_M

            radius = self.match_radius_px * (2.0 if in_commit else 1.0)
            prev_c = self._primary_pose.corners_2d.mean(axis=0)
            dists = [np.linalg.norm(p.corners_2d.mean(axis=0) - prev_c) for p in poses]
            best_i = int(np.argmin(dists))

            if dists[best_i] < radius:
                match = poses[best_i]

                if not in_commit:
                    candidate_scores = [self._base_score(p) for p in poses]
                    best_idx = int(np.argmin(candidate_scores))
                    match_score = self._base_score(match)
                    LOCK_BREAK_MARGIN = 0.8

                    if best_idx != best_i and candidate_scores[best_idx] < match_score - LOCK_BREAK_MARGIN:
                        switched = poses[best_idx]
                        ratio = switched.distance / max(self._primary_pose.distance, 0.1)
                        implausible_dist = (ratio > config.TRACKJUMP_RATIO
                                            or ratio < 1.0 / config.TRACKJUMP_RATIO)
                        implausible_bearing = not self._bearing_consistent(switched)
                        if implausible_dist or implausible_bearing:
                            if t - self._last_veto_print_t > self.VETO_PRINT_INTERVAL_S:
                                reason = []
                                if implausible_dist:
                                    reason.append(f"dist ratio {ratio:.2f}x")
                                if implausible_bearing:
                                    reason.append(f"bearing jump {self._bearing(switched):+.2f} "
                                                  f"vs prior {self._last_primary_bearing:+.2f}")
                                print(f"[estimator] lock-break VETOED: candidate at "
                                      f"{switched.distance:.1f}m vs primary "
                                      f"{self._primary_pose.distance:.1f}m -- {', '.join(reason)}")
                                self._last_veto_print_t = t
                        else:
                            self._primary_pose = switched
                            self._primary_lock_until = t + config.PRIMARY_LOCK_DURATION
                            self._last_primary_bearing = self._bearing(switched)
                            self._update_secondary(poses, switched)
                            return switched

                # v22: a matched candidate inside commit must be DISTANCE
                # plausible. Gate 2's bbox clipping let a far gate land within
                # the widened pixel radius and get blended into (2.07m ->
                # 11.22m over ticks) -- that is a different object.
                ratio_m = match.distance / max(self._primary_pose.distance, 0.1)
                if in_commit and (ratio_m > 2.2 or ratio_m < 0.4):
                    self.doorstep_drop(0.5)
                    return None

                a = self.alpha
                smoothed_pos = a * match.position + (1 - a) * self._primary_pose.position
                match.position = smoothed_pos
                match.distance = float(np.linalg.norm(smoothed_pos))
                self._primary_pose = match
                self._primary_lock_until = t + config.PRIMARY_LOCK_DURATION
                self._last_primary_bearing = self._bearing(match)
                self._update_secondary(poses, match)
                return match

        # v22 HARD LOCK: if we were locked CLOSE and the lock just failed
        # (pixel-match miss from bbox distortion, or expiry), never hand the
        # primary to a different aperture here -- gate 3 stole the lock from
        # gate 2 exactly this way. Drop, suppress, let commit thread it.
        if (self._primary_pose is not None
                and self._primary_pose.distance < config.HARD_LOCK_RANGE_M):
            self.doorstep_drop(0.5)
            return None

            self._primary_pose = None

        # ---- FRESH ACQUISITION (no current lock) ----
        if self._prefer_next_after_advance and len(poses) > 1:
            candidates = [p for p in poses
                          if p.distance >= config.HANDOFF_MIN_NEXT_RANGE_M
                          and p.distance <= self.POST_PASS_MAX_DIST_M
                          and self._bearing_consistent(p)]
            if candidates:
                # HANDOFF (v5). "Promote the farthest plausible aperture" was
                # wrong whenever more than the next gate was visible: with
                # gates 3 AND 4 in frame after crossing gate 2, it promoted
                # gate 4 and skipped one -- the "confused when it sees two
                # gates" failure. We were TRACKING the next gate as secondary
                # before the advance; the right candidate is the one nearest
                # the secondary's last image position. Farthest-plausible only
                # as a fallback when no secondary history exists.
                on_line = [p for p in candidates
                           if p.line_hits >= config.LINE_ASSOC_MIN_PX]
                if on_line:
                    # the racing line threads the true next gate: take the
                    # NEAREST line-carrying candidate, full stop.
                    best = min(on_line, key=lambda p: p.distance)
                elif self._secondary_pose_prev is not None:
                    prev_c = self._secondary_pose_prev.corners_2d.mean(axis=0)
                    best = min(candidates, key=lambda p: float(
                        np.linalg.norm(p.corners_2d.mean(axis=0) - prev_c)))
                else:
                    best = max(candidates, key=lambda p: p.distance)
                self._secondary_pose_prev = None
                self._prefer_next_after_advance = False
                self._primary_pose = best
                self._primary_lock_until = t + config.GATE_HANDOFF_LOCK_DURATION
                self._last_primary_bearing = self._bearing(best)
                self._update_secondary(poses, best)
                return best

        # Score all candidates, but VETO the best one if its bearing is
        # wildly inconsistent with our last known gate bearing -- this is
        # the path that was silently grabbing a distant, wrong gate after
        # a lost-lock or gate-advance search with no warning at all.
        scored = sorted(poses, key=self._score)
        best = None
        for cand in scored:
            if self._bearing_consistent(cand):
                best = cand
                break
        if best is None:
            # nothing passed the bearing check -- rather than silently
            # accept a wrong gate, decline this frame and keep searching.
            if t - self._last_veto_print_t > self.VETO_PRINT_INTERVAL_S:
                print(f"[estimator] acquisition VETOED: no candidate within "
                      f"bearing tolerance of prior {self._last_primary_bearing:+.2f} "
                      f"(closest was {self._bearing(scored[0]):+.2f})")
                self._last_veto_print_t = t
            self._secondary_pose = None
            return None

        self._primary_pose = best
        self._prefer_next_after_advance = False
        self._primary_lock_until = t + config.PRIMARY_LOCK_DURATION
        self._last_primary_bearing = self._bearing(best)
        self._update_secondary(poses, best)
        return best

    def _secondary_plausible(self, cand: GatePose, primary: GatePose) -> bool:
        pz = max(primary.distance, 0.5)
        cz = cand.distance
        if cz < pz * config.SEC_MIN_AHEAD_RATIO:
            return False
        if cz > pz * config.SEC_MAX_AHEAD_RATIO + config.SEC_MAX_AHEAD_ABS_M:
            return False
        cand_bearing = abs(cand.position[0] / max(cz, 1.0))
        if cand_bearing > config.SEC_MAX_BEARING:
            return False
        return True

    def _update_secondary(self, poses: list[GatePose], primary: GatePose) -> None:
        primary_c = primary.corners_2d.mean(axis=0)
        others = [
            p for p in poses
            if np.linalg.norm(p.corners_2d.mean(axis=0) - primary_c) > 1e-3
        ]
        if not others:
            self._secondary_pose = None
            return

        if self._secondary_pose is not None:
            prev_c = self._secondary_pose.corners_2d.mean(axis=0)
            dists = [np.linalg.norm(p.corners_2d.mean(axis=0) - prev_c) for p in others]
            best_i = int(np.argmin(dists))
            if dists[best_i] < config.SEC_STICKY_RADIUS_PX:
                cand = others[best_i]
                if self._secondary_plausible(cand, primary):
                    self._secondary_pose = cand
                    return

        cand = min(others, key=self._score_secondary)
        self._secondary_pose = cand if self._secondary_plausible(cand, primary) else None

    def get_secondary(self) -> GatePose | None:
        return self._secondary_pose

    def _base_score(self, p: GatePose) -> float:
        x, y, z = p.position
        if z <= 0.3 or z > 40.0:
            return 1e6
        lateral = np.sqrt(x * x + y * y)
        boresight_err = lateral / max(z, 1.0)
        if p.line_hits >= config.LINE_ASSOC_MIN_PX:
            # ON THE RACING LINE. This is the association signal that was
            # missing: the cyan path threads through every on-course gate, so
            # among line-carrying gates we want the NEAREST (strong z weight)
            # and we soften boresight -- after a turn the true next gate is
            # legitimately off-centre, which is exactly when the old
            # boresight-dominant score grabbed a far straight-ahead distractor
            # instead ("ignored gate 2, went to the farther gate").
            return (config.LINE_GATE_BORESIGHT_W * boresight_err
                    + config.LINE_GATE_Z_WEIGHT * z
                    - config.LINE_ASSOC_BONUS)
        return boresight_err * 4.0 + z * 0.12

    def _score(self, p: GatePose) -> float:
        score = self._base_score(p)
        if self._primary_pose is not None:
            dist_to_prev = np.linalg.norm(p.position - self._primary_pose.position)
            score -= config.PRIMARY_TRACKING_BIAS / (dist_to_prev + 0.5)
        return score

    def _score_secondary(self, p: GatePose) -> float:
        x, y, z = p.position
        if z <= 0.3 or z > 40.0:
            return 1e6
        lateral = np.sqrt(x * x + y * y)
        boresight_err = lateral / max(z, 1.0)
        base = boresight_err * 4.0 + z * 0.10
        if p.line_hits >= config.LINE_ASSOC_MIN_PX:
            base -= config.LINE_ASSOC_BONUS
        return base
