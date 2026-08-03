"""
perception.py
Gate detection and pose estimation.
"""

import cv2
import numpy as np

import config
from messages import CameraFrame, GateDetection, GatePose, TrackLineReading, LineProfile, now


class GateDetector:
    def __init__(self):
        self.lower_orange = np.array([5, 100, 100])
        self.upper_orange = np.array([25, 255, 255])

        self.lower_line = np.array([85, 60, 140])
        self.upper_line = np.array([110, 255, 255])

        self.camera_matrix = np.array([
            [config.CAMERA_FX, 0, config.CAMERA_CX],
            [0, config.CAMERA_FY, config.CAMERA_CY],
            [0, 0, 1]
        ], dtype=np.float32)

    def detect_gates(self, frame: CameraFrame) -> list[GateDetection]:
        img = frame.image
        if img is None:
            return []

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_orange, self.upper_orange)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detections = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < config.MIN_GATE_AREA:
                continue

            rect = cv2.minAreaRect(cnt)
            box = cv2.boxPoints(rect)
            box = self._order_corners(box)

            center = box.mean(axis=0)
            conf = min(1.0, area / 5000.0)

            detections.append(GateDetection(
                timestamp=frame.timestamp,
                corners=box,
                center=center,
                area=float(area),
                confidence=conf,
                gate_id=None,
            ))

        return detections

    @staticmethod
    def _order_corners(pts: np.ndarray) -> np.ndarray:
        s = pts.sum(axis=1)
        diff = np.diff(pts, axis=1).flatten()
        tl = pts[np.argmin(s)]
        br = pts[np.argmax(s)]
        tr = pts[np.argmin(diff)]
        bl = pts[np.argmax(diff)]
        return np.array([tl, tr, br, bl], dtype=np.float32)

    @staticmethod
    def _camera_to_level(x: float, y: float, z: float,
                         roll: float = 0.0, pitch: float = 0.0,
                         attitude_valid: bool = False) -> np.ndarray:
        """Camera optical frame -> WORLD-LEVEL optical frame.

        TWO rotations, and the second one is the one trial1 was missing:

          1. MOUNT: fixed +20 deg about the right axis (camera -> body).
             This part was correct in the previous patch.

          2. ATTITUDE: measured body pitch and roll (body -> world level).
             'vert' is only meaningful in a level frame. Trial1 flew at a
             median body pitch of -14 deg, so the boresight sat ~6 deg above
             horizontal, not 20. Rotating by a hard-coded 20 over-corrected
             by the entire body pitch, computed gates as far higher than they
             were, and climbed into the top rail.

        Composition (optical labelling: X right, Y down, Z forward):
            p_level = Rx(pitch) . Rz(roll) . Rx(mount) . p_cam
        pitch is outer and roll inner, matching the NED yaw-pitch-roll order
        with yaw dropped (everything here is gate-relative anyway).

        Distance is rotation-invariant, so none of this changes range --
        only lat and vert.
        """
        p = np.array([x, y, z], dtype=float)

        if config.USE_TILT_CORRECTION:
            p = GateDetector._rx_optical(config.CAMERA_TILT_UP_RAD) @ p

        if config.USE_ATTITUDE_DEROTATION and attitude_valid:
            p = GateDetector._rz_optical(roll) @ p
            p = GateDetector._rx_optical(pitch) @ p

        return p

    @staticmethod
    def _rx_optical(a: float) -> np.ndarray:
        """Rotate about the RIGHT axis by a (raises the forward axis by a).
        Sanity: a point on a boresight tilted up by a, (0,0,d), maps to
        y = -d*sin(a) -- negative Y is up, so it is above. Correct."""
        c, s = np.cos(a), np.sin(a)
        return np.array([[1.0, 0.0, 0.0],
                         [0.0,   c,  -s],
                         [0.0,   s,   c]], dtype=float)

    @staticmethod
    def _rz_optical(a: float) -> np.ndarray:
        """Rotate about the FORWARD axis by roll a (+ = right wing down)."""
        c, s = np.cos(a), np.sin(a)
        return np.array([[  c,  -s, 0.0],
                         [  s,   c, 0.0],
                         [0.0, 0.0, 1.0]], dtype=float)

    @staticmethod
    def _camera_to_body_aligned(x: float, y: float, z: float) -> np.ndarray:
        """Rotate an optical-frame point out of the tilted camera frame into a
        body-ALIGNED optical frame (X right, Y down, Z forward-LEVEL).

        The camera boresight sits 20deg above body-forward, rotated about the
        shared right axis. Expressing the camera basis in the body-aligned
        frame (Y is down, so 'up' is -Y):
            Xc = (1,      0,       0    )
            Yc = (0,  cos(t),  sin(t)   )
            Zc = (0, -sin(t),  cos(t)   )
        so p_body = x*Xc + y*Yc + z*Zc.

        Sanity check: a point straight down the boresight (0,0,d) maps to
        y = -d*sin(t), i.e. ABOVE the drone -- correct, the camera looks up.
        A point level and dead ahead needs y = +d*sin(t) in camera coords,
        i.e. it appears BELOW image centre. That is the 116px offset.

        Euclidean distance is rotation-invariant, so this changes lat/vert
        only -- range is untouched by the tilt fix.
        """
        if not config.USE_TILT_CORRECTION:
            return np.array([x, y, z], dtype=float)

        c = np.cos(config.CAMERA_TILT_UP_RAD)
        s = np.sin(config.CAMERA_TILT_UP_RAD)
        return np.array([
            x,
            y * c - z * s,
            y * s + z * c,
        ], dtype=float)

    def _line_hits_for_box(self, line_mask, corners, w_img, h_img) -> int:
        """Cyan racing-line pixels in a RING around the gate bbox.

        The line threads through every on-path gate's aperture, so it must be
        visible entering/leaving just OUTSIDE the gate frame. We count in the
        expanded-bbox-minus-bbox ring, not the aperture: gate interiors can
        glow cyan on their own, which would make every gate self-associate.
        """
        x0, y0 = corners.min(axis=0)
        x1, y1 = corners.max(axis=0)
        bw, bh = x1 - x0, y1 - y0
        ex0 = int(max(0, x0 - 0.45 * bw)); ey0 = int(max(0, y0 - 0.30 * bh))
        ex1 = int(min(w_img, x1 + 0.45 * bw)); ey1 = int(min(h_img, y1 + 0.60 * bh))
        ix0 = int(max(0, x0)); iy0 = int(max(0, y0))
        ix1 = int(min(w_img, x1)); iy1 = int(min(h_img, y1))
        outer = int(cv2.countNonZero(line_mask[ey0:ey1, ex0:ex1]))
        inner = int(cv2.countNonZero(line_mask[iy0:iy1, ix0:ix1]))
        return max(0, outer - inner)

    def estimate_poses(self, detections: list[GateDetection], frame: CameraFrame,
                       attitude=None) -> list[GatePose]:
        h_img, w_img = frame.image.shape[:2]
        att_roll = getattr(attitude, 'roll', 0.0)
        att_pitch = getattr(attitude, 'pitch', 0.0)
        att_ok = bool(getattr(attitude, 'valid', False))
        hsv = cv2.cvtColor(frame.image, cv2.COLOR_BGR2HSV) if frame.image is not None else None
        line_mask = (cv2.inRange(hsv, self.lower_line, self.upper_line)
                     if hsv is not None else None)
        poses = []

        for det in detections:
            img_pts = det.corners.astype(np.float32)

            top = np.linalg.norm(img_pts[1] - img_pts[0])
            bottom = np.linalg.norm(img_pts[2] - img_pts[3])
            left = np.linalg.norm(img_pts[3] - img_pts[0])
            right = np.linalg.norm(img_pts[2] - img_pts[1])
            # v17 EDGE-AWARE RECONSTRUCTION (advisor trick #1): if the bbox
            # touches a frame edge, the centroid is biased away from the
            # clipped side -- the doorstep failure. The gate is square, so any
            # fully-visible span gives the true half-size; rebuild the centre
            # from the unclipped edges.
            m = config.EDGE_CLIP_MARGIN_PX
            x0, y0 = img_pts.min(axis=0); x1, y1 = img_pts.max(axis=0)
            clip_l = x0 <= m; clip_r = x1 >= w_img - 1 - m
            clip_t = y0 <= m; clip_b = y1 >= h_img - 1 - m
            w_px = x1 - x0; h_px = y1 - y0
            if (clip_t or clip_b) and not (clip_l or clip_r) and w_px > 20:
                px_size = w_px                      # horizontal span is honest
                v = (y0 + w_px / 2.0) if not clip_t else (y1 - w_px / 2.0)
                u = 0.5 * (x0 + x1)
            elif (clip_l or clip_r) and not (clip_t or clip_b) and h_px > 20:
                px_size = h_px
                u = (x0 + h_px / 2.0) if not clip_l else (x1 - h_px / 2.0)
                v = 0.5 * (y0 + y1)
            else:
                px_size = max(0.5 * (top + bottom), 0.5 * (left + right))
                u, v = img_pts.mean(axis=0)
            z = config.CAMERA_FX * config.GATE_SIZE_M / max(px_size, 1.0)
            x = (u - config.CAMERA_CX) / config.CAMERA_FX * z
            y = (v - config.CAMERA_CY) / config.CAMERA_FY * z

            position = self._camera_to_level(x, y, z, att_roll, att_pitch, att_ok)

            m = 4.0
            clipped = (
                (img_pts[:, 0] < m).any() or (img_pts[:, 0] > w_img - m).any()
                or (img_pts[:, 1] < m).any() or (img_pts[:, 1] > h_img - m).any()
            )
            conf = det.confidence * (0.3 if clipped else 1.0)

            hits = (self._line_hits_for_box(line_mask, img_pts, w_img, h_img)
                    if line_mask is not None else 0)

            poses.append(GatePose(
                timestamp=frame.timestamp,
                position=position,
                rvec=np.zeros(3),
                rotation_matrix=np.eye(3),
                corners_2d=img_pts,
                confidence=conf,
                distance=float(np.linalg.norm(position)),
                gate_id=det.gate_id,
                line_hits=hits,
            ))

        return poses

    def detect_and_estimate(self, frame: CameraFrame, attitude=None):
        detections = self.detect_gates(frame)
        poses = self.estimate_poses(detections, frame, attitude)
        return detections, poses

    def draw_detections(self, img, detections, poses):
        vis = img.copy()
        for det, pose in zip(detections, poses):
            box = det.corners.astype(np.int32)
            color = (0, 255, 0) if pose.confidence >= 0.55 else (0, 180, 255)
            cv2.polylines(vis, [box], True, color, 3)
            center = box.mean(axis=0).astype(int)
            cv2.circle(vis, tuple(center), 5, color, -1)
            label = (f"d={pose.distance:.1f}m  conf={pose.confidence:.2f}  "
                     f"xyz=({pose.position[0]:+.2f},{pose.position[1]:+.2f},{pose.position[2]:+.2f})  "
                     f"line={pose.line_hits}")
            cv2.putText(vis, label, (max(4, center[0] - 150), max(18, center[1] - 20)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        return vis

    def draw_path_and_lookahead(self, img, poses, primary, lookahead):
        vis = img.copy()
        if primary is None:
            return vis

        if len(poses) > 1:
            pts = [p.corners_2d.mean(axis=0).astype(int) for p in poses]
            cv2.polylines(vis, [np.array(pts)], False, (255, 255, 0), 2)

        if lookahead is not None:
            cv2.circle(vis, (int(config.CAMERA_CX), int(config.CAMERA_CY - 50)), 8, (0, 255, 255), -1)

        return vis

    def _sample_line_row(self, mask, row_frac: float):
        """Return (offset, pixel_count) at a given row fraction of the
        mask, or (None, 0) if no line pixels are found there."""
        h, w = mask.shape
        row = int(h * row_frac)
        band_half = 10
        r0, r1 = max(0, row - band_half), min(h, row + band_half)
        band = mask[r0:r1, :]
        cols = np.where(band.any(axis=0))[0]
        if len(cols) == 0:
            return None, 0
        center_px = float(cols.mean())
        offset = (center_px - w / 2.0) / (w / 2.0)
        return offset, int(len(cols))

    def sample_line_profile(self, frame: CameraFrame) -> LineProfile:
        """
        Sample the guide line at three rows (near/mid/far) instead of
        one -- this is what makes genuine lookahead steering possible.
        A single-row reading only tells you where the line is RIGHT NOW;
        it can't tell you the line is about to curve away, which is
        exactly the failure mode of centering on the near row alone
        while the corridor bends and the vehicle drifts off it anyway.
        far_offset is the anticipatory signal: it reads the line's
        position further down the corridor, so steering toward it means
        banking into a turn before the near-row error even shows up.
        """
        img = frame.image
        if img is None:
            return LineProfile(None, 0, None, 0, None, 0)

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_line, self.upper_line)

        near_offset, near_px = self._sample_line_row(mask, 0.75)
        mid_offset, mid_px = self._sample_line_row(mask, 0.55)
        far_offset, far_px = self._sample_line_row(mask, 0.35)

        return LineProfile(near_offset, near_px, mid_offset, mid_px, far_offset, far_px)

    def detect_track_line(self, frame: CameraFrame, lookahead_row_frac: float = 0.6):
        """
        Detect the simulator's rendered cyan/blue guide line directly in
        the image and return its lateral offset -- the only way to track
        the actual reference line without world-frame localization.

        Returns None if no line pixels are found in the sampled band.
        """
        img = frame.image
        if img is None:
            return None

        h, w = img.shape[:2]
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_line, self.upper_line)

        row = int(h * lookahead_row_frac)
        band_half = 10
        r0, r1 = max(0, row - band_half), min(h, row + band_half)
        band = mask[r0:r1, :]
        cols = np.where(band.any(axis=0))[0]

        if len(cols) == 0:
            return None

        center_px = float(cols.mean())
        lateral_offset = (center_px - w / 2.0) / (w / 2.0)

        row2 = int(h * max(0.0, lookahead_row_frac - 0.15))
        r0b, r1b = max(0, row2 - band_half), min(h, row2 + band_half)
        band2 = mask[r0b:r1b, :]
        cols2 = np.where(band2.any(axis=0))[0]
        heading_hint = 0.0
        if len(cols2) > 0:
            center_px2 = float(cols2.mean())
            heading_hint = (center_px2 - center_px) / (w / 2.0)

        return TrackLineReading(
            lateral_offset=lateral_offset,
            heading_hint=heading_hint,
            pixel_count=int(len(cols)),
            row_used=row,
        )

    def line_lookahead_angles(self, frame: CameraFrame, attitude=None):
        """Farthest visible point of the cyan racing line, as LEVEL-FRAME
        angles from the vehicle: (lat_angle, elev_angle, px_count) or None.

        Scans the line mask top-down and takes the centroid of the first band
        with enough pixels -- the farthest-along-path point in view. Runs it
        through the same intrinsics + mount-tilt + measured-attitude transform
        the gates use, so:
          lat_angle  > 0  => path ahead is to the RIGHT
          elev_angle > 0  => path ahead is ABOVE the vehicle's level plane
                             (climb); negative => descend to the path.
        This is what makes line flight three-dimensional: the old near-row
        offset had no vertical content at all.
        """
        img = frame.image
        if img is None:
            return None
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_line, self.upper_line)
        h, w = mask.shape
        # v8: restrict to the LARGEST connected cyan component -- the racing
        # line itself. The topmost-band-anywhere scan was hijacked by far
        # gates' cyan glow high in the frame, pinning the elevation term at
        # its climb clip and driving a permanent climb.
        n_lbl, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if n_lbl <= 1:
            return None
        areas = stats[1:, cv2.CC_STAT_AREA]
        main = 1 + int(np.argmax(areas))
        if stats[main, cv2.CC_STAT_AREA] < config.LINE_MIN_COMPONENT_PX:
            return None
        mask = np.where(labels == main, mask, 0).astype(np.uint8)
        band_h = max(6, h // 24)
        for r0 in range(0, h - band_h, band_h // 2):
            band = mask[r0:r0 + band_h, :]
            ys, xs = np.nonzero(band)
            if len(xs) >= config.LINE_LOOKAHEAD_MIN_PX:
                u = float(xs.mean())
                v = float(r0 + ys.mean())
                x = (u - config.CAMERA_CX) / config.CAMERA_FX
                y = (v - config.CAMERA_CY) / config.CAMERA_FY
                att_roll = getattr(attitude, 'roll', 0.0)
                att_pitch = getattr(attitude, 'pitch', 0.0)
                att_ok = bool(getattr(attitude, 'valid', False))
                ray = self._camera_to_level(x, y, 1.0, att_roll, att_pitch, att_ok)
                if ray[2] <= 0.05:
                    return None
                lat_ang = float(np.arctan2(ray[0], ray[2]))
                elev_ang = float(np.arctan2(-ray[1], ray[2]))
                return lat_ang, elev_ang, int(len(xs))
        return None

    def is_green_light(self, frame: CameraFrame) -> bool:
        img = frame.image
        if img is None:
            return False

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        lower_green = np.array([40, 60, 60])
        upper_green = np.array([90, 255, 255])
        mask = cv2.inRange(hsv, lower_green, upper_green)

        h, w = mask.shape
        left = mask[:, :w // 3]
        right = mask[:, 2 * w // 3:]

        return cv2.countNonZero(left) > 600 or cv2.countNonZero(right) > 600
