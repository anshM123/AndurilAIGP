"""
attitude.py
Roll/pitch from the HIGHRES_IMU ACCELEROMETER only.

WHY ACCEL-ONLY, AND WHY THIS IS NOT A REVERSAL OF THE OLD FINDING:

The old note in state.py said the IMU was "confirmed unusable for attitude
estimation (no clean gravity vector at rest, no gyro/accel correlation)".
Checked against patched_trial1 recorded IMU, that is HALF right:

  * GYRO -- genuinely unusable. Integrating it against the accel-derived
    reference gives 15.8 deg mean pitch error at the best-fit sign and
    scale, and 26 deg at unity. Every sign/scale combination diverges.
    Do not use it for attitude. The old conclusion stands.

  * ACCEL -- clean. 1898 of 2111 samples (89.9%) have |a| within 15% of
    9.81 m/s^2. That is a perfectly usable gravity vector. The "no clean
    gravity at rest" reading was almost certainly taken across collision
    spikes (|a| peaks at 271 m/s^2 in this log) without magnitude gating.

So: gate on |a|, take the gravity direction, low-pass it. No gyro.

CONVENTION (MAVLink body NED: X fwd, Y right, Z down). At rest and level
the accelerometer reads (0, 0, -g). Pitch positive = nose up, roll
positive = right wing down:
    a = ( g*sin(pitch), -g*sin(roll)*cos(pitch), -g*cos(roll)*cos(pitch) )
=>  pitch = atan2( ax, hypot(ay, az) )
    roll  = atan2( -ay, -az )

WHAT THIS IS FOR: the camera is mounted at a fixed +20 deg to the BODY,
but 'vert' is only meaningful in a LEVEL frame. Measured trial1 body pitch
runs -8 to -22 deg (median -14), so the boresight is really ~6 deg above
horizontal, not 20. Rotating by a hard-coded 20 deg over-corrects by the
whole body pitch and computes gates as far higher than they are. That is
what flew the drone into the top rail.

ACCEL-ONLY IS SLOW. It cannot see fast transients and it is wrong during
sustained linear acceleration (the gravity vector tilts with the specific
force). The magnitude gate rejects the worst of it and the EMA smooths the
rest. This is good enough to de-rotate a 30 Hz vision frame; it is NOT
good enough to close an inner rate loop on. Do not use it for that.
"""
from dataclasses import dataclass, field

import numpy as np

import config


@dataclass
class Attitude:
    roll: float = 0.0        # rad, + = right wing down
    pitch: float = 0.0       # rad, + = nose up
    valid: bool = False
    rejected_frac: float = 0.0   # diagnostic: share of recent samples gated out
    a_up: float = 0.0            # m/s^2, world-frame vertical accel, UP positive


class AttitudeEstimator:
    """EMA over accelerometer-derived roll/pitch, with a magnitude gate."""

    def __init__(self):
        self.a = Attitude()
        self._n_seen = 0
        self._n_rejected = 0
        self._initialised = False

    def update(self, imu) -> Attitude:
        if imu is None:
            return self.a

        acc = np.asarray(imu.linear_acceleration, dtype=float)
        if acc.shape != (3,):
            return self.a

        ax, ay, az = acc
        mag = float(np.linalg.norm(acc))
        self._n_seen += 1

        # MAGNITUDE GATE. Anything meaningfully off 1g is linear
        # acceleration or a collision, not gravity -- the direction is not
        # trustworthy. ~10% of trial1 samples fail this.
        if abs(mag - config.GRAVITY) > config.ATT_ACCEL_GATE_MS2 or mag < 1e-3:
            # Attitude is not trustworthy from this sample -- but a_up very
            # much is, and this is exactly when it matters (climbing hard).
            # Use the held attitude with the current specific force.
            self._n_rejected += 1
            if self._initialised:
                self._update_a_up(ax, ay, az)
            self._decay_counters()
            return self.a

        self._update_a_up(ax, ay, az)

        pitch_meas = float(np.arctan2(ax, np.hypot(ay, az)))
        roll_meas = float(np.arctan2(-ay, -az))

        if not self._initialised:
            self.a.roll, self.a.pitch = roll_meas, pitch_meas
            self._initialised = True
            self.a.valid = True
        else:
            k = config.ATT_EMA_ALPHA
            self.a.roll += k * (roll_meas - self.a.roll)
            self.a.pitch += k * (pitch_meas - self.a.pitch)

        # Sanity clip. Beyond this the gravity solution is degenerate anyway.
        lim = config.ATT_CLIP_RAD
        self.a.roll = float(np.clip(self.a.roll, -lim, lim))
        self.a.pitch = float(np.clip(self.a.pitch, -lim, lim))

        self._decay_counters()
        return self.a

    def _update_a_up(self, ax, ay, az) -> None:
        """World-frame vertical acceleration, UP positive.

        Third row of R_world<-body (yaw is irrelevant for the vertical
        component) dotted with the specific force, plus gravity:
            a_down = -sin(th)*ax + cos(th)sin(ph)*ay + cos(th)cos(ph)*az + g
        Sanity: level and at rest, a_b = (0,0,-g) -> a_down = 0. Correct.

        This is THE missing signal. vvert has never had an input channel --
        state.py only decayed it, so it read +0.00 on every log line of every
        run and STATE_KD_VERT was multiplying by zero. The altitude loop has
        been pure proportional this whole time, which is why it overshoots
        into the top rail.

        NOTE: uses the HELD attitude, not this sample's, because a
        high-acceleration sample gives a wrong gravity direction. Clamped,
        because collisions hit 271 m/s^2 in the trial logs and integrating
        that would destroy the velocity estimate.
        """
        th, ph = self.a.pitch, self.a.roll
        a_down = (-np.sin(th) * ax
                  + np.cos(th) * np.sin(ph) * ay
                  + np.cos(th) * np.cos(ph) * az
                  + config.GRAVITY)
        self.a.a_up = float(np.clip(-a_down, -config.ATT_AUP_CLIP, config.ATT_AUP_CLIP))

    def _decay_counters(self):
        if self._n_seen >= 200:
            self.a.rejected_frac = self._n_rejected / max(self._n_seen, 1)
            self._n_seen = 0
            self._n_rejected = 0

    def get(self) -> Attitude:
        return self.a
