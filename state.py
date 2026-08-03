"""
state.py
Relative-position + velocity state estimator, RELATIVE TO THE CURRENT GATE.
  lat  (+ = drone right of gate line)
  vert (+ = drone below gate line... NO: see below)
  rng  (forward distance to gate)
plus velocities vlat, vvert, vrng (+vrng = closing).

Confirmed conventions:
  gate detection x>0 => gate right of centre => drone LEFT of line
  drone lat = -x_gate
  messages.py confirms camera Y-down convention (+y = below), and the
  proven pitch_err = -y/dist has always correctly driven climb (+pitch_err
  = gate above = climb). So: drone vert = -y_gate, with +vert = gate above
  = need to climb -- matching pitch_err exactly.

NOISE FIX (previous revision): vlat/vvert were being estimated by
differentiating raw detection position frame-to-frame. That position is
noisy (pixel jitter, short dt), so the derivative spiked to absurd values
(observed vlat=+10.71 m/s, vvert swinging several m/s tick-to-tick) and
fed straight into the pitch controller, driving erratic climb/dive
commands -- almost certainly what put the drone into the top of gate 1.
Fix: vlat/vvert now come ONLY from the smooth predict step (dead-reckoned
from our own commands). Only vrng gets a measured-velocity correction,
because closing speed genuinely needs a real anchor and range is
comparatively low-noise; lat/vert are already corrected directly by
position every frame, which is enough without differentiating them too.

BANK DEAD-RECKONING (this revision): the stack had NO bank-angle state
anywhere, yet altitude loss in turns is purely a function of bank. The
IMU is confirmed unusable for attitude, so -- exactly like vlat/vvert --
bank is dead-reckoned from our OWN commanded roll rate: integrate
cmd_roll, apply a slow washout toward level (inner-loop leveling and
integration drift), clip for sanity. It is vehicle attitude, not
gate-relative state, so it is CARRIED ACROSS reset_for_new_gate like the
velocities: the drone is often still banked mid-turn exactly when a gate
advance fires, and zeroing it there would kill the thrust compensation
at the moment it matters most.
"""
from dataclasses import dataclass, field
import numpy as np
import config
from messages import now


@dataclass
class RelativeState:
    lat: float = 0.0     # metres, + = drone right of gate line
    vert: float = 0.0    # metres, + = gate ABOVE drone (need to climb)
    rng: float = 8.0     # metres forward to gate
    vlat: float = 0.0
    vvert: float = 0.0
    vrng: float = 0.0    # + = closing (measured, low-noise anchor)
    bank: float = 0.0    # rad, dead-reckoned from our own roll-rate commands
    healthy: bool = False


class RelativeStateEstimator:
    def __init__(self):
        self.s = RelativeState()
        self._last_t = None
        self._last_det = None          # (lat, vert, rng, t) of last correction
        self._n = 0
        self._just_reset = False
        self._reset_frames_remaining = 0

    def reset_for_new_gate(self, det_lat=0.0, det_vert=0.0, det_rng=8.0):
        # Forward closing speed and bank are vehicle-frame quantities and can
        # continue across the gate plane.  Lateral/vertical velocity is
        # expressed relative to the current gate; carrying it across a reset
        # creates a false multi-m/s first-frame velocity and causes a violent
        # handoff correction. Re-anchor only the transverse axes.
        v = (0.0, 0.0, self.s.vrng)
        b = self.s.bank
        self.s = RelativeState(lat=det_lat, vert=det_vert, rng=det_rng,
                               vlat=v[0], vvert=v[1], vrng=v[2], bank=b)
        self._last_t = None
        self._last_det = None
        self._n = 0
        # The first valid pose after a gate advance is the new coordinate
        # anchor. Do not classify that genuine handoff displacement as an
        # outlier; resume normal innovation gating on the next frame.
        self._just_reset = True
        self._reset_frames_remaining = 5

    def _dt(self, t):
        if self._last_t is None:
            self._last_t = t
            return None
        dt = min(t - self._last_t, config.DT_CLAMP_S)
        self._last_t = t
        if dt <= 0.0 or dt > 0.2:
            return None
        return dt

    def predict(self, cmd_roll: float, cmd_pitch: float, t: float,
                meas_roll: float | None = None,
                a_up: float | None = None) -> None:
        """Dead-reckon between detections from our own commands. This is
        the ONLY source of vlat/vvert (and now bank) -- smooth, not
        noise-driven."""
        dt = self._dt(t)
        if dt is None:
            return

        # --- BANK ---
        # Preferred source is the MEASURED roll from attitude.py (accel
        # gravity vector). Dead-reckoning integrates our own commands and has
        # no external reference, so it drifts and cannot see the inner loop
        # disagreeing with us. Fall back to dead reckoning only when the
        # attitude estimate is unavailable (magnitude gate rejecting, e.g.
        # through a collision).
        if config.USE_MEASURED_BANK and meas_roll is not None:
            # COMPLEMENTARY (v15): was a straight snap to the accel roll,
            # which is blind in coordinated turns -- integrate our own
            # commanded rate (tracks the maneuver) and pull slowly toward
            # the measurement (kills drift).
            self.s.bank += cmd_roll * dt
            pull = config.BANK_ACC_PULL
            if abs(meas_roll - self.s.bank) > 0.6:
                pull = config.BANK_ACC_PULL_HARD
            self.s.bank += pull * (meas_roll - self.s.bank) * dt
            self.s.bank = float(np.clip(self.s.bank,
                                        -config.BANK_EST_CLIP, config.BANK_EST_CLIP))
        else:
            self.s.bank += cmd_roll * dt
            self.s.bank *= (1.0 - config.BANK_WASHOUT * dt)
            self.s.bank = float(np.clip(self.s.bank,
                                        -config.BANK_EST_CLIP, config.BANK_EST_CLIP))

        # --- LATERAL ACCELERATION ---
        # Was: a_lat = STATE_ROLL_TO_ACCEL * cmd_roll. That is dimensionally
        # wrong -- cmd_roll is a roll RATE, and lateral acceleration comes from
        # bank ANGLE: a_lat = g*tan(bank). The old proxy produced acceleration
        # only WHILE rolling and none at all in a sustained bank, so vlat could
        # not see the drone drifting out of a turn. Flight logs: bank held at
        # -0.40 rad for seconds while vlat crept to only -1.06 m/s, against a
        # true 9.81*tan(0.40) = 4.1 m/s^2.
        if config.USE_BANK_LATERAL_ACCEL:
            a_lat = config.GRAVITY * float(np.tan(self.s.bank))
            # bank is already clipped to +/-BANK_EST_CLIP above; this is a
            # second belt-and-braces bound against a tan() blowup.
            a_lat = float(np.clip(a_lat, -2.0 * config.GRAVITY, 2.0 * config.GRAVITY))
        else:
            a_lat = config.STATE_ROLL_TO_ACCEL * cmd_roll

        a_fwd = config.STATE_PITCH_TO_ACCEL * (-cmd_pitch)

        self.s.vlat += a_lat * dt
        self.s.vrng += a_fwd * dt
        self.s.vlat *= (1.0 - config.STATE_VEL_DECAY * dt)
        self.s.vrng *= (1.0 - config.STATE_VEL_DECAY * dt)
        # --- VERTICAL: now driven by MEASURED acceleration. ---
        # The old comment here said altitude "is thrust-driven, not modelled
        # as an acceleration input" and simply decayed vvert to zero. That is
        # why vvert read +0.00 on every log line of every run, and why
        # STATE_KD_VERT has always been multiplying by zero: the vertical loop
        # was pure P. It is thrust-driven, and the accelerometer measures
        # exactly that acceleration -- we just never asked it.
        #
        # Sign: vert is "+ = gate ABOVE us", so climbing DECREASES vert.
        # d(vert)/dt = -climb_rate, hence the negation of a_up.
        if config.USE_VERTICAL_INERTIA and a_up is not None:
            self.s.vvert += (-a_up) * dt
            # Slow leak toward zero. Between detections this integral has no
            # anchor; on v4_trial1 ten seconds of unanchored integration took
            # it to -12 m/s. The leak bounds the horizon to ~1/VVERT_LEAK
            # seconds while barely touching sub-second dynamics.
            self.s.vvert *= (1.0 - config.VVERT_LEAK * dt)
            self.s.vvert = float(np.clip(self.s.vvert,
                                         -config.STATE_VEL_MAX_MS,
                                         config.STATE_VEL_MAX_MS))
        else:
            self.s.vvert *= (1.0 - config.STATE_VEL_DECAY * dt)

        self.s.lat += self.s.vlat * dt
        self.s.rng -= self.s.vrng * dt
        self.s.vert += self.s.vvert * dt
        self.s.rng = max(self.s.rng, 0.2)

    def correct(self, det_lat: float, det_vert: float, det_rng: float, t: float) -> None:
        # --- MEASURED VELOCITY: RANGE ONLY (see module docstring). ---
        if self._last_det is not None:
            _, _, prng, pt = self._last_det
            ddt = t - pt
            if config.STATE_MIN_DT <= ddt < 0.5:
                meas_vrng = (prng - det_rng) / ddt
                if abs(meas_vrng) < config.STATE_VEL_MAX_MS:
                    # innovation gate: a measured jump far from the current
                    # estimate is a detection glitch, not real acceleration --
                    # blend it in at quarter gain instead of yanking. The +7
                    # m/s vrng spikes near gates were exactly these glitches.
                    k = config.STATE_K_VEL
                    if abs(meas_vrng - self.s.vrng) > config.VRNG_INNOVATION_GATE_MS:
                        k *= 0.25
                    self.s.vrng += k * (meas_vrng - self.s.vrng)
                # vvert gets a measured correction too now that it is a real
                # integrated quantity -- an unanchored accel integral drifts.
                # vlat never had ANY measured anchor -- it free-integrated from
                # an accel-derived bank estimate, which is why |vlat| exceeded
                # 3 m/s on 23.8% of v3_trial1 ticks on a 2.5 m/s drone.
                plat = self._last_det[0]
                meas_vlat = (det_lat - plat) / ddt
                if abs(meas_vlat) < config.STATE_VEL_MAX_MS:
                    self.s.vlat += config.STATE_K_VLAT * (meas_vlat - self.s.vlat)
                if config.USE_VERTICAL_INERTIA:
                    pvert = self._last_det[1]
                    meas_vvert = (det_vert - pvert) / ddt
                    if abs(meas_vvert) < config.STATE_VEL_MAX_MS:
                        self.s.vvert += config.STATE_K_VVERT * (meas_vvert - self.s.vvert)
        self._last_det = (det_lat, det_vert, det_rng, t)

        # --- POSITION correction (direct, every frame -- no differentiation) ---
        k_lat, k_rng, k_vert = config.STATE_K_LAT, config.STATE_K_RNG, config.STATE_K_VERT
        direct_reanchor = self._reset_frames_remaining > 0
        if self.s.healthy and not direct_reanchor:
            if abs(det_lat - self.s.lat) > config.STATE_OUTLIER_LAT_M:
                k_lat *= 0.25
            if abs(det_rng - self.s.rng) > config.STATE_OUTLIER_RNG_M:
                k_rng *= 0.25
        self.s.lat += k_lat * (det_lat - self.s.lat)
        self.s.vert += k_vert * (det_vert - self.s.vert)
        self.s.rng += k_rng * (det_rng - self.s.rng)
        self._just_reset = False
        if self._reset_frames_remaining > 0:
            self._reset_frames_remaining -= 1

        self._n += 1
        if self._n > 4:
            self.s.healthy = True

    def get(self) -> RelativeState:
        return self.s
