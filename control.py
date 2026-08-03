"""
control.py
STATE-BASED controller. Steers to a moving POSITION SETPOINT on the line
toward the next gate, using state.py's relative position AND velocity.

THIS REVISION -- two STRUCTURAL additions (not gains), plus the
speed-gated roll ceiling:

1) SPEED PLAN (brake-point profile). target_speed is no longer a
   near-constant with a step at 5m. The gate-crossing speed v_gate is
   planned from turn severity (bearing to the next gate; cautious
   TURN_SEV_UNKNOWN default when the next gate hasn't been seen), and
   the allowed speed at range rng follows the braking parabola
       v_allow(rng) = sqrt(v_gate^2 + 2*A_BRAKE_PLAN*max(rng - BRAKE_MARGIN_M, 0))
   capped at CRUISE_SPEED_MS. Braking begins at the computed brake point
   for the corner ahead -- while still on the straight -- instead of
   arriving hot and pitch-braking mid-bank.

2) BANK THRUST BUDGET. state.py now dead-reckons bank from our own roll
   commands. Thrust gets the physical HOVER_THRUST/cos(bank)
   compensation, replacing BANK_FF_PROXY_GAIN*|cmd_roll| -- a rate proxy
   that overcompensated momentary flicks and was blind to SUSTAINED bank
   (=> altitude loss in long/heavy turns). A hard bank stop refuses roll
   that deepens bank past MAX_BANK_RAD: with hover ~0.265 and max thrust
   0.315 altitude physically cannot be held past bank ~0.57 rad; that is
   a thrust-budget fact no gain can tune away. The compensation also
   applies during post-pass SEARCH, because the drone is often still
   banked from the turn exactly then. The thrust ceiling is extended by
   the bank compensation (up to MAX_THRUST) so the feedforward is not
   silently eaten by CLIMB_CEILING mid-turn.

3) SPEED-GATED ROLL CEILING. Roll authority shrinks linearly from the
   full ROLL_RATE_LIMIT at vrng <= ROLL_SPEEDGATE_LO_MS down to
   ROLL_SPEEDGATE_MIN_FRAC of it at vrng >= ROLL_SPEEDGATE_HI_MS, and
   |cmd_roll| is clamped to the ceiling EVERY tick after slew -- so the
   log invariant "rates[0] never exceeds roll_limit" is guaranteed.

Every compute() path returns a ControlCommand.
"""
from dataclasses import dataclass, field
import numpy as np
import config
from messages import ControlCommand, now
from state import RelativeStateEstimator


@dataclass
class SimpleGateController:
    _cmd_roll: float = field(default=0.0, init=False)
    _cmd_pitch: float = field(default=0.0, init=False)
    _cmd_yaw: float = field(default=0.0, init=False)
    _search_until: float = field(default=0.0, init=False)
    _search_dir: float = field(default=0.0, init=False)
    _last_next_bearing: float | None = field(default=None, init=False)
    _thrust_trim: float = field(default=0.0, init=False)
    _commit_until: float = field(default=0.0, init=False)
    _straight_until: float = field(default=0.0, init=False)
    _last_thrust: float = field(default=0.2827, init=False)
    _last_track_rng: float = field(default=99.0, init=False)
    _last_track_lat: float = field(default=0.0, init=False)
    _backoff_until: float = field(default=0.0, init=False)
    _active_idx: int = field(default=0, init=False)
    _pp_turn: float = field(default=0.0, init=False)
    _pp_climb: float = field(default=0.0, init=False)
    _stall_since: float = field(default=-1.0, init=False)
    _force_commit_until: float = field(default=0.0, init=False)
    _last_track_t: float = field(default=-99.0, init=False)
    _last_trim_t: float | None = field(default=None, init=False)
    _est: RelativeStateEstimator = field(default_factory=RelativeStateEstimator, init=False)
    roll_debug: dict = field(default_factory=dict, init=False)

    PITCH_RATE_LIMIT = 0.12
    ROLL_RATE_LIMIT = config.ROLL_RATE_LIMIT   # base ceiling; speed gate scales it down
    YAW_RATE_LIMIT = 0.28
    MAX_RATE_STEP = 0.020

    @staticmethod
    def _slew(cur, tgt, step):
        return cur + float(np.clip(tgt - cur, -step, step))

    def _emit(self, thrust, source):
        self._last_thrust = float(thrust)
        return ControlCommand(
            timestamp=now(),
            body_rates=np.array([self._cmd_roll, self._cmd_pitch, self._cmd_yaw]),
            thrust=float(thrust),
            source=source,
        )

    def on_gate_advance(self, next_active_idx=None):
        t = now()
        if next_active_idx is not None:
            self._active_idx = int(next_active_idx)
        if config.USE_COURSE_PRIOR:
            import course_prior
            self._pp_turn, self._pp_climb, _ = course_prior.leg_change(self._active_idx)
        else:
            self._pp_turn = 0.0; self._pp_climb = 0.0
        # confirmed passage: cancel any commit (that's a BEFORE-the-gate
        # device) and hold straight briefly -- no banking toward the next
        # gate while still in this one's plane.
        self._commit_until = 0.0
        self._last_track_t = -99.0
        extra = (min(abs(self._pp_turn) / 1.5, 1.0)
                 * (config.PP_TURN_S_MAX - config.POST_PASS_STRAIGHT_S)
                 if config.USE_COURSE_PRIOR else 0.0)
        self._straight_until = t + config.POST_PASS_STRAIGHT_S + extra
        self._search_until = t + config.SEARCH_MAX_S
        if self._last_next_bearing is not None:
            self._search_dir = 1.0 if self._last_next_bearing > 0 else -1.0
        # Do not carry the previous gate's last roll-rate command into the
        # new gate frame.  The command is actuator memory, not vehicle state;
        # retaining it makes the post-pass handoff begin with a stale lateral
        # impulse even when the new target is still being acquired.
        self._cmd_roll = 0.0
        self._est.reset_for_new_gate(det_lat=0.0, det_vert=0.0, det_rng=8.0)

    @staticmethod
    def _det_to_relative(pose):
        """Detection -> relative-metres frame.
        lat  = -x   (confirmed: gate +x => drone left => lat negative)
        vert = -y   (matches the proven pitch_err=-y/dist climb convention)
        rng  = distance
        """
        x, y, z = pose.position
        dist = max(pose.distance, 0.5)
        return (-x), (-y), dist

    # ------------------------------------------------------------------
    # Speed planning: severity -> gate speed -> braking parabola
    # ------------------------------------------------------------------
    def _turn_severity(self):
        """Severity of the upcoming corner in [0,1] from the last known
        bearing to the next gate. _last_next_bearing PERSISTS after the
        secondary is lost from view, which is what we want: the corner
        doesn't stop existing because the camera lost the next gate.
        When we've never seen the next gate, assume TURN_SEV_UNKNOWN --
        an unknown corner is planned as a moderate one, never a straight."""
        if self._last_next_bearing is None:
            if config.USE_COURSE_PRIOR:
                import course_prior
                return course_prior.upcoming_turn_severity(self._active_idx), False
            return config.TURN_SEV_UNKNOWN, False
        sev = float(np.clip(abs(self._last_next_bearing) / 0.45, 0.0, 1.0))
        return sev, True

    @staticmethod
    def _plan_target_speed(rng, severity):
        """Brake-point profile. Returns (target_speed_now, v_gate)."""
        v_gate = (config.NEAR_GATE_SPEED_MS
                  + (config.V_TURN_MIN_MS - config.NEAR_GATE_SPEED_MS) * severity)
        v_gate = max(v_gate, config.COMMIT_MIN_PUSH_SPEED_MS)
        free = max(rng - config.BRAKE_MARGIN_M, 0.0)
        v_allow = (v_gate * v_gate + 2.0 * config.A_BRAKE_PLAN * free) ** 0.5
        return min(config.CRUISE_SPEED_MS, float(v_allow)), float(v_gate)

    # ------------------------------------------------------------------
    # Roll ceiling: speed gate
    # ------------------------------------------------------------------
    def _roll_limit(self, vrng: float) -> float:
        lo = config.ROLL_SPEEDGATE_LO_MS
        hi = config.ROLL_SPEEDGATE_HI_MS
        if hi <= lo or vrng <= lo:
            frac = 1.0
        elif vrng >= hi:
            frac = config.ROLL_SPEEDGATE_MIN_FRAC
        else:
            u = (vrng - lo) / (hi - lo)
            frac = 1.0 - (1.0 - config.ROLL_SPEEDGATE_MIN_FRAC) * u
        return self.ROLL_RATE_LIMIT * frac

    # ------------------------------------------------------------------
    # Thrust: physical bank compensation
    # ------------------------------------------------------------------
    @staticmethod
    def _bank_comp(bank: float, pitch: float = 0.0) -> float:
        """Thrust needed to hold altitude at a given tilt: hover/(cos r * cos p).

        Pitch was previously ignored. It matters -- the measured cruise attitude
        is 8-14 deg nose-down, and with real braking the nose-up angle now
        reaches 22 deg, where the vertical thrust component is down 7%.
        """
        c = max(float(np.cos(bank)) * float(np.cos(pitch)), 0.4)
        comp = config.HOVER_THRUST * (1.0 / c - 1.0)
        return float(min(comp, config.BANK_COMP_MAX))

    # ------------------------------------------------------------------
    # Cyan guide line
    # ------------------------------------------------------------------
    @staticmethod
    def _line_offset(line_profile, line_reading):
        """Blended lateral offset of the rendered guide line, in normalised
        image units (-1 left .. +1 right), or None.

        Weighted toward the FAR row: that is the anticipatory signal that
        makes this lookahead steering rather than reactive centring. The
        near row alone only says where the line is now, which is exactly the
        failure mode sample_line_profile() was written to avoid -- and then
        never wired to anything.
        """
        if line_profile is not None and line_profile.confident:
            near = line_profile.near_offset
            far = line_profile.far_offset
            mid = line_profile.mid_offset
            ahead = far if far is not None else mid
            if ahead is None:
                return float(near)
            w = config.LINE_FAR_WEIGHT
            return float((1.0 - w) * near + w * ahead)
        if line_reading is not None and line_reading.pixel_count >= 15:
            return float(line_reading.lateral_offset)
        return None

    def _pursuit_tick(self, s, line_la, meas_roll, meas_pitch, att_ok,
                      bank_for_comp, bank_comp, hold_thrust, a_up, source):
        """Fly AT the racing line's lookahead point. Used when no gate is
        locked -- and (v19) when a gate IS locked but the vehicle is close,
        slow, and badly misaligned: the line arcs AROUND and INTO the gate at
        the correct entry angle, expressing the 'turn to reach it, then turn
        INTO it' maneuver that direct gate-homing cannot."""
        lat_ang, elev_ang, la_px = line_la
        roll_limit = self._roll_limit(s.vrng) * config.LINE_MAX_ROLL_FRAC
        tb = float(np.clip(config.LINE_BANK_GAIN * lat_ang,
                           -config.MAX_BANK_RAD, config.MAX_BANK_RAD))
        sev = min(1.0, abs(lat_ang) / config.LINE_HARD_TURN_RAD)
        if abs(lat_ang) >= config.LINE_HARD_TURN_RAD:
            tp = config.LINE_BRAKE_PITCH_RAD
        else:
            tp = config.LINE_CRUISE_PITCH_RAD * (1.0 - sev)
        if att_ok and abs(bank_for_comp) > 0.35:
            tb = 0.0
        lr, lp = self._level_rates(bank_for_comp, meas_pitch, att_ok, tp, tb)
        self._cmd_roll = self._slew(self._cmd_roll, lr, self.MAX_RATE_STEP)
        self._cmd_roll = float(np.clip(self._cmd_roll, -roll_limit, roll_limit))
        self._cmd_pitch = self._slew(self._cmd_pitch, lp, self.MAX_RATE_STEP)
        self._cmd_yaw = self._slew(self._cmd_yaw,
                                   float(np.clip(config.LINE_YAW_GAIN * lat_ang
                                                 + config.YAW_COORD_GAIN
                                                 * float(np.clip(s.vrng / 2.5, 0.0, 1.0)) * tb,
                                                 -self.YAW_RATE_LIMIT,
                                                 self.YAW_RATE_LIMIT)),
                                   self.MAX_RATE_STEP)
        elev_term = float(np.clip(config.LINE_ELEV_GAIN * elev_ang,
                                  -config.LINE_ELEV_CLIP,
                                  config.LINE_ELEV_CLIMB_CLIP))
        thrust = float(np.clip(hold_thrust + elev_term,
                               config.MIN_FORWARD_THRUST,
                               min(config.MAX_THRUST,
                                   config.CLIMB_CEILING + bank_comp)))
        self.roll_debug = self._dbg(source, line_offset=lat_ang,
                                    roll_limit=roll_limit, est_bank=bank_for_comp,
                                    a_up=a_up or 0.0, meas_pitch=meas_pitch,
                                    thrust_trim=self._thrust_trim,
                                    state_vert=s.vert, target_bank=tb,
                                    target_pitch_angle=tp, vert_corr=elev_term)
        return self._emit(thrust, source)

    def _level_rates(self, meas_roll, meas_pitch, att_ok,
                     target_pitch_angle=0.0, target_bank=0.0):
        """Rate commands that drive the vehicle TOWARD a target attitude.

        Zero rate does not mean level -- it means HOLD whatever attitude you
        currently have. Every no-gate path used to slew the rate commands to
        zero, which froze the vehicle at its last bank and pitch and flew it
        off on a ballistic curve. On v3_trial1 that was 30% of the run, and in
        the offline rig it is what loses gate 2 every time: cross gate 1 at
        +0.30 rad of bank, lose the lock, and hold that bank forever.
        """
        if not config.USE_ATTITUDE_CONTROL:
            return 0.0, 0.0
        if not att_ok:
            # During strong acceleration the accel-derived attitude is
            # temporarily invalid.  Zero rate would hold the last bank and
            # is exactly how the post-pass stall became unrecoverable.  The
            # caller supplies the fused/dead-reckoned bank in meas_roll, so
            # use it as a conservative fallback until attitude is valid again.
            r = float(np.clip(config.K_ATT_ROLL * (target_bank - meas_roll),
                              -self.ROLL_RATE_LIMIT, self.ROLL_RATE_LIMIT))
            p = float(np.clip(config.K_ATT_PITCH * (target_pitch_angle - meas_pitch),
                              -self.PITCH_RATE_LIMIT, self.PITCH_RATE_LIMIT))
            return r, p
        r = float(np.clip(config.K_ATT_ROLL * (target_bank - meas_roll),
                          -self.ROLL_RATE_LIMIT, self.ROLL_RATE_LIMIT))
        # NOTE: callers pass the FUSED bank as meas_roll (see call sites)
        p = float(np.clip(config.K_ATT_PITCH * (target_pitch_angle - meas_pitch),
                          -self.PITCH_RATE_LIMIT, self.PITCH_RATE_LIMIT))
        return r, p

    def _dbg(self, source, **extra):
        s = self._est.get()
        d = {"roll_source": source, "committed": False,
             "state_lat": s.lat, "state_vert": s.vert,
             "state_rng": s.rng, "state_vlat": s.vlat,
             "state_vvert": s.vvert, "state_vrng": s.vrng, "state_healthy": s.healthy,
             "est_bank": s.bank, "roll_limit": 0.0, "v_gate": 0.0, "sev_known": False,
             "setpoint_lat": 0.0, "lat_err": 0.0, "closing_speed": s.vrng,
             "target_speed": 0.0, "secondary_available": False,
             "next_bearing": self._last_next_bearing, "cmd_pitch": self._cmd_pitch,
             "pitch_err": 0.0, "vert_corr": 0.0, "gate_roll": 0.0, "turn_severity": 0.0,
             "vert_err": 0.0, "line_offset": None, "line_term": 0.0,
             "ttg": 0.0, "predicted_lat": 0.0, "att_valid": False,
             "thrust_trim": 0.0, "vert_damp": 0.0, "ttg_v": 0.0, "a_up": 0.0,
             "target_bank": 0.0, "meas_pitch": 0.0, "target_pitch_angle": 0.0,
             "primary_line_hits": 0, "sec_line_hits": 0}
        d.update(extra)
        return d

    def compute(self, primary, imu=None, secondary=None, line_reading=None,
                line_profile=None, attitude=None, line_la=None) -> ControlCommand:
        t = now()

        # MEASURED bank beats dead-reckoned bank: the dead-reckoned estimate
        # integrates our own commands and has no external reference at all.
        att_ok = bool(getattr(attitude, 'valid', False))
        meas_roll = float(getattr(attitude, 'roll', 0.0)) if att_ok else None
        meas_pitch = float(getattr(attitude, 'pitch', 0.0)) if att_ok else 0.0
        a_up = float(getattr(attitude, 'a_up', 0.0)) if attitude is not None else None
        # v17 (advisor trick #2): the quadrotor is its own accelerometer.
        # a_up from COMMANDED thrust + fused attitude, hover self-calibrated
        # by the trim integrator. The measured accel a_up carried the bias
        # that poisoned vvert twice tonight; the command model has none.
        if config.USE_MODEL_ACCEL and att_ok:
            s_pre = self._est.get()
            hover_eff = config.HOVER_THRUST + self._thrust_trim
            cb = float(np.cos(s_pre.bank)) * float(np.cos(meas_pitch))
            climb = -s_pre.vvert
            a_up = ((self._last_thrust / max(hover_eff, 0.15)) * config.GRAVITY * cb
                    - config.GRAVITY - config.MODEL_DRAG_Z * climb)
            a_up = float(np.clip(a_up, -config.ATT_AUP_CLIP, config.ATT_AUP_CLIP))
        line_off = self._line_offset(line_profile, line_reading) if config.USE_LINE_FOLLOWING else None

        if secondary is not None:
            self._last_next_bearing = secondary.position[0] / max(secondary.distance, 1.0)

        self._est.predict(self._cmd_roll, self._cmd_pitch, t,
                          meas_roll=meas_roll, a_up=a_up)

        if t < self._straight_until:
            s = self._est.get()
            bank_for_comp = meas_roll if (config.USE_MEASURED_BANK and att_ok) else s.bank
            bank_comp = self._bank_comp(bank_for_comp, meas_pitch)
            # v26 COURSE PRIOR: the next leg is KNOWN. Bank/yaw into the known
            # turn and pre-climb the known altitude change starting the
            # instant the advance fires -- before the next gate is visible.
            tb_pp = float(np.clip(config.PP_BANK_PER_RAD * self._pp_turn,
                                  -0.25,
                                  0.25))
            # During the post-pass handoff the accelerometer attitude is often
            # invalid because the vehicle is still accelerating.  A bank target
            # in that interval is open-loop: it gets integrated as if it were
            # measured, then poisons the relative-state bank estimate and can
            # spiral into a 40--60 degree roll before the next gate is reacquired.
            # Keep the brief handoff yaw-only until attitude becomes trustworthy;
            # the live gate controller restores lateral authority once a target
            # is visible.  This is deliberately limited to the handoff branch.
            if primary is not None:
                # A visible gate gets a small, bounded lateral cue even while
                # the post-pass timer is active.  This prevents the vehicle
                # from drifting past a clearly visible next gate, while the
                # cap keeps the blind handoff from becoming a full turn.
                px = float(primary.position[0])
                pz = max(float(primary.distance), 0.5)
                tb_pp = float(np.clip(0.18 * (px / pz), -0.12, 0.12))
            else:
                tb_pp = 0.0
            # Post-pass handoff must not continue building bank after the
            # measured attitude is already substantially tilted.  Keep yaw
            # and forward handoff active, but make roll recovery the priority.
            if att_ok and abs(bank_for_comp) > 0.35:
                tb_pp = 0.0
            lr, lp = self._level_rates(bank_for_comp, meas_pitch, att_ok,
                                       target_pitch_angle=config.COMMIT_PITCH_RAD,
                                       target_bank=tb_pp)
            # Keep roll bounded during the handoff; once the normal tracking
            # branch takes over it restores full lateral authority.
            self._cmd_roll = float(np.clip(
                self._slew(self._cmd_roll, lr, self.MAX_RATE_STEP),
                -0.12, 0.12))
            self._cmd_pitch = self._slew(self._cmd_pitch, lp, self.MAX_RATE_STEP)
            if primary is not None:
                # Once the next gate is visible, use its measured bearing for
                # the camera handoff.  The course prior is only a blind-search
                # cue; continuing to yaw from it can rotate away from a gate
                # that is already in frame.
                px = float(primary.position[0])
                pz = max(float(primary.distance), 0.5)
                yaw_target = float(np.clip(config.STATE_KP_YAW * (px / pz),
                                           -self.YAW_RATE_LIMIT,
                                           self.YAW_RATE_LIMIT))
            else:
                yaw_target = float(np.clip(config.PP_YAW_PER_RAD * self._pp_turn,
                                           -self.YAW_RATE_LIMIT,
                                           self.YAW_RATE_LIMIT))
            self._cmd_yaw = self._slew(self._cmd_yaw, yaw_target,
                                       self.MAX_RATE_STEP)
            climb_ff = float(np.clip(config.PP_CLIMB_GAIN * self._pp_climb,
                                     -0.020, config.PP_CLIMB_CLIP))
            sink = 0.0 if self._pp_climb > 0.3 else config.COMMIT_SINK_THRUST
            thr = float(np.clip(config.HOVER_THRUST + self._thrust_trim + bank_comp
                                + climb_ff - sink,
                                config.MIN_FORWARD_THRUST,
                                min(config.MAX_THRUST, config.CLIMB_CEILING + bank_comp)))
            self.roll_debug = self._dbg("post_pass_turn", est_bank=bank_for_comp,
                                        target_bank=tb_pp, vert_corr=climb_ff,
                                        a_up=a_up or 0.0, meas_pitch=meas_pitch,
                                        thrust_trim=self._thrust_trim, state_vert=s.vert)
            return self._emit(thr, "post_pass_turn")

        if primary is None:
            s = self._est.get()
            bank_for_comp = meas_roll if (config.USE_MEASURED_BANK and att_ok) else s.bank
            bank_comp = self._bank_comp(bank_for_comp, meas_pitch)

            # ---- COMMIT-THROUGH (v8). The lock reliably dies ~1m before the
            # gate because the gate outgrows the frame. v7 fell into settle
            # here and drifted OVER the top rail during the blind seconds.
            # Instead: if the lock was lost inside commit range, level the
            # wings, hold thrust at exact hover+trim (no climb terms, no
            # floors), keep slight forward pitch, and fly straight through.
            if ((t - self._last_track_t) < 0.25
                    and self._last_track_rng < config.COMMIT_TRIGGER_M
                    and abs(self._last_track_lat) >= config.COMMIT_ALIGN_LAT_M
                    and t >= self._commit_until and t >= self._backoff_until):
                # misaligned close-range loss: BACK OFF for room, re-approach
                self._backoff_until = t + config.BACKOFF_S
            if ((t - self._last_track_t) < 0.25
                    and self._last_track_rng < config.COMMIT_TRIGGER_M
                    and abs(self._last_track_lat) < config.COMMIT_ALIGN_LAT_M
                    and t >= self._commit_until):
                hold_s = float(np.clip(
                    self._last_track_rng / max(s.vrng, 1.0) + 0.15,
                    config.COMMIT_HOLD_S_MIN, config.COMMIT_HOLD_S_MAX))
                self._commit_until = t + hold_s
            if t < self._backoff_until:
                lr, lp = self._level_rates(bank_for_comp, meas_pitch, att_ok,
                                           target_pitch_angle=config.BACKOFF_PITCH_RAD,
                                           target_bank=0.0)
                self._cmd_roll = self._slew(self._cmd_roll, lr, self.MAX_RATE_STEP)
                self._cmd_pitch = self._slew(self._cmd_pitch, lp, self.MAX_RATE_STEP)
                self._cmd_yaw = self._slew(self._cmd_yaw, 0.0, self.MAX_RATE_STEP)
                vv = float(np.clip(s.vvert, -config.VVERT_INFLUENCE_CLIP,
                                   config.VVERT_INFLUENCE_CLIP))
                bo_thrust = float(np.clip(
                    config.HOVER_THRUST + self._thrust_trim + bank_comp
                    + config.STATE_KD_THRUST_VVERT * vv,
                    config.MIN_FORWARD_THRUST, config.MAX_THRUST))
                self.roll_debug = self._dbg("backoff", est_bank=bank_for_comp,
                                            a_up=a_up or 0.0, meas_pitch=meas_pitch,
                                            thrust_trim=self._thrust_trim,
                                            state_vert=s.vert)
                return self._emit(bo_thrust, "backoff")

            if t < self._commit_until:
                lr, lp = self._level_rates(bank_for_comp, meas_pitch, att_ok,
                                           target_pitch_angle=config.COMMIT_PITCH_RAD,
                                           target_bank=0.0)
                self._cmd_roll = self._slew(self._cmd_roll, lr, self.MAX_RATE_STEP)
                self._cmd_pitch = self._slew(self._cmd_pitch, lp, self.MAX_RATE_STEP)
                self._cmd_yaw = self._slew(self._cmd_yaw, 0.0, self.MAX_RATE_STEP)
                commit_thrust = float(np.clip(
                    config.HOVER_THRUST + self._thrust_trim + bank_comp
                    - config.COMMIT_SINK_THRUST,
                    config.MIN_FORWARD_THRUST, config.MAX_THRUST))
                self.roll_debug = self._dbg("commit", est_bank=bank_for_comp,
                                            a_up=a_up or 0.0, meas_pitch=meas_pitch,
                                            thrust_trim=self._thrust_trim,
                                            state_vert=s.vert)
                return self._emit(commit_thrust, "commit")
            # Bank compensation applies here too: post-pass search happens
            # exactly when the drone is still banked from the turn, and
            # plain HOVER_THRUST was letting it sink through the corner.
            #
            # VERTICAL FEEDBACK (v5). The no-gate branches used to command
            # HOVER + bank_comp OPEN LOOP -- no rate damping, no trim. With
            # hover mis-set by even a few thousandths the drone just climbs
            # (or sinks) unboundedly: on v4_trial1 it climbed at ~1.5 m/s^2
            # for TEN SECONDS of settle, ending 40 m above the course. That
            # is the "still clips gate 0/1": it entered the gate already
            # rising fast from the previous no-gate stretch.
            # vvert = -climb_rate, so +k*vvert opposes the motion; the trim
            # integrator learned during tracking is reused here.
            vv = float(np.clip(s.vvert, -config.VVERT_INFLUENCE_CLIP,
                               config.VVERT_INFLUENCE_CLIP))
            hold_damp = (config.STATE_KD_THRUST_VVERT * vv
                         if config.USE_VERTICAL_INERTIA else 0.0)
            # v5 also learned trim from vvert here. DELETED in v6: a_up
            # carries attitude-leak bias, the unanchored vvert integral turned
            # it into a fake -1.5 m/s, and the trim dutifully drove thrust to
            # MINIMUM on garbage (v5_trial1, t=8-12, trim pinned -0.030,
            # thrust 0.240, ending in a 0.24<->0.40 thrust fight). The trim
            # learns ONLY while tracking, where vert anchors it. Here it just
            # holds its learned value.
            self._last_trim_t = t
            hold_thrust = float(np.clip(config.HOVER_THRUST + bank_comp
                                        + hold_damp + self._thrust_trim,
                                        config.MIN_FORWARD_THRUST,
                                        min(config.MAX_THRUST,
                                            config.CLIMB_CEILING + bank_comp)))
            # ---- LINE FOLLOW: the only steering reference when no gate is
            # locked. On trial1 that was 1128 of 2253 ticks -- half the run
            # spent in 'settle', pitch zeroed, drifting. The line is visible
            # in exactly those moments.
            # ---- PURE-PURSUIT LINE FLIGHT (v7): fly AT the farthest visible
            # point of the racing line. Bank toward it (coordinated with yaw),
            # climb or descend by its elevation, and hold a cruise pitch so
            # the vehicle translates instead of hovering in place. This is
            # the whole flight mode when no gate is locked.
            recently_at_gate = ((t - self._last_track_t) < config.PURSUIT_LOCKOUT_S
                                and self._last_track_rng < 4.0)
            if (line_la is not None and config.USE_ATTITUDE_CONTROL and att_ok
                    and not recently_at_gate):
                return self._pursuit_tick(s, line_la, meas_roll, meas_pitch, att_ok,
                                          bank_for_comp, bank_comp, hold_thrust, a_up,
                                          source="line_pursuit")

            if False:
                lat_ang, elev_ang, la_px = line_la
                roll_limit = self._roll_limit(s.vrng) * config.LINE_MAX_ROLL_FRAC
                tb = float(np.clip(config.LINE_BANK_GAIN * lat_ang,
                                   -config.MAX_BANK_RAD, config.MAX_BANK_RAD))
                # speed follows curvature: full cruise on a straight line,
                # fading to zero as the path bends, hard BRAKE past the
                # hard-turn threshold -- a hairpin (next gate behind this
                # one) is flown as brake-and-rotate, not as a flyby into
                # the wall.
                sev = min(1.0, abs(lat_ang) / config.LINE_HARD_TURN_RAD)
                if abs(lat_ang) >= config.LINE_HARD_TURN_RAD:
                    tp = config.LINE_BRAKE_PITCH_RAD
                else:
                    tp = config.LINE_CRUISE_PITCH_RAD * (1.0 - sev)
                lr, lp = self._level_rates(bank_for_comp, meas_pitch, att_ok, tp, tb)
                self._cmd_roll = self._slew(self._cmd_roll, lr, self.MAX_RATE_STEP)
                self._cmd_roll = float(np.clip(self._cmd_roll, -roll_limit, roll_limit))
                self._cmd_pitch = self._slew(self._cmd_pitch, lp, self.MAX_RATE_STEP)
                self._cmd_yaw = self._slew(self._cmd_yaw,
                                           float(np.clip(config.LINE_YAW_GAIN * lat_ang
                                                         + config.YAW_COORD_GAIN * tb,
                                                         -self.YAW_RATE_LIMIT,
                                                         self.YAW_RATE_LIMIT)),
                                           self.MAX_RATE_STEP)
                # asymmetric: descend authority stays full, CLIMB from the
                # line is tightly capped -- v7's pinned-at-clip climb came
                # from exactly this term.
                elev_term = float(np.clip(config.LINE_ELEV_GAIN * elev_ang,
                                          -config.LINE_ELEV_CLIP,
                                          config.LINE_ELEV_CLIMB_CLIP))
                thrust = float(np.clip(hold_thrust + elev_term,
                                       config.MIN_FORWARD_THRUST,
                                       min(config.MAX_THRUST,
                                           config.CLIMB_CEILING + bank_comp)))
                self.roll_debug = self._dbg("line_pursuit", line_offset=lat_ang,
                                            roll_limit=roll_limit, est_bank=bank_for_comp,
                                            a_up=a_up or 0.0, meas_pitch=meas_pitch,
                                            thrust_trim=self._thrust_trim,
                                            state_vert=s.vert, target_bank=tb,
                                            target_pitch_angle=tp, vert_corr=elev_term)
                return self._emit(thrust, "line_pursuit")

            # (unreachable legacy block retained above; real pursuit lives in
            #  _pursuit_tick so the gate-track branch can reuse it)

            # legacy fallback: near-row offset steering (no attitude available)
            if line_off is not None:
                roll_limit = self._roll_limit(s.vrng) * config.LINE_MAX_ROLL_FRAC
                speed_err = s.vrng - config.CRUISE_SPEED_MS
                target_roll = float(np.clip(config.KP_LINE_NO_GATE * line_off,
                                            -roll_limit, roll_limit))
                if bank_for_comp > config.MAX_BANK_RAD:
                    target_roll = min(target_roll, 0.0)
                elif bank_for_comp < -config.MAX_BANK_RAD:
                    target_roll = max(target_roll, 0.0)
                target_pitch = float(np.clip(config.KP_SPEED_STATE * speed_err,
                                             -config.MAX_ACCEL_PITCH,
                                             config.MAX_BRAKE_PITCH))
                self._cmd_roll = self._slew(self._cmd_roll, target_roll, self.MAX_RATE_STEP)
                self._cmd_roll = float(np.clip(self._cmd_roll, -roll_limit, roll_limit))
                self._cmd_pitch = self._slew(self._cmd_pitch, target_pitch, self.MAX_RATE_STEP)
                self._cmd_yaw = self._slew(self._cmd_yaw, config.STATE_KP_YAW * line_off * 0.5,
                                           self.MAX_RATE_STEP)
                self.roll_debug = self._dbg("line_only", line_offset=line_off,
                                            roll_limit=roll_limit, est_bank=bank_for_comp,
                                            a_up=a_up or 0.0, meas_pitch=meas_pitch,
                                            thrust_trim=self._thrust_trim, state_vert=s.vert)
                return self._emit(hold_thrust, "line_follow")

            if t < self._search_until and self._search_dir != 0.0:
                self._cmd_yaw = self._slew(self._cmd_yaw, self._search_dir * config.SEARCH_YAW_RATE, self.MAX_RATE_STEP)
                lr, lp = self._level_rates(bank_for_comp, meas_pitch, att_ok,
                                           target_bank=self._search_dir * config.SEARCH_ROLL)
                self._cmd_roll = self._slew(self._cmd_roll, lr, self.MAX_RATE_STEP)
                self._cmd_pitch = self._slew(self._cmd_pitch, lp, self.MAX_RATE_STEP)
                self.roll_debug = self._dbg("search", a_up=a_up or 0.0, meas_pitch=meas_pitch, thrust_trim=self._thrust_trim, state_vert=s.vert)
                return self._emit(hold_thrust, "gate_search")
            lr, lp = self._level_rates(bank_for_comp, meas_pitch, att_ok)
            self._cmd_roll = self._slew(self._cmd_roll, lr, self.MAX_RATE_STEP)
            self._cmd_pitch = self._slew(self._cmd_pitch, lp, self.MAX_RATE_STEP)
            self._cmd_yaw = self._slew(self._cmd_yaw, 0.0, self.MAX_RATE_STEP)
            self.roll_debug = self._dbg("settle", est_bank=bank_for_comp, a_up=a_up or 0.0, meas_pitch=meas_pitch, thrust_trim=self._thrust_trim, state_vert=s.vert)
            return self._emit(hold_thrust, "settle")

        self._search_until = 0.0

        det_lat, det_vert, det_rng = self._det_to_relative(primary)
        self._est.correct(det_lat, det_vert, det_rng, t)
        s = self._est.get()
        # Immediately after a gate advance, the dead-reckoned state can drift
        # while the new gate is first being acquired.  Give the fresh camera
        # pose authority for a short window; afterward use the normal filtered
        # state and velocity model.
        handoff_live = (self._active_idx >= 1 and primary is not None
                        and t < self._straight_until + 2.0)
        control_lat = det_lat if handoff_live else s.lat
        control_vert = det_vert if handoff_live else s.vert
        control_rng = det_rng if handoff_live else s.rng
        self._last_track_rng = s.rng
        self._last_track_lat = s.lat
        self._last_track_t = t
        self._commit_until = 0.0

        # v28 ALIGNED-STALL -> FORCED COMMIT: centred + close + stopped for
        # STALL_COMMIT_S means the deliberation machinery has nothing left to
        # offer -- punch straight through the aperture.
        if (s.rng < config.STALL_COMMIT_RNG_M
                and abs(s.lat) < config.STALL_COMMIT_LAT_M
                and abs(s.vrng) < config.STALL_COMMIT_VRNG):
            if self._stall_since < 0:
                self._stall_since = t
            elif t - self._stall_since > config.STALL_COMMIT_S:
                self._force_commit_until = t + 0.8
                self._stall_since = -1.0
        else:
            self._stall_since = -1.0

        if t < self._force_commit_until:
            bank_for_comp2 = meas_roll if (config.USE_MEASURED_BANK and att_ok) else s.bank
            bank_comp2 = self._bank_comp(bank_for_comp2, meas_pitch)
            lr, lp = self._level_rates(bank_for_comp2, meas_pitch, att_ok,
                                       target_pitch_angle=-0.12,  # firm push
                                       target_bank=0.0)
            self._cmd_roll = self._slew(self._cmd_roll, lr, self.MAX_RATE_STEP)
            self._cmd_pitch = self._slew(self._cmd_pitch, lp, self.MAX_RATE_STEP)
            self._cmd_yaw = self._slew(self._cmd_yaw, 0.0, self.MAX_RATE_STEP)
            fc_thrust = float(np.clip(config.HOVER_THRUST + self._thrust_trim + bank_comp2,
                                      config.MIN_FORWARD_THRUST, config.MAX_THRUST))
            self.roll_debug = self._dbg("stall_commit", est_bank=bank_for_comp2,
                                        a_up=a_up or 0.0, meas_pitch=meas_pitch,
                                        thrust_trim=self._thrust_trim, state_vert=s.vert)
            return self._emit(fc_thrust, "stall_commit")
        bank_for_comp = meas_roll if (config.USE_MEASURED_BANK and att_ok) else s.bank
        bank_comp = self._bank_comp(bank_for_comp, meas_pitch)

        # upcoming-corner severity (drives BOTH setpoint bias and speed plan)
        severity, sev_known = self._turn_severity()

        # setpoint on line toward next gate (unchanged: needs a visible secondary)
        setpoint_lat = 0.0
        if secondary is not None and s.rng < config.SETPOINT_BIAS_RANGE_M:
            nb = self._last_next_bearing or 0.0
            # Bias is a fraction of the half-APERTURE (what the drone must fit
            # through), not of the outer frame. GATE_SIZE_M is the 2.7m outer
            # boundary; using it here overstated the usable shift by 1.8x.
            max_shift = config.SETPOINT_BIAS_FRAC * (config.GATE_INNER_M * 0.5)
            approach = float(np.clip(1.0 - s.rng / config.SETPOINT_BIAS_RANGE_M, 0.0, 1.0))
            setpoint_lat = float(np.clip(np.sign(nb) * max_shift * approach, -max_shift, max_shift))
            # v11: taper the bias OUT inside 3m -- it was still shifting the
            # aim up to 0.28m off-centre AT the plane, which plus tracking
            # scatter is an edge hit. Entry shaping happens on approach; the
            # plane itself is crossed dead-centre.
            setpoint_lat *= float(np.clip(s.rng / 3.0, 0.0, 1.0))

        # LATERAL -- INERTIA-AWARE. Steer to null the lateral miss PREDICTED
        # at the gate plane, not the offset measured right now. The drone
        # carries real sideways momentum through a turn; correcting only the
        # present error means discovering the miss at the doorstep, when
        # there is no range left to fix it.
        #   time_to_gate = rng / closing_speed
        #   predicted_lat = lat + vlat * time_to_gate
        # This is a lead term, so it depends on vlat being right -- which is
        # exactly what the g*tan(bank) fix and the measured-roll source are
        # for. Do not enable it on a stack with the old roll-rate proxy.
        if config.USE_PREDICTIVE_LATERAL:
            ttg = control_rng / max(s.vrng, config.PRED_MIN_CLOSING_MS)
            ttg = float(np.clip(ttg, 0.0, config.PRED_MAX_LOOKAHEAD_S))
            lead = float(np.clip(s.vlat * ttg,
                                 -config.PRED_LAT_MAX_LEAD_M,
                                 config.PRED_LAT_MAX_LEAD_M))
            predicted_lat = control_lat + lead
        else:
            ttg = 0.0
            predicted_lat = control_lat

        lat_err = setpoint_lat - predicted_lat
        roll_limit = self._roll_limit(s.vrng)
        if handoff_live:
            roll_limit = max(roll_limit, config.HANDOFF_ROLL_RATE_LIMIT)
        if config.USE_ATTITUDE_CONTROL and att_ok:
            # desired lateral ACCELERATION, converted to a bank angle below
            lat_kd = config.ATT_KD_LAT
            # The first visible target after a pass is in a newly re-anchored
            # transverse frame.  Full derivative damping at that instant can
            # cancel the needed correction while the gate is still far off
            # axis.  Soften it only during this short reacquisition window;
            # normal tracking keeps the tuned gain.
            if self._active_idx >= 1 and t < self._straight_until + 1.0:
                lat_kd *= 0.35
            p_lat = config.ATT_KP_LAT * lat_err
            d_lat = lat_kd * s.vlat
            # Never let a noisy/early velocity estimate reverse the turn while
            # the gate is still materially off-axis.  Once the position error
            # is small, the full derivative term is restored for braking.
            if abs(lat_err) > 1.0 and p_lat * d_lat > 0.0:
                d_lat = float(np.sign(d_lat) * min(abs(d_lat), 0.70 * abs(p_lat)))
            roll_cmd = p_lat - d_lat
        else:
            roll_cmd = config.STATE_KP_LAT * lat_err - config.STATE_KD_LAT * s.vlat

        # LINE BLEND: the cyan line is the intended racing path, so let it
        # shape steering while the gate is still far. Authority fades out as
        # the gate closes -- the gate is the hard constraint, the line is
        # only the suggestion for how to get there.
        line_term = 0.0
        if line_off is not None:
            line_w = float(np.clip(s.rng / config.LINE_BLEND_RANGE_M, 0.0, 1.0))
            if config.USE_ATTITUDE_CONTROL and att_ok:
                line_term = config.ATT_KP_LINE * line_off * line_w
            else:
                line_term = config.KP_LINE_WITH_GATE * line_off * line_w
            roll_cmd += line_term

        if config.USE_ATTITUDE_CONTROL and att_ok:
            # roll_cmd is a desired lateral ACCELERATION. The bank that
            # produces it is bank = atan(a_lat / g) -- the exact inverse of the
            # g*tan(bank) model the estimator uses.
            target_bank = float(np.clip(config.ATT_LATERAL_SIGN *
                                        np.arctan(roll_cmd / config.GRAVITY),
                                        -config.MAX_BANK_RAD, config.MAX_BANK_RAD))
            target_roll = float(np.clip(config.K_ATT_ROLL * (target_bank - bank_for_comp),
                                        -roll_limit, roll_limit))
            # If the measured vehicle is already substantially banked, do not
            # keep pursuing lateral error with another bank command.  Recover
            # toward level first; otherwise the lateral loop can reinforce a
            # runaway attitude during a noisy handoff.
            if att_ok and abs(bank_for_comp) > 0.35:
                target_bank = 0.0
                target_roll = float(np.clip(
                    config.K_ATT_ROLL * (target_bank - bank_for_comp),
                    -roll_limit, roll_limit))
        else:
            target_bank = 0.0
            target_roll = float(np.clip(roll_cmd, -roll_limit, roll_limit))
            if bank_for_comp > config.MAX_BANK_RAD:
                target_roll = min(target_roll, 0.0)   # only allow rolling back level
            elif bank_for_comp < -config.MAX_BANK_RAD:
                target_roll = max(target_roll, 0.0)

        # YAW (raw detection, keep gate centred)
        x, y, z = primary.position
        dist = max(primary.distance, 0.5)
        yaw_err = x / dist
        # scheduled gain: docile near boresight, aggressive when the gate is
        # about to leave (or has just entered) the field of view
        ae = abs(yaw_err)
        if ae <= config.YAW_SCHED_LO:
            kyaw = config.STATE_KP_YAW
        elif ae >= config.YAW_SCHED_HI:
            kyaw = config.KP_YAW_FAR
        else:
            u = (ae - config.YAW_SCHED_LO) / (config.YAW_SCHED_HI - config.YAW_SCHED_LO)
            kyaw = config.STATE_KP_YAW + (config.KP_YAW_FAR - config.STATE_KP_YAW) * u
        kyaw *= float(np.clip(config.YAW_CLOSE_RANGE_FLOOR + s.rng / 10.0,
                              config.YAW_CLOSE_RANGE_FLOOR, 1.0))
        coord = config.YAW_COORD_GAIN * float(np.clip(s.vrng / 2.5, 0.0, 1.0))
        target_yaw = float(np.clip(config.ATT_YAW_SIGN *
                                   (kyaw * yaw_err + coord * target_bank),
                                   -self.YAW_RATE_LIMIT, self.YAW_RATE_LIMIT))

        # VERTICAL: INERTIA-AWARE, same treatment as lateral. Drive the vert
        # PREDICTED at the gate plane to zero, not the current offset.
        #   vert is "+ = gate above us"; vvert = d(vert)/dt, so climbing makes
        #   vvert negative.
        # With vvert now a real measured quantity (it was structurally zero
        # before), STATE_KD_VERT finally does something and this loop stops
        # being pure proportional.
        if config.USE_VERTICAL_INERTIA:
            ttg_v = float(np.clip(s.rng / max(s.vrng, config.PRED_MIN_CLOSING_MS),
                                  0.0, config.PRED_VERT_MAX_S))
            vlead = float(np.clip(s.vvert * ttg_v,
                                  -config.PRED_VERT_MAX_LEAD_M,
                                  config.PRED_VERT_MAX_LEAD_M))
            # v16: the reduced offset applies ONLY when genuinely climbing
            # to an elevated gate FROM AFAR (rng > 4). Close-range vert is
            # bias-suspect (bottom-edge clipping drags the perceived centre
            # up), and v15's readings straddled the 0.3 threshold at the
            # doorstep -- stripping the protective offset at gate 1 and
            # putting it into the top rail. Close range: deep offset, always.
            aim = (config.VERT_AIM_OFFSET_LOW_M
                   if (control_vert > 0.5 and control_rng > 4.0)
                   else config.VERT_AIM_OFFSET_M)
            vert_err = (control_vert - aim) + vlead
        else:
            ttg_v = 0.0
            aim = (config.VERT_AIM_OFFSET_LOW_M
                   if (control_vert > 0.5 and control_rng > 4.0)
                   else config.VERT_AIM_OFFSET_M)
            vert_err = control_vert - aim
        vert_pitch = config.STATE_KP_VERT * vert_err - config.STATE_KD_VERT * s.vvert

        # SPEED: brake-point profile (replaces constant-with-step target)
        target_speed, v_gate = self._plan_target_speed(s.rng, severity)
        speed_err = s.vrng - target_speed
        if config.USE_ATTITUDE_CONTROL and att_ok:
            # Nose-up ANGLE for braking. The old MAX_BRAKE_PITCH = 0.12 was a
            # RATE cap, so a brake demand produced a brief nose-up twitch that
            # slewed straight back to level -- no sustained decelerating
            # attitude ever formed, and A_BRAKE_PLAN's 0.8 m/s2 was optimistic
            # about a brake that barely existed.
            # desired DECELERATION -> nose-up angle. Positive speed_err means
            # too fast, so we want to decelerate, so we want nose up.
            # NO-BRAKE CORRIDOR: inside NO_BRAKE_RANGE_M the vehicle is
            # committed to the gate -- brake authority shrinks to nearly
            # nothing and the speed floor guarantees it keeps moving through
            # the plane instead of stopping in front of it.
            brake_cap = config.MAX_BRAKE_PITCH_RAD
            # v19 ARC REALIGN: close, slow, badly misaligned, and the racing
            # line is visible -> fly the line's arc instead of homing on the
            # gate. The line curves around INTO the gate; direct homing from
            # here produces the two-turns-at-once swing.
            if (config.USE_ARC_REALIGN and s.rng < 4.5 and abs(s.lat) > config.CORRIDOR_ALIGN_LAT_M
                    and s.vrng < 1.6 and line_la is not None
                    and config.USE_ATTITUDE_CONTROL and att_ok):
                hold = float(np.clip(config.HOVER_THRUST + self._thrust_trim + bank_comp,
                                     config.MIN_FORWARD_THRUST, config.MAX_THRUST))
                return self._pursuit_tick(s, line_la, meas_roll, meas_pitch, att_ok,
                                          bank_for_comp, bank_comp, hold, a_up,
                                          source="arc_realign")

            if s.rng < config.NO_BRAKE_RANGE_M:
                if abs(s.lat) <= config.CORRIDOR_ALIGN_LAT_M:
                    brake_cap = config.NEAR_GATE_BRAKE_MAX_RAD
                    target_speed = max(target_speed, config.COMMIT_MIN_PUSH_SPEED_MS)
                else:
                    # misaligned at the doorstep: do NOT ram past. Moderate
                    # brake, slow to realign speed, let bank/yaw square up.
                    brake_cap = config.CORRIDOR_MISALIGNED_BRAKE_RAD
                    target_speed = config.CORRIDOR_MISALIGNED_SPEED_MS
                speed_err = s.vrng - target_speed
            speed_pitch = float(np.clip(
                np.arctan(config.ATT_KP_SPEED * speed_err / config.GRAVITY),
                -config.MAX_ACCEL_PITCH_RAD, brake_cap))
            # During a post-pass corner the locked next gate can remain
            # visibly off-axis while the vehicle's closing speed briefly
            # reverses.  Keep a small forward attitude in that case so the
            # turn does not become a lateral orbit; gate 0 keeps the original
            # launch/approach behavior.
            if (self._active_idx >= 1 and s.rng > config.NO_BRAKE_RANGE_M
                    and abs(s.lat) > config.CORRIDOR_ALIGN_LAT_M
                    and s.vrng < 0.0):
                speed_pitch = min(speed_pitch,
                                  config.OFF_AXIS_FORWARD_PITCH_RAD)
            # altitude belongs to the thrust channel; pitch only trims it
            target_pitch_angle = float(np.clip(
                speed_pitch + config.VERT_PITCH_ANGLE_SCALE * vert_pitch,
                -config.MAX_ACCEL_PITCH_RAD, brake_cap))
            target_pitch = float(np.clip(
                config.K_ATT_PITCH * (target_pitch_angle - meas_pitch),
                -self.PITCH_RATE_LIMIT, self.PITCH_RATE_LIMIT))
        else:
            speed_pitch = float(np.clip(config.KP_SPEED_STATE * speed_err,
                                        -config.MAX_ACCEL_PITCH, config.MAX_BRAKE_PITCH))
            target_pitch_angle = 0.0
            target_pitch = float(np.clip(speed_pitch + vert_pitch,
                                         -self.PITCH_RATE_LIMIT, self.PITCH_RATE_LIMIT))

        self._cmd_roll = self._slew(self._cmd_roll, target_roll, self.MAX_RATE_STEP)
        # guarantee the log invariant even when the ceiling shrinks under us:
        self._cmd_roll = float(np.clip(self._cmd_roll, -roll_limit, roll_limit))
        self._cmd_pitch = self._slew(self._cmd_pitch, target_pitch, self.MAX_RATE_STEP)
        self._cmd_yaw = self._slew(self._cmd_yaw, target_yaw, self.MAX_RATE_STEP)

        # THRUST: altitude + rate damping + integral trim + bank compensation.
        vert_corr = config.STATE_THRUST_VERT_GAIN * vert_err
        # During post-pass reacquisition, a visibly lower gate still needs a
        # controlled descent, not an open-loop dive.  Cap only the negative
        # correction; upward authority and gate-1 behavior are unchanged.
        if (self._active_idx >= 1 and primary is not None
                and float(primary.position[1]) > 0.0):
            vert_corr = max(vert_corr,
                            config.POST_PASS_VISIBLE_DESCENT_CORR_MIN)
        # RATE DAMPING -- SIGN CORRECTED (v3 had this backwards and it was
        # POSITIVE FEEDBACK: measured mean +0.044 thrust added while climbing).
        # vert is "gate above us", so vvert = -climb_rate. Damping wants
        # -k*climb_rate = -k*(-vvert) = +k*vvert.
        vert_damp = config.STATE_KD_THRUST_VVERT * float(
            np.clip(s.vvert, -config.VVERT_INFLUENCE_CLIP,
                    config.VVERT_INFLUENCE_CLIP))

        # INTEGRAL TRIM. Absorbs hover-thrust error instead of guessing at it:
        # the v2 fit put hover nearer 0.280 than the configured 0.265, but with
        # R^2 = 0.51 that is not worth hard-coding. Clamped hard both ways.
        if self._last_trim_t is not None and s.healthy:
            dti = t - self._last_trim_t
            if 0.0 < dti < 0.2:
                dti = min(dti, config.DT_CLAMP_S)
                # Integrate ONLY near the setpoint. A large vert is a genuine
                # tracking error (climbing toward a high gate), not hover bias;
                # integrating it is windup, which is what pinned the trim at
                # its clamp for 29% of v3_trial1. Outside the band, leak.
                if abs(s.vert) < config.THRUST_I_BAND_M:
                    self._thrust_trim += config.THRUST_I_GAIN * s.vert * dti
                else:
                    self._thrust_trim *= (1.0 - config.THRUST_I_LEAK * dti)
                self._thrust_trim = float(np.clip(self._thrust_trim,
                                                  -config.THRUST_I_CLAMP,
                                                  config.THRUST_I_CLAMP))
        self._last_trim_t = t

        thrust = (config.HOVER_THRUST + vert_corr + vert_damp
                  + self._thrust_trim + bank_comp)

        # Climb floor now only applies if we are NOT already climbing. The old
        # unconditional floor fought the damping term and forced thrust up even
        # while the drone was rising through the gate.
        climbing = config.USE_VERTICAL_INERTIA and s.vvert < -0.3
        if s.vert > config.STATE_LOW_TRIGGER_M and not climbing:
            thrust = max(thrust, config.HOVER_THRUST + config.LOW_GATE_CLIMB_FLOOR + bank_comp)
        # extend the ceiling by the bank feedforward (capped at MAX_THRUST) so
        # CLIMB_CEILING doesn't silently eat the compensation mid-turn:
        ceiling = min(config.MAX_THRUST, config.CLIMB_CEILING + bank_comp)
        thrust = float(np.clip(thrust, config.MIN_FORWARD_THRUST, ceiling))
        # During the post-pass turn, do not let the altitude loop turn a
        # horizontal reacquisition into a dive. Hold near hover until the
        # visible next gate is reasonably centered, then restore full vertical
        # tracking authority.
        if False and handoff_live and abs(float(primary.position[0])) > 1.0:
            thrust = max(thrust, config.HANDOFF_ALT_HOLD_MIN)

        pitch_err = -y / dist
        self.roll_debug = self._dbg("state_setpoint",
                                    setpoint_lat=setpoint_lat, lat_err=lat_err,
                                    gate_roll=target_roll, target_speed=target_speed,
                                    v_gate=v_gate, roll_limit=roll_limit,
                                    sev_known=sev_known,
                                    secondary_available=secondary is not None,
                                    turn_severity=severity, pitch_err=pitch_err,
                                    vert_corr=vert_corr, vert_err=vert_err,
                                    est_bank=bank_for_comp, line_offset=line_off,
                                    target_bank=target_bank, meas_pitch=meas_pitch,
                                    target_pitch_angle=target_pitch_angle,
                                    primary_line_hits=getattr(primary,'line_hits',0),
                                    sec_line_hits=getattr(secondary,'line_hits',0) if secondary is not None else 0,
                                    state_vvert=s.vvert, thrust_trim=self._thrust_trim,
                                    vert_damp=vert_damp, ttg_v=ttg_v, a_up=a_up or 0.0,
                                    line_term=line_term, ttg=ttg,
                                    predicted_lat=predicted_lat,
                                    att_valid=att_ok)
        return self._emit(thrust, "gate_track")
