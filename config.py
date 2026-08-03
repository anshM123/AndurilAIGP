"""
config.py
Tuning parameters for the autonomy stack.
"""

from pathlib import Path
import math

# ============ FEATURE FLAGS (added by the VADR-TS-003 conformance patch) ============
# Both default ON. Flip either to False to bisect a behaviour change against
# the pre-patch stack WITHOUT editing any other line.
USE_TILT_CORRECTION = True      # rotate camera ray by the spec's 20deg up-tilt
USE_BANK_LATERAL_ACCEL = True   # a_lat = g*tan(bank) instead of k*cmd_roll
USE_ATTITUDE_DEROTATION = True  # also de-rotate by MEASURED body pitch/roll
USE_MEASURED_BANK = True        # use measured roll where the attitude estimator is valid
USE_LINE_FOLLOWING = True       # steer on the cyan guide line
USE_PREDICTIVE_LATERAL = False  # keep the validated V28 lateral measurement path

# ============ ATTITUDE (attitude.py) -- ACCEL ONLY, NO GYRO ============
# Gyro integration was measured against the accel reference on trial1 and
# diverges 15.8 deg (best fit) to 26 deg (unity). It is not usable. The
# accelerometer IS: 89.9% of trial1 samples sit within 15% of 1g.
ATT_ACCEL_GATE_MS2 = 1.5     # reject |a| more than this off gravity
ATT_EMA_ALPHA = 0.06         # ~0.35s time constant at 30Hz frames
ATT_CLIP_RAD = 1.05          # ~60 deg sanity bound
ATT_AUP_CLIP = 20.0          # m/s^2 clamp on measured vertical accel

# ============ VERTICAL: REAL vvert + INERTIA (state.py / control.py) ============
# vvert previously had NO input channel at all -- state.py only decayed it, so
# it read +0.00 on every log line ever recorded and STATE_KD_VERT multiplied by
# zero. The altitude loop was pure PROPORTIONAL with a sensor lag, which
# overshoots by construction. That is what clips the top rail, not perception.
#
# Measured from v2_trial1: sustained -1.2 to -2.0 m/s^2 vertical accel
# (i.e. climbing) through t=2..6s, reaching +7.2 m/s climb rate before the
# first collision. Commanded thrust during gate_track averaged 0.2929 against
# a nominal hover of 0.2650.
USE_VERTICAL_INERTIA = True
USE_ATTITUDE_CONTROL = True  # command rates to close an ANGLE loop, not raw rates
STATE_K_VVERT = 0.25         # blend of detection-derived vvert into the estimate
STATE_KD_THRUST_VVERT = 0.090   # multi-seed sweep: stronger vertical-rate damping
                                # that followed the late rise (v11: 0.042)
STATE_K_VLAT = 0.20          # measured-velocity correction for vlat (was: none)
DT_CLAMP_S = 0.05            # v23 ENTROPY: a stalled loop tick used to
                             # integrate up to 0.2s in one step through every
                             # estimator -- a 4x kick applied at random times,
                             # different every run. All integrators now clamp
                             # dt to one nominal-ish step.
VVERT_LEAK = 0.45            # 1/s decay. RAISED from 0.12 after v5_trial1:
                             # a_up carries ~0.2 m/s^2 of attitude-leak bias,
                             # and a 8s integration horizon turned that into a
                             # fake -1.5 m/s vvert that poisoned the trim.
                             # ~2s horizon keeps the damping value, kills the
                             # navigation pretensions.
VVERT_INFLUENCE_CLIP = 2.5   # m/s cap on vvert wherever it drives thrust

# ============ ATTITUDE-LOOP GAINS (control.py) ============
# The controller computed target_roll = KP*lat_err - KD*vlat and sent it as a
# body RATE. A constant target therefore integrates into an ever-growing bank:
# the plant becomes an integrator and the loop picks up 90 deg of phase lag.
# That is the overshoot -- on v3_trial1 the roll command sat pinned at its
# ceiling for 46.8% of tracking ticks and pitch for 26.2%.
# Now those targets are ANGLES and the rate command closes on them against the
# measured attitude: rate = K_ATT * (target_angle - measured_angle).
K_ATT_ROLL = 2.2
K_ATT_PITCH = 2.2
# Outer loop is now stated in ACCELERATION, then converted to an angle by
# bank = atan(a_lat / g). Reusing the old rate gains as angle gains does not
# work: STATE_KP_LAT = 0.22 means 0.22 rad of bank per metre of error, which
# saturates on a 3 m error. In acceleration terms these are ordinary PD gains.
ATT_KP_LAT = 0.90            # m/s^2 per metre of lateral error
ATT_KD_LAT = 1.60            # tuned handoff damping
ATT_KP_SPEED = 1.30          # m/s^2 per m/s of speed error
ATT_KP_LINE = 1.10           # m/s^2 per unit of normalised line offset

# Scheduled yaw: low gain when the gate is near boresight (bank does the
# position work there; high yaw gain would re-create the pursuit curve), full
# authority when the gate is far off-axis (after a hard turn, yaw is the only
# way to bring it back into the camera's 90deg HFoV at all).
KP_YAW_FAR = 0.30            # == STATE_KP_YAW: the schedule is DISABLED.
                             # Swept 0.30-0.85 across 4 noise seeds in the
                             # rig; every aggressive value re-created the
                             # pursuit-curve overshoot and scored worse.
                             # Left plumbed in for track-specific tuning.
YAW_SCHED_LO = 0.15          # |x/z| below this: pure STATE_KP_YAW
YAW_SCHED_HI = 0.55          # |x/z| above this: pure KP_YAW_FAR
MAX_BRAKE_PITCH_RAD = 0.26   # ~15 deg => g*tan = 2.6 m/s2. REDUCED from 0.38:
                             # 20-deg excursions at speed balloon the drone
                             # upward -- the residual "over gate 1" was the
                             # brake itself.
                             # MAX_BRAKE_PITCH (0.12) was a RATE limit, so
                             # braking never built a sustained attitude at all.
MAX_ACCEL_PITCH_RAD = 0.26   # ~15 deg nose-down
VERT_PITCH_ANGLE_SCALE = 0.45  # v23: pitch shares the climb -- rise-and-rotate
                               # together instead of thrust alone lagging

# Cap the predictive lead in METRES, not just seconds. On v3_trial1
# predicted_lat differed from state_lat by more than 3 m on 37.6% of ticks --
# a lead term fed by a noisy velocity is a noise amplifier.
PRED_LAT_MAX_LEAD_M = 1.0    # tightened: 2.0 let noisy vlat pull the aim a
                             # full gate-width off the aperture
PRED_VERT_MAX_LEAD_M = 1.2

# Integral trim: only integrate NEAR the setpoint. Winding up on a large,
# legitimate tracking error (climbing toward a high gate) is not hover-bias
# correction, it is windup -- which is exactly what pinned it at the clamp.
THRUST_I_BAND_M = 1.0
THRUST_I_LEAK = 0.15         # 1/s decay toward zero when outside the band
PRED_VERT_MAX_S = 2.0        # v23: anticipate arrival at elevated gates earlier

# Integral trim on the thrust channel. Least-fragile way to absorb hover-thrust
# error: a least-squares fit of measured a_up against commanded thrust on
# v2_trial1 puts hover at ~0.2804 (R^2 only 0.51, 249 clean samples), against
# the configured 0.2650. Rather than bet the run on a noisy point estimate, let
# an integrator find it. Run calibrate_hover.py to measure it properly.
THRUST_I_GAIN = 0.010        # per (metre of vert error * second)
THRUST_I_CLAMP = 0.030       # anti-windup: hard bound on accumulated trim

GRAVITY = 9.81

# Control loop
CONTROL_RATE_HZ = 100
CONTROL_DT = 1.0 / CONTROL_RATE_HZ

# Recording / logging
RECORD_BY_DEFAULT = True
PRINT_TIMING_EVERY_N_LOOPS = 8
LOG_DIR = Path("logs")
RECORD_IMAGE_FORMAT = "jpg"
RECORD_IMAGE_QUALITY = 90
RECORDER_FLUSH_INTERVAL_S = 2.0

# ================= PERCEPTION / CAMERA =================
# CORRECTED against VADR-TS-003 sec 3.8. Previous values were fx=fy=800,
# cx=320, cy=240 -- cy=240 implies a 480px-tall image, but the stream is
# 640x360. Net effect of the old numbers: every range was ~1.85x too large
# (800*2.0 = 1600 vs the true 320*2.7 = 864), which silently corrupted the
# brake planner, the estimator's range gates, and the vertical loop.
MIN_GATE_AREA = 800

IMAGE_W = 640
IMAGE_H = 360

CAMERA_FX = 320.0
CAMERA_FY = 320.0
CAMERA_CX = 320.0
CAMERA_CY = 180.0

# NOTE ON THE SPEC'S "VFoV = 90deg": that label is wrong. fy=320 over a
# 360px height gives 2*atan(180/320) = 58.7deg vertical. The 90deg figure is
# the HORIZONTAL FoV (2*atan(320/320)). Trust the focal lengths.

# Camera is tilted 20 degrees UP from the body forward axis (sec 3.8).
# Consequence: a gate at the drone's OWN altitude lands ~fy*tan(20) = 116px
# BELOW image centre. Un-modelled, that is a phantom altitude command whose
# size scales with range.
CAMERA_TILT_UP_RAD = math.radians(20.0)

# Gate geometry (sec 3.7). The detector thresholds colour and takes the
# EXTERNAL contour, so the measured box is the OUTER boundary -> 2.7m.
# The inner aperture is what the drone actually has to fit through.
GATE_OUTER_M = 2.7
GATE_INNER_M = 1.5
GATE_SIZE_M = GATE_OUTER_M   # name kept for backward compatibility

# Controller (legacy shared)
KP_LATERAL = 1.2
KP_VERTICAL = 1.5
KP_YAW = 0.8
KP_APPROACH = 0.25

LOOKAHEAD_DISTANCE = 2.8
DESIRED_GATE_DISTANCE = 3.5

# Thrust scale (same-simulator empirical reference)
# !! UNCHANGED BY THIS PATCH, BUT READ THIS !!
# SET_ATTITUDE_TARGET thrust is normalised 0..1. Hover measured at 0.265
# means roughly 3.8:1 thrust-to-weight is AVAILABLE. MAX_THRUST = 0.400      # RAISED. Fitted thrust response a_up = 55.8*T - 15.78
                        # gives T/W 2.86 at full scale, so 0.400 is only 1.41:1
                        # -- still very conservative. At 0.315 the bank ceiling
                        # was acos(0.2827/0.315) = 0.46 rad, which is why hard
                        # corners were unflyable. caps
# you at 1.19:1 -- that is a config choice, not a physical limit. Every
# downstream conclusion in this file that begins "altitude physically cannot
# be held past bank X" is a consequence of this cap, not of the vehicle.
# Raise it in TRAINING mode only, one step at a time, and re-measure.
MIN_FORWARD_THRUST = 0.240
MAX_THRUST = 0.400      # RAISED. Fitted thrust response a_up = 55.8*T - 15.78
                        # gives T/W 2.86 at full scale, so 0.400 is only 1.41:1
                        # -- still very conservative. At 0.315 the bank ceiling
                        # was acos(0.2827/0.315) = 0.46 rad, which is why hard
                        # corners were unflyable.
HOVER_THRUST = 0.2827   # MEASURED. Least-squares fit of a_up vs commanded
                        # thrust over v2_trial1 (0.2804) and v3_trial1
                        # (0.2827). The old 0.2650 was 0.018 low, which the
                        # integral trim could not reach -- it pinned at its
                        # +0.030 clamp for 29% of v3_trial1.
CLIMB_CEILING = 0.385   # v23: was binding at 10m out on elevated gates -- the
                        # slow ceiling-limited climb is why it 'rises too late'

# Speed controller (legacy shared)
CRUISE_SPEED_MS = 1.5    # v20 SAFE MODE: completion over speed. 17 gates at
                         # ~2 m/s is minutes; the run limit is 8. Slow = every
                         # margin in the stack widens at once.
TURN_SPEED_MS = 2.3          # legacy rate-mode controller only (state stack now
                             # plans v_gate from turn severity instead)
NEAR_GATE_SPEED_MS = 1.6    # v11: 2.4 left lateral scatter at p90 +0.44; a touch slower buys alignment time
SPEED_NEAR_GATE_M = 5.0      # legacy rate-mode controller only

KP_SPEED = 0.035
MAX_BRAKE_PITCH = 0.12
MAX_ACCEL_PITCH = 0.030
COMMIT_MIN_PUSH_SPEED_MS = 1.3

# Altitude hold (legacy / shared)
VERT_CORR_SCALE = 0.30
BANK_FF_PROXY_GAIN = 0.14    # legacy rate-mode controller only. SUPERSEDED in the
                             # state controller by the physical hover/cos(bank)
                             # compensation driven by the dead-reckoned bank estimate
                             # -- the rate proxy was blind to sustained bank.
LOW_GATE_ERR_TRIGGER = 0.10
LOW_GATE_CLIMB_FLOOR = 0.028

# ================= STATE-BASED CONTROLLER (state.py + control.py) =================
STATE_ROLL_TO_ACCEL = 6.0
STATE_PITCH_TO_ACCEL = 6.0
STATE_VEL_DECAY = 0.8

STATE_K_LAT = 0.35
STATE_K_VERT = 0.35
STATE_K_RNG = 0.45
STATE_OUTLIER_LAT_M = 2.5
STATE_OUTLIER_RNG_M = 4.0

STATE_K_VEL = 0.40
STATE_VEL_MAX_MS = 20.0
STATE_MIN_DT = 0.03

STATE_KP_LAT = 0.22
STATE_KD_LAT = 0.10
STATE_KP_YAW = 0.30          # while lat loop active. REDUCED from 0.55. Yaw was chasing the gate
                             # BEARING while the lateral loop nulled the SAME
                             # signal -- a single bearing cannot separate "I am
                             # off to the side" from "I am pointing wrong".
                             # Yaw won, the drone flew a pursuit curve, and
                             # crossed gate 1 at 70 deg of yaw with the next
                             # gate behind it. Yaw now lags; bank does the
                             # position work.

ROLL_RATE_LIMIT = 0.28

KP_SPEED_STATE = 0.12

STATE_KP_VERT = 0.10
STATE_KD_VERT = 0.06
STATE_THRUST_VERT_GAIN = 0.040
STATE_LOW_TRIGGER_M = 0.4

SETPOINT_BIAS_FRAC = 0.45
SETPOINT_BIAS_RANGE_M = 10.0

# ============ SPEED PLAN: brake-point profile (control.py) ============
# Gate-crossing speed is planned from turn severity, then the allowed
# speed at range rng follows the braking parabola:
#   v_allow(rng) = sqrt(v_gate^2 + 2*A_BRAKE_PLAN*max(rng - BRAKE_MARGIN_M, 0))
# capped at CRUISE_SPEED_MS. Braking starts at the computed brake point
# for the corner ahead, on the straight -- structural replacement for the
# old constant-with-a-step-at-5m target.
V_TURN_MIN_MS = 1.1          # gate-crossing speed at turn_severity = 1.0
TURN_SEV_UNKNOWN = 0.6       # assumed severity when the next gate hasn't been
                             # seen -- cautious default; unknown corner = slow down
A_BRAKE_PLAN = 1.2     # v18: was 3.2 -- the plan promised more decel than a
                       # 15-deg nose-up delivers (2.6 m/s2), so braking began
                       # ~0.5m before the corridor: physically too late. At
                       # 1.2 the parabola starts shedding speed ~5m out and
                       # ARRIVES at the corridor already at v_gate.           # m/s^2 decel the PLAN assumes. CALIBRATE from logs:
                             # find a stretch where speed_pitch is pinned at
                             # +MAX_BRAKE_PITCH, read vrng off two timing lines,
                             # decel = dvrng/dt. Set this to ~80% of measured.
                             # Understating it only means braking starts earlier.
BRAKE_MARGIN_M = 3.6   # v18: was 2.5 -- the no-brake corridor STARTS at 3.5,
                       # so the braking window was the empty 0.1m between
                       # them and every turn was entered at full cruise
                       # (v17: target 2.50 throughout sev-0.9 approaches).
                       # Braking now completes BY the corridor entrance.         # reach v_gate this many metres BEFORE the gate

# ============ BANK-ANGLE DEAD RECKONING + THRUST BUDGET ============
# state.py integrates our own commanded roll rate into a bank estimate
# (same dead-reckoning philosophy as vlat/vvert -- NOT an IMU filter).
BANK_WASHOUT = 0.12          # 1/s decay of the bank estimate (inner-loop
                             # leveling / integration drift). If the drone still
                             # sinks late in LONG turns while printed bank has
                             # decayed toward 0, lower this (e.g. 0.06).
BANK_EST_CLIP = 0.70         # rad, sanity clip on the estimate
# THRUST BUDGET FACT: holding altitude in a bank needs HOVER_THRUST/cos(bank).
# With hover 0.265 and MAX_THRUST 0.315 that is impossible past ~0.57 rad.
# MAX_BANK_RAD is a hard stop below that limit -- do not raise above ~0.55.
MAX_BANK_RAD = 0.65     # RAISED with MAX_THRUST: holding altitude at bank b
                        # needs hover/cos(b) <= MAX_THRUST, i.e.
                        # acos(0.2827/0.400) = 0.78 rad. 0.65 keeps margin.
BANK_COMP_MAX = 0.120        # cap on the hover/cos(bank) thrust feedforward

# ============ CYAN GUIDE LINE (control.py) ============
# The line is rendered in the camera image in BOTH training and qualification
# blocks, so following it is legal -- it is pixels, not blocked telemetry.
# It is also the only steering reference available when no gate is locked,
# which on trial1 was 1128 of 2253 command ticks (50% of the run).
KP_LINE_NO_GATE = 0.30       # roll gain when the line is the ONLY reference
KP_LINE_WITH_GATE = 0.12     # roll gain when blended alongside a gate lock
LINE_FAR_WEIGHT = 0.65       # far row (lookahead) vs near row (current error)
LINE_BLEND_RANGE_M = 7.0     # beyond this range from the gate, trust the line more
LINE_MAX_ROLL_FRAC = 0.75    # line steering may not use the full roll ceiling

# ============ PURE-PURSUIT LINE FOLLOWING (v7) ============
# The old line mode steered on the NEAR row's offset and nothing else: no
# vertical reference (never descends to the path) and speed keyed to the
# gate-relative vrng (meaningless with no gate => hover-and-rotate). It also
# barely ever fired: the camera is tilted 20 deg UP, so when the drone is ON
# the path the near line sits below the field of view entirely -- v6_trial1
# spent 319 ticks in settle vs 34 in line_only.
# v7: find the FARTHEST visible line segment (topmost in the mask), convert
# it through the intrinsics + measured attitude into a level-frame ray, and
# fly at that point -- bank toward it, yaw toward it, climb/descend by its
# elevation, and hold a cruise pitch so the drone actually TRANSLATES.
LINE_LOOKAHEAD_MIN_PX = 12   # band pixel count to accept a lookahead point
LINE_BANK_GAIN = 1.6         # rad bank per rad of lateral angle to the point
LINE_YAW_GAIN = 0.9          # yaw rate per rad of lateral angle
LINE_ELEV_GAIN = 0.30        # thrust per rad of elevation to the point
LINE_ELEV_CLIP = 0.050       # v20: 0.080 dove it into the ground after
                             # cresting a gate; 0.050 descends without diving (v8 note:
                             # while the path dropped away below)
LINE_CRUISE_PITCH_RAD = -0.045  # v20 safe mode

# Aim-point bias at the gate: v6_trial1 crossed at vert = -0.35 median (drone
# 0.35 m ABOVE gate centre, p10 -0.60 -- brushing the top rail). Whatever the
# residual source (close-range bbox clipping biasing the centroid is the
# prime suspect), aiming below centre costs nothing in a 1.5 m aperture and
# converts "clips top" into "comfortably through".
# ============ NO-BRAKE CORRIDOR (v10) ============
# v9_trial1: vrng spiked to +7 near gates (noisy range derivative), the speed
# loop read massive overspeed AT THE DOORSTEP and commanded max nose-up --
# 39% of near-gate ticks had brake angle > 0.15 rad. Result: rapid stop in
# front of gate 2, falling backwards; and the balloon-climb over gate 1.
# Inside the corridor the vehicle is COMMITTED: brake pitch is capped tiny,
# target speed is floored, and hard braking happens before or after, never at
# the plane.
NO_BRAKE_RANGE_M = 3.5
NEAR_GATE_BRAKE_MAX_RAD = 0.08
CORRIDOR_ALIGN_LAT_M = 1.1   # v12: the no-brake floor only applies when
                             # roughly AIMED at the aperture. Misaligned
                             # (|lat| beyond this) => allow moderate braking
                             # (0.16) and slow to realign instead of ramming
                             # past at full corridor speed (v11: pushed past
                             # gate 2 at 2.4 m/s with |lat|>1).
CORRIDOR_MISALIGNED_BRAKE_RAD = 0.16
CORRIDOR_MISALIGNED_SPEED_MS = 1.6   # v14: 1.0 killed momentum -- v13 stopped
                                     # DEAD at gate 2's plane (vrng -0.6 at rng
                                     # 1.8) and drifted into the frame while
                                     # wallowing. Realign means slow DOWN, not
                                     # stop.
BANK_ACC_PULL = 0.35         # base;
BANK_ACC_PULL_HARD = 2.0     # v18: adaptive -- when estimate and accel
                             # disagree by >0.6 rad, trust the accel hard.
                             # v17 pinned at the -1.05 clip for 3s while the
                             # target asked +0.3; the gentle pull could not
                             # unwind a railed estimate.
                             # base note: v15 complementary bank filter: 1/s pull of the
                             # integrated-command bank toward the accel
                             # measurement. Accel-derived roll reads ~ZERO in
                             # a coordinated turn (apparent gravity tilts with
                             # the vehicle) -- v14's attitude loop chased that
                             # phantom zero, overbanked, and swung. Integration
                             # tracks the maneuver; the slow pull kills drift.
YAW_CLOSE_RANGE_FLOOR = 0.35 # v12: yaw gain scales down at close range --
                             # yaw was slamming rail-to-rail at zero speed
                             # 4.8m off-axis (camera swings, detection flips
                             # sides, yaw flips: a hunting limit cycle)
VRNG_INNOVATION_GATE_MS = 2.5   # measured-vrng jumps beyond this blend at 1/4 gain

# ============ v17: ADVISOR TRICKS (from a VQ2 finisher) ============
# 1. EDGE-AWARE CENTRE RECONSTRUCTION: "the classical detector fails precisely
#    when the gate is most visible -- close range, frame overflow, the bottom
#    edge cut off by the 20 deg up-tilt." When the bbox clips a frame edge,
#    the centroid is biased away from the clipped side; reconstruct the centre
#    from the UNCLIPPED edges plus the known square geometry instead.
EDGE_CLIP_MARGIN_PX = 4
# 2. COMMAND-MODEL ACCELERATION: "the quadrotor is its own accelerometer."
#    a_up from commanded thrust + fused attitude, self-calibrated by the trim
#    integrator (their hover-trim trick). Replaces the biased accel a_up.
USE_MODEL_ACCEL = True
MODEL_DRAG_Z = 0.30          # 1/s vertical drag on climb rate

VERT_AIM_OFFSET_M = 0.28     # v20: 0.20 clipped gate-1 top on 2 of 3 runs;
                             # split the difference. (v17: reduced from 0.35 -- the edge-aware
                             # reconstruction removes ~0.36m of close-range
                             # bias at the source; keeping the full deep
                             # offset on top would over-correct into the
                             # floor. The remaining 0.20 covers blind-gap
                             # drift. v12 note: asymmetric --
VERT_AIM_OFFSET_LOW_M = 0.10 # when the drone is BELOW the gate (vert > 0.3) the
                             # risk is undershoot, not overshoot: v11_trial1
                             # crossed UNDER gate 2 at +0.20. Aim near centre
                             # when climbing to a gate.
_OLD_VERT_AIM_DOC = """aim this far BELOW gate centre. User-called and"""
                             # data-confirmed: crossings sat -0.18 ABOVE centre
                             # even with 0.15, and the path descends through
                             # the gates. Aperture half-height is 0.75; aiming
                             # 0.35 low still leaves 0.40 of floor clearance.

# ============ COMMIT-THROUGH (v8) ============
# v7_trial1 showed crossings are CENTRED while tracking (vert median +0.09)
# but the lock dies ~1m before the gate (the gate outgrows the frame), the
# controller falls into settle, and in those blind seconds it drifts up ~1.5
# m/s while coasting forward -- over the top rail. Racing answer: when the
# lock is lost INSIDE commit range, level the wings, hold thrust at exact
# hover+trim, keep a touch of forward pitch, and punch straight through.
COMMIT_TRIGGER_M = 3.0   # v21: widened so the jump-veto at 3.5m lands in commit       # lock lost inside this range => commit
COMMIT_HOLD_S_MIN = 0.35
COMMIT_HOLD_S_MAX = 1.0
COMMIT_PITCH_RAD = -0.07     # stronger crossing authority; offline 20/20 preserved
OFF_AXIS_FORWARD_PITCH_RAD = -0.035  # minimum nose-down angle while reacquiring a turn gate
COMMIT_SINK_THRUST = 0.014   # v13: deepened. v12 crossed gate 1 centred (-0.09)
                             # and STILL brushed the top in the blind commit
                             # gap -- this biases the blind half-second downward.
                             # cyan path drops through the gate and v8's level
                             # commit arrived high (-0.18) despite centred
                             # tracking
USE_COURSE_PRIOR = True      # v26: known track geometry (course_prior.py) --
                             # pre-turn and pre-climb AT the gate advance,
                             # before the next gate is even visible, and entry
                             # speed from the REAL upcoming turn angle.
PP_BANK_PER_RAD = 0.55       # post-pass bank per rad of known turn
PP_YAW_PER_RAD = 0.50        # post-pass yaw rate per rad of known turn
PP_CLIMB_GAIN = 0.022        # thrust per metre of known climb to next gate
PP_CLIMB_CLIP = 0.055
PP_TURN_S_MAX = 1.20         # extended handoff camera time
POST_PASS_STRAIGHT_S = 0.22  # base duration (straight legs); after a confirmed gate advance: hold straight
                             # and level-ish this long before any turn -- the
                             # drone was banking toward the next gate while
                             # still in the current gate's plane

# ============ LINE PURSUIT v2 (v8) ============
# v7's lookahead took the TOPMOST cyan band anywhere in frame. A far gate's
# cyan glow high in the image hijacked it: the elevation term sat PINNED at
# its +0.045 climb clip on ~every pursuit tick of v7_trial1 (p10=+0.041).
# Now the lookahead is the topmost point OF THE LARGEST CONNECTED cyan
# component -- the racing line itself -- and climb authority is asymmetric.
HARD_LOCK_RANGE_M = 4.0      # v22: inside this, a lost/degraded lock NEVER
                             # re-acquires a different aperture -- it drops
                             # and commit threads the gate we were aligned on.
DOORSTEP_JUMP_VETO_M = 3.0   # v21: at close range, a primary whose distance
                             # jumps by more than this in one tick is a lock
                             # switch to a DIFFERENT object, not motion. The
                             # qual run: through-aligned at 1.71m from gate 2,
                             # lock jumped 2.07 -> 11.22m, steering followed
                             # it away. Drop the lock instead -> commit fires
                             # -> thread the gate we were already lined up on.
DOORSTEP_JUMP_RANGE_M = 3.5
BACKOFF_S = 0.9              # v25: on a MISALIGNED close-range loss, back
                             # off (gentle nose-up, level, hover) to reopen
                             # range to ~5m and re-approach with full lateral
                             # authority -- instead of churning approach/
                             # settle/re-acquire in place at 2m, which is the
                             # swing in front of gate 2.
BACKOFF_PITCH_RAD = 0.11
STALL_COMMIT_RNG_M = 2.6     # v28: ALIGNED STALL -> PUNCH THROUGH. If we are
STALL_COMMIT_LAT_M = 0.7     # centred, close, and nearly stopped for this
STALL_COMMIT_VRNG = 0.7      # long, stop deliberating: force a commit through
STALL_COMMIT_S = 0.5         # the aperture. A paused drone at an open gate
                             # has nothing left to compute.
COMMIT_ALIGN_LAT_M = 0.8     # v24: commit only fires if we were roughly
                             # ALIGNED when the lock died. A blind straight-
                             # line commit from a misaligned drop misses the
                             # aperture, no gate advance fires, and pursuit
                             # then walks away down the course line -- the
                             # "went left past 5 gates" excursion.
PURSUIT_LOCKOUT_S = 2.5      # v24: was 1.2 -- must outlast a failed commit so
                             # the fallback is SEARCH (yaw back toward the
                             # gate's last bearing), never the line walk.
PURSUIT_LOCKOUT_OLD_S = 1.2  # v20: after losing a lock at close range, do NOT
                             # enter line pursuit for this long -- at a gate
                             # face the line ASCENDS through the aperture and
                             # pursuit climbs it over the gate ("flew up and
                             # over it"). Commit handles the pass-through;
                             # pursuit is a between-gates mode.
LINE_MIN_COMPONENT_PX = 60   # was 120 -- too strict, pursuit only ran 26
                             # ticks in v8_trial1 while settle got 299
LINE_ELEV_CLIMB_CLIP = 0.020 # tight cap on CLIMB from the line...
                             # (descend keeps the full LINE_ELEV_CLIP=0.045)
LINE_HARD_TURN_RAD = 0.85    # |lat_ang| beyond this: brake and rotate
LINE_BRAKE_PITCH_RAD = 0.16  # nose-up used during a hard line turn
YAW_COORD_GAIN = 0.40        # coordinated flight: yaw rate follows bank, so a
                             # banked turn rotates the nose through it (the
                             # "pitch and rotate" motion) instead of strafing

# ============ CYAN-LINE GATE ASSOCIATION (perception + estimation) ============
# The racing line is rendered THREADING THROUGH the aperture of every gate on
# the course path (confirmed by screenshot on the VQ2 track). That makes
# "which of these orange rectangles is my gate" answerable from vision alone:
# the next gate is the NEAREST orange gate the cyan path passes through.
# For each detection we count cyan pixels in a ring AROUND the gate bbox (the
# line entering/leaving), not inside the aperture -- gate interiors can glow
# cyan on their own, the approach line outside the frame is the discriminator.
LINE_ASSOC_MIN_PX = 20       # ring pixels needed to call a gate "on the line"
LINE_ASSOC_BONUS = 2.5       # score bonus (score is minimized) for on-line gates
LINE_GATE_Z_WEIGHT = 0.28    # among ON-LINE gates: strongly prefer NEAR ones
LINE_GATE_BORESIGHT_W = 1.5  # ...and de-emphasize boresight (was 4.0), because
                             # the pursuit-curve fix means the next gate is
                             # often legitimately off-centre

# ============ INERTIA / PREDICTIVE LATERAL (control.py) ============
# Steer to null the PREDICTED lateral miss at the gate plane, not the
# instantaneous offset. time_to_gate = rng / closing_speed, so the drone
# starts correcting for momentum it already carries instead of discovering
# the miss at the doorstep.
PRED_MIN_CLOSING_MS = 0.8    # floor on closing speed used for time-to-gate
PRED_MAX_LOOKAHEAD_S = 2.5   # cap time-to-gate (far gates => huge extrapolation)


# ============ SPEED-GATED ROLL CEILING (control.py) ============
# Roll authority shrinks linearly with measured closing speed: full limit
# at/below LO, ROLL_SPEEDGATE_MIN_FRAC of it at/above HI. |cmd_roll| is
# clamped to the ceiling every tick (invariant checkable in logs).
ROLL_SPEEDGATE_LO_MS = 2.0
ROLL_SPEEDGATE_HI_MS = 3.5
ROLL_SPEEDGATE_MIN_FRAC = 0.85   # RELAXED. This throttled roll authority at
                                 # exactly the moments a corner needed it. With
                                 # an angle loop, bank is bounded by
                                 # MAX_BANK_RAD, so this gate is near-redundant.

# --- Secondary (next gate) plausibility (estimation.py) ---
SEC_MIN_AHEAD_RATIO = 0.6
SEC_MAX_AHEAD_RATIO = 2.2
SEC_MAX_AHEAD_ABS_M = 6.0
SEC_MAX_BEARING = 0.85
SEC_STICKY_RADIUS_PX = 170

PRIMARY_TRACKING_BIAS = 2.5
PRIMARY_LOCK_DURATION = 0.9

# Gate association hardening (estimation.py)
COMMIT_RANGE_M = 6.0
TRACKJUMP_RATIO = 1.60

# Bearing-consistency check (estimation.py): rejects a lock-switch or
# fresh acquisition whose bearing is wildly inconsistent with the last
# confirmed gate lock -- catches "grabbed the wrong gate" that the
# distance-ratio check alone let through silently.
BEARING_JUMP_MAX = 0.35

# After an accepted simulator gate advance, ignore the just-crossed aperture
# and acquire the nearest visible candidate beyond this minimum range.
HANDOFF_MIN_NEXT_RANGE_M = 2.0   # LOWERED from 4.0: gate 3 sits closer than
                                 # 4m behind gate 2, so the handoff REJECTED
                                 # the real next gate outright and grabbed a
                                 # farther one -- the "confused by two gates"
                                 # failure is partly this hard floor.
GATE_HANDOFF_LOCK_DURATION = 3.0

# Post-pass search
SEARCH_YAW_RATE = 0.18
SEARCH_ROLL = 0.06
SEARCH_MAX_S = 2.5

# The arc-following fallback can suppress the gate lateral error while the
# next gate is still materially off-axis. Keep it disabled for competition
# runs; direct gate tracking must retain authority during reacquisition.
USE_ARC_REALIGN = False

# Limit the commanded descent correction after the first gate.  A lower next
# gate should be followed, but the old proportional term could pin thrust at
# the minimum and build several m/s of downward velocity during reacquisition.
POST_PASS_VISIBLE_DESCENT_CORR_MIN = -0.025

# Simulator body-roll convention: positive commanded bank moves the visible
# gate farther right in the current NED/body-rate interface.  Invert the
# lateral attitude demand so the measured bearing closes toward zero.
ATT_LATERAL_SIGN = 1.0
ATT_YAW_SIGN = 1.0
HANDOFF_ROLL_RATE_LIMIT = 0.28
HANDOFF_ALT_HOLD_MIN = MIN_FORWARD_THRUST

# Confirmed sim fact: gyro reported NEGATED on all axes vs MAVLink
# convention. Diagnostic display only -- IMU proven unusable for attitude
# estimation.
GYRO_SIGN = -1.0

# Launch sequence
COUNTDOWN_THRUST = 0.0
LAUNCH_BOOST_THRUST = 0.295
LAUNCH_BOOST_S = 0.55
LAUNCH_TOTAL_S = 1.5
LAUNCH_STABILIZE_THRUST = HOVER_THRUST - 0.002
# v11: was HOVER+0.015, which SUSTAINED the boost climb -- control took over
# with the drone still rising 1.4 m/s and it coasted over gate 1 every run.
# Slightly below hover arrests the climb before the first gate.
