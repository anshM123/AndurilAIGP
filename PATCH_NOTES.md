# VADR-TS-003 Conformance Patch — Team Yellowjacket

Applied against your 2026-07-31 snapshot. Every change is either **a
conformance fix** (the code disagreed with the spec) or **a physics fix**
(the code disagreed with mechanics). **No gains were re-tuned.** That is
deliberate — your current gains were tuned against a broken range scale, so
re-tuning before you have clean logs would just be fitting noise twice.

---

## 1. Camera intrinsics — `config.py`, `perception.py`

| | before | after | source |
|---|---|---|---|
| `CAMERA_FX`, `CAMERA_FY` | 800.0 | 320.0 | spec §3.8 |
| `CAMERA_CX` | 320.0 | 320.0 | unchanged |
| `CAMERA_CY` | 240.0 | 180.0 | spec §3.8 |
| `GATE_SIZE_M` | 2.0 | 2.7 (`GATE_OUTER_M`) | spec §3.7 |

`cy = 240` implies a 480px-tall image; the stream is 640×360.

Range is computed `z = fx · S / px_size`. You had `800 × 2.0 = 1600`; the
true value is `320 × 2.7 = 864`. **Every distance was ~1.85× too large.**
Cross-check against your own log: gate 0 read `z = 10.01 m` off the pad,
which is really ~5.4 m.

Things that were silently broken by this and are now fixed for free:

- The brake-point parabola planned against ranges that did not exist, so you
  arrived hot at every gate. `A_BRAKE_PLAN` calibration was chasing a ghost.
- `estimation._base_score` rejects `z > 40.0`. At 1.85× that was a real
  21.6 m — you were blind to gates plainly in view.
- `vrng` is differentiated range, so it inherited both the 1.85× and the
  noise. Your logs show `vrng = +9.19` then `−8.17` on a 2.5 m/s drone. That
  fed the speed controller *and* the roll speed-gate, which is why `roll_lim`
  flip-flopped 0.28 ↔ 0.13 tick to tick.

### The 20° tilt

New `GateDetector._camera_to_body_aligned()`. The camera boresight sits 20°
above body-forward, so a gate at your **own altitude** lands ~`fy·tan20° =
116 px` below image centre. Un-modelled, that is a phantom altitude command
whose magnitude scales with range.

Your old `cy = 240` was accidentally absorbing 60 px of that 116 — which is
why vertical control half-worked and was maddening to tune. The remaining
~56 px was the bias you kept chasing.

Distance is rotation-invariant, so **the tilt fix changes `lat` and `vert`
only.** Range is affected purely by the scale fix.

Verified: a gate at `v = 296 px` now reports `vert ≈ 0.01 m` (co-altitude,
correct). A gate at dead centre `v = 180` reports `vert = +2.96 m` at 8.6 m
range — also correct, because the camera is looking up.

> **Spec erratum:** §3.8 says `VFoV = 90°`. That is wrong. `fy = 320` over
> 360 px gives 58.7° vertical. The 90° figure is the *horizontal* FoV
> (`2·atan(320/320)`). The focal lengths are self-consistent; the FoV label
> is not. Trust `fx`/`fy`.

---

## 2. Lateral acceleration model — `state.py`

```diff
- a_lat = config.STATE_ROLL_TO_ACCEL * cmd_roll
+ a_lat = config.GRAVITY * tan(self.s.bank)
```

`cmd_roll` is a roll **rate**. Lateral acceleration comes from bank
**angle**. The old proxy produced acceleration only *while rolling* and
**none at all in a sustained bank** — so `vlat` could not see the drone
drifting out of a turn. You already dead-reckon `bank` two lines above; it
just was not being used.

Your log tail is the proof: `bank = −0.40` held for seconds while `vlat`
crept to only `−1.06 m/s`. True value is `9.81·tan(0.40) = 4.1 m/s²`.

Measured effect (2.0 s at `cmd_roll = 0.28`):

| | bank | vlat | lat |
|---|---|---|---|
| before | +0.498 rad | +1.67 m/s | +2.10 m |
| after | +0.498 rad | **+3.32 m/s** | +2.50 m |

**This is the change most likely to alter handling.** `STATE_KD_LAT · vlat`
is a damping term, so doubling `vlat` roughly doubles roll damping. Expect
the drone to feel *less* twitchy and to level out of turns earlier. If it
now feels sluggish, that is `STATE_KD_LAT`, not this fix.

---

## 3. Smaller fixes

- **`control.py`** — setpoint bias used `GATE_SIZE_M · 0.5` (half the 2.7 m
  *outer frame*). Now `GATE_INNER_M · 0.5`. The bias should be a fraction of
  the aperture you must actually fit through, not the outer boundary.
- **`drone_interface.py`** — `_vision_chunks` never evicted partial frames
  from dropped UDP chunks. Over an 8-minute run those dicts grew without
  bound. Now age-evicted after 1 s once more than 8 frames are in flight.

## 4. Deliberately NOT changed

- **`MAX_THRUST = 0.315`.** Loud comment added. Thrust is normalised 0–1 and
  your hover is 0.265, so ~3.8:1 thrust-to-weight is *available* and you have
  capped yourself at **1.19:1**. Every "altitude physically cannot be held
  past bank X" note in your config is a consequence of this cap, not of the
  vehicle. At 1.0 you could hold ~75° of bank. I left it alone because
  changing flight authority and estimator physics in the same run means you
  learn nothing from either. Raise it in **Training** mode, one step at a
  time.
- **All gains.** See above.

## 5. Feature flags

`config.py` now has two flags, both default `True`:

```python
USE_TILT_CORRECTION    = True   # the 20deg rotation
USE_BANK_LATERAL_ACCEL = True   # g*tan(bank)
```

Flip either to `False` to bisect a behaviour change without editing anything
else. The intrinsics fix is **not** flagged — the old numbers were simply
wrong and there is no case for flying them.

---

## 6. Still open (not addressed here)

1. **Attitude from `HIGHRES_IMU`.** You wrote the IMU off as unusable, but
   you also found `GYRO_SIGN = −1` — a sign error is a mapping bug, not a
   broken sensor. §9.3 blocks `ATTITUDE` in Phase 2, so integrating the gyro
   with an accel gravity correction is *the* sanctioned route to real
   attitude, and it beats dead-reckoning bank from your own commands. Highest
   leverage remaining item.
2. **Control runs at ~30 Hz, not 100.** `_main_loop` only computes when a new
   frame arrives, and the camera is 30 Hz. Decouple: inner loop at 100 Hz on
   dead-reckoned state, correct on each frame.
3. **`solvePnP`.** `minAreaRect` + apparent size underestimates range on
   oblique gates and gives you no gate *orientation* — which is exactly what
   `path_planner.py` wants for entry-angle shaping. Four aperture corners
   against a known 1.5 m square gives full 6-DoF. Your `rvec` /
   `rotation_matrix` fields are already stubbed for it.
4. **`vvert` has no input channel** — pure decay, reads `+0.00` on every log
   line, so `STATE_KD_VERT` is dead code.
5. **Gate colour.** See `check_frame.py`.
6. **Compliance.** You are clean on §9.3 — nothing touches `ATTITUDE`,
   `LOCAL_POSITION_NED`, `ODOMETRY`, or `GATE_INFO`. But your gate sequencing
   decodes `active_gate_index` from `ENCAPSULATED_DATA`, a channel the spec
   does not document. Read-only and not on the blocked list, so I do not
   think it is a violation — but given §9.2's code-audit language, confirm it
   with the Race Director and build a vision-only gate-advance fallback
   regardless. If they ever close that channel mid-competition, your
   sequencing dies with it.

---
---

# PATCH v2 — after `patched_trial1`

Driven by your recorded `imu.csv` / `commands.csv` and your two observations
(gates are orange; there is a cyan line that is the intended path).

## 7. Why v1 hit the top of the gate — my error

v1 rotated the camera ray by a hard-coded **20°**. That is the mount angle
relative to the **body**. But `vert` is only meaningful in a **level** frame,
and a racing quad is never level.

From your `imu.csv`, reconstructed body pitch: **−8° to −22°, median −14°.**
So the boresight actually sat ~6° above horizontal, not 20°. v1
over-rotated by the entire body pitch:

| body pitch | co-altitude gate lands at | v1 reported `vert` | v2 reports |
|---|---|---|---|
| 0° | v = 296 px | +0.00 m | +0.00 m |
| −8° | v = 248 px | **+1.14 m** | −0.00 m |
| −14° (your median) | v = 214 px | **+1.95 m** | −0.00 m |
| −22° | v = 169 px | **+3.00 m** | −0.00 m |

A ~2 m phantom climb demand, every frame, on a gate with a 1.5 m aperture.
It climbed exactly as instructed. My fix was half the transform.

`perception._camera_to_level()` now applies **both** rotations:
`p_level = Rx(pitch) · Rz(roll) · Rx(20°) · p_cam`.

## 8. The IMU — you were half right, and I was wrong to imply otherwise

Tested both channels against your recording:

- **Gyro: unusable. Your original finding stands.** Integrated against the
  accel reference it drifts **15.8° mean pitch error** at the best-fit
  sign/scale and 26° at unity. Every combination of sign ∈ {+1,−1} and scale
  ∈ {1.0, 0.5, 0.42} diverges. Do not use it for attitude.
- **Accelerometer: clean. 1898/2111 samples (89.9%) within 15% of 1g.** The
  "no clean gravity vector" reading was almost certainly taken across
  collision spikes — |a| peaks at **271 m/s²** in this log — without
  magnitude gating.

New `attitude.py`: magnitude-gate the accel, take the gravity direction,
EMA it. No gyro. This is fully §9.3-compliant — `HIGHRES_IMU` is an allowed
message and this is just arithmetic on it.

It now feeds three places: camera de-rotation, the bank estimate (replacing
dead reckoning, which had no external reference at all), and the thrust
compensation.

**Caveat:** accel-only attitude is wrong during sustained *linear*
acceleration, because specific force tilts the apparent gravity vector. The
p5 of the filtered replay reaches −57°, which is that artefact. Good enough
to de-rotate a 30 Hz vision frame; **not** good enough to close an inner
rate loop on. `valid` means "an estimate exists", not "this sample was
trusted" — watch `rejected_frac`.

## 9. The cyan line — it was never connected

`control.compute()` took `line_reading` and `line_profile` as parameters and
**never read either one**. The whole `LineProfile` multi-row sampler, the
`confident` cross-row check, the far-row lookahead reasoning — all of it was
dead code reachable only from `main.py`'s call site.

That matters more than it sounds, because of this from `commands.csv`:

| source | ticks | share |
|---|---|---|
| `settle` | 1128 | **50.1%** |
| `gate_track` | 983 | 43.6% |
| `launch` | 142 | 6.3% |

**Half the run had no gate lock.** In `settle` the old code zeroed pitch and
bled off all forward speed. The line is visible in exactly those moments.

Two new paths:

- **`line_follow`** replaces blind `settle` when no gate is locked. Steers on
  the line and *keeps flying* — holds `CRUISE_SPEED_MS` instead of coasting
  to a stop.
- **Blended term** while a gate *is* locked, weighted `rng /
  LINE_BLEND_RANGE_M` so line authority fades as the gate closes. The gate is
  the hard constraint; the line is the suggestion for how to reach it.

Steering is weighted 0.65 toward the **far** row — the anticipatory signal,
which is what the sampler was written for.

You said the line is available in submission as well as training. It is
rendered in the camera image, so it is pixels, not telemetry — nothing in
§9.3 touches it.

## 10. Inertia

`USE_PREDICTIVE_LATERAL`. The controller now nulls the lateral miss
**predicted at the gate plane** rather than the offset measured now:

```
time_to_gate  = rng / max(closing_speed, PRED_MIN_CLOSING_MS)
predicted_lat = lat + vlat * time_to_gate
```

You carry real sideways momentum through a turn. Correcting only the present
error means discovering the miss at the doorstep with no range left to fix
it — which is the shape of a lot of your gate-2 misses.

This is a lead term, so **it is only as good as `vlat`** — which is precisely
why it ships together with the `g·tan(bank)` fix and the measured-roll
source. Do not enable it on a stack still using the roll-rate proxy.

`PRED_MAX_LOOKAHEAD_S = 2.5` caps the extrapolation; a distant gate with a
slow closing speed would otherwise predict absurd misses.

## 11. New log fields

```
ATT[ok roll=+2.1 pitch=-13.8] line=+0.24 ttg=1.85 pred_lat=-0.31
```

- `ATT` — measured attitude. **`pitch` should sit near −14°, not 0.** If it
  reads ~0 the whole flight, the accel gate is rejecting everything.
- `line` — blended guide-line offset, or `none`.
- `ttg` / `pred_lat` — time-to-gate and predicted miss. If `pred_lat` is
  wildly larger than `state_lat`, `vlat` is still wrong.

Watch for `src=line_follow` appearing. If you never see it, the cyan
thresholds (H 85–110) aren't matching and `check_frame.py` will show it.

## 12. Flags added

```python
USE_ATTITUDE_DEROTATION = True   # measured pitch/roll de-rotation
USE_MEASURED_BANK       = True   # measured roll instead of dead-reckoned
USE_LINE_FOLLOWING      = True   # cyan line steering
USE_PREDICTIVE_LATERAL  = True   # inertia lead term
```

Four changes at once is more than I'd normally ship in one run. If it goes
badly, turn off `USE_PREDICTIVE_LATERAL` first — it is the only one that adds
authority rather than correcting a wrong number.

---
---

# PATCH v3 — after `v2_trial1`

## 13. I had the cause wrong. Twice.

v1 and v2 both treated "clips the top of gate 0" as a **perception** problem —
the drone thinks the gate is higher than it is. The de-rotation work was
real and necessary, but it was not the cause, and v2 clipped the top anyway.

The cause is the **vertical control loop**, and it has been there since
before any of my patches:

```python
# state.py, original
self.s.vvert *= (1.0 - config.STATE_VEL_DECAY * dt)
```

`vvert` had **no input channel**. It was only ever decayed toward zero. So it
read `+0.00` on every line of every log you have ever recorded, which means:

```python
vert_pitch = STATE_KP_VERT * vert_err - STATE_KD_VERT * s.vvert
#                                       ^^^^^^^^^^^^^^^^^^^^^^ always zero
```

**The altitude loop has been pure proportional, with sensor lag, for the
entire project.** That overshoots by construction. No value of `KP_VERT`
fixes it; a P controller with lag and no damping oscillates, and the first
overshoot goes through the top rail.

The thrust channel was worse — no velocity feedback at all:

```python
thrust = HOVER_THRUST + STATE_THRUST_VERT_GAIN * s.vert + bank_comp
```

Plus an unconditional climb floor that forced thrust *up* whenever
`vert > 0.4`, **even while the drone was already rising through the gate.**

## 14. Evidence from `v2_trial1`

Reconstructing world-frame vertical acceleration from your IMU
(`R_world←body · a_body + g`):

| t (s) | measured `a_up` | body pitch |
|---|---|---|
| 0 | −0.01 | −7.7° |
| 2 | **+2.01** | −9.2° |
| 4 | **+1.16** | −9.2° |
| 6 | **+1.39** | −4.5° |

Sustained 1.2–2.0 m/s² **climb** from t=2 s, reaching **+7.2 m/s** climb rate
by t=6 s — before the first collision. Independently confirmed by integrating
the trajectory. Commanded thrust during `gate_track` averaged **0.2929**
against a nominal hover of 0.2650.

A least-squares fit of measured `a_up` against commanded thrust puts **true
hover at ~0.2804** (R² = 0.51, 249 clean samples) and **T/W ≈ 2.86** at full
thrust — more headroom than `MAX_THRUST = 0.315` allows, but less than the
3.8 I estimated earlier from hover alone.

## 15. What v3 changes

**`vvert` is now a real measured quantity.** `attitude.py` computes world-frame
vertical acceleration from the same gravity-referenced attitude it already
had. `state.py` integrates it (sign: `vert` is "gate above us", so climbing
*decreases* `vert`, hence `vvert += -a_up·dt`), and corrects the drift against
detection-derived vertical rate, exactly as `vrng` is already handled.

`STATE_KD_VERT` therefore does something for the first time.

**Thrust gets rate damping.** `-STATE_KD_THRUST_VVERT · vvert`. Climbing makes
`vvert` negative, so this subtracts thrust.

**Thrust gets an integral trim.** Rather than hard-code hover at 0.2804 off an
R²=0.51 fit, an integrator finds it, clamped to ±0.030 with anti-windup. This
also self-corrects if hover drifts between sim builds.

> **Free calibration:** the `trim=` field in the log converges to your hover
> error. `HOVER_THRUST + trim` is your true hover thrust. Read it off after a
> clean flight and you can hard-code it.

**Predictive vertical.** Same inertia treatment as lateral: drive `vert +
vvert·time_to_gate` to zero rather than the instantaneous offset.

**The climb floor is now conditional** — it does not fire while `vvert < −0.3`
(already climbing). Previously it fought the damping term.

### Closed-loop check

Drone starting 2.0 m below the centreline, closing at 2.5 m/s, plant hover
0.2804 while config still says 0.2650 (so the trim must find 0.015 of bias).
Aperture is 1.5 m, so |vert| > 0.75 m at the gate plane hits a rail:

| | vert at gate plane | peak climb | max overshoot above centreline | result |
|---|---|---|---|---|
| v2 (pure P) | **+2.20 m** | +1.52 m/s | −1.64 m | **clips** |
| v3 | **+0.18 m** | +1.08 m/s | −0.65 m | **through the aperture** |

v2's numbers are a full oscillation — 1.64 m through the top, then 2.20 m
below by the gate plane. That is the failure you have been watching.

## 16. `state.csv` — new, and overdue

`record_timing()` was never called from `main.py`, so `timing.csv` came out
header-only on both runs. The only way to find out what your estimator
believed was to reconstruct it from `imu.csv`.

There is now a `state.csv` with the controller's full internal state every
tick: `state_vert`, `state_vvert`, `a_up`, `vert_damp`, `thrust_trim`,
`predicted_lat`, `ttg`, `line_offset`, `est_bank`, and the rest.

**Send that file next time and this gets much faster.**

## 17. New log fields

```
VERT[vvert=-0.42 a_up=+1.15 damp=+0.008 trim=+0.012]
```

- **`vvert` must not be `+0.00`.** If it is, the accel path is not reaching
  the estimator and nothing in v3 is active.
- **`a_up`** should be near 0 in level cruise, positive while climbing.
- **`trim`** should settle within a few seconds and then sit roughly constant.
  If it pins at ±0.030 (the clamp), your real hover is outside the trim range
  and `HOVER_THRUST` needs moving toward `0.280`.

## 18. Flags

```python
USE_VERTICAL_INERTIA = True    # real vvert, damping, predictive vertical
```

If v3 misbehaves vertically, set this `False` first — that reverts the whole
vertical change set while leaving the de-rotation and lateral work in place.

---
---

# PATCH v4 — after `v3_trial1`

`state.csv` settled the question I could not answer before, and the answer was
"control, not perception" — plus a sign error I introduced in v3.

## 19. My v3 damping term was backwards. It was positive feedback.

```python
vert_damp = -config.STATE_KD_THRUST_VVERT * s.vvert   # v3: WRONG
vert_damp =  config.STATE_KD_THRUST_VVERT * s.vvert   # v4
```

`vert` means "gate above us", so `vvert = -climb_rate`. Damping wants
`-k·climb_rate`, which is `+k·vvert`. I wrote the negation.

Measured over `v3_trial1`: while climbing, the term **added +0.044 thrust on
average**. I built a damper that accelerated the climb.

## 20. Perception was right the whole time

At 2.53 m from gate 1: `vert = +0.13` — the gate was **dead centre**. But
`vvert = -2.19` (climbing 2.19 m/s) with 0.56 s to the gate plane, so the
drone rose **1.24 m** into a **0.75 m** half-aperture.

The de-rotation work in v1/v2 was necessary and is correct. It was never the
cause of the clipping.

## 21. Hover thrust, measured twice

| run | fitted hover |
|---|---|
| v2_trial1 | 0.2804 |
| v3_trial1 | 0.2827 |

Config said **0.2650** — 0.018 low, which is more than the integral trim's
±0.030 clamp could absorb once windup was included. It **pinned at the clamp
for 29% of v3_trial1**.

`HOVER_THRUST = 0.2827` now. The trim is conditional (integrates only within
±1.0 m of the setpoint, leaks outside it), so a genuine climb toward a high
gate no longer winds it up.

Fitted thrust response `a_up = 55.8·T − 15.78` gives **T/W ≈ 2.86** at full
scale. `MAX_THRUST` raised 0.315 → **0.400** (still only 1.41:1), which lifts
the bank ceiling from `acos(0.2827/0.315) = 0.46 rad` to 0.78. `MAX_BANK_RAD`
0.50 → **0.65**. Hard corners were previously unflyable for want of thrust,
not for want of gains.

## 22. The big one: rate commands, angle reasoning

`control.py` computed `target_roll = KP·lat_err − KD·vlat` and sent it as a
body **rate**. A constant target therefore integrates into an ever-growing
bank — the plant becomes an integrator, the loop picks up 90° of phase lag,
and it overshoots by construction. Exactly your gate 2/3 description.

Evidence from `v3_trial1`: roll command **pinned at its ceiling 46.8%** of
tracking ticks, pitch **26.2%**.

v4 makes the outer loop an **acceleration** demand, converts it to an angle,
and closes the rate command on measured attitude:

```
a_lat_desired = ATT_KP_LAT·lat_err − ATT_KD_LAT·vlat
target_bank   = atan(a_lat_desired / g)          # inverse of the estimator model
roll_rate_cmd = K_ATT_ROLL·(target_bank − measured_roll)
```

Reusing the old gains as angle gains does not work — `STATE_KP_LAT = 0.22`
means 0.22 rad of bank per metre, which saturates on a 3 m error. The new
gains are ordinary PD in m/s².

**Braking got the same treatment.** `MAX_BRAKE_PITCH = 0.12` was a *rate* cap,
so a brake demand produced a brief nose-up twitch that slewed straight back to
level — no decelerating attitude ever formed. Now `MAX_BRAKE_PITCH_RAD = 0.38`
(~22°, giving `g·tan = 4.0 m/s²`), and `A_BRAKE_PLAN` goes 0.8 → **3.2**,
because the old figure was describing a brake that barely existed.

## 23. `settle` froze the attitude instead of levelling

Every no-gate path slewed the rate commands to zero. **Zero rate means hold
current attitude, not level.** Cross a gate at +0.30 rad of bank, lose the
lock, and the drone holds that bank indefinitely and flies a ballistic curve
off the course. That was 30% of `v3_trial1` and it is what loses gate 2 every
single time in the offline rig.

New `_level_rates()` drives toward a target attitude. Used by `settle`,
`gate_search` and `line_follow`.

## 24. Yaw was fighting the lateral loop

`yaw_err = x/dist` and `lat = -x` are **the same measurement**. A single
bearing cannot distinguish "I am off to the side" from "I am pointing the
wrong way". Yaw won: the drone flew a pursuit curve and crossed gate 1 at
**+1.23 rad (70°) of yaw**, which put the next gate *behind* it — and `search`
only yaws at 0.18 rad/s for 2.5 s, so it could never recover.

`STATE_KP_YAW` 0.55 → **0.30**. Yaw now lags and bank does the position work.
In the rig this alone moved lateral errors from −15/−23/−36 m to
+0.8/−2.1/+3.9 m.

## 25. `vlat` finally has a measurement

It free-integrated from an accel-derived bank with no anchor of any kind —
`|vlat| > 3 m/s` on **23.8%** of ticks, on a drone targeting 2.5 m/s. It now
gets a detection-derived correction, the same treatment `vrng` has always had.

Predictive lead is also capped in **metres** now, not just seconds:
`predicted_lat` differed from `state_lat` by more than 3 m on **37.6%** of
ticks. A lead term fed by a noisy velocity is a noise amplifier.

## 26. `sim_check.py` — new

Offline closed-loop rig. Flies the real controller against a physics model
calibrated from your telemetry (rate tracking, `g·tan` accelerations, fitted
thrust response, linear drag) over a five-gate course including a tight pair.

```
python sim_check.py
```

| | gates cleared | lateral errors (m) |
|---|---|---|
| v3 | 1/5 | +0.3, +1.5, −13.5, −20.5, −34.3 |
| v4 | **3/5** | +0.7, +0.7, −0.5, −2.1, +11.6 |

Vertical errors in v4: −0.24, +0.10, +0.06, −0.06, +0.42 m against a 0.75 m
half-aperture. **The vertical clip is fixed.**

### Honest limits of that number

The rig is my model of your course, not your course. The geometry I chose
(7 m lateral in 14 m, then 4 m in 6 m) is aggressive, and I tuned four gains
against it — so some of that 3/5 is fitted to a plant I invented. Treat it as
evidence the sign errors and structural bugs are gone, **not** as a predicted
finishing position.

The two remaining rig failures are both the tight pair at 4.7 and 8.4 m/s. The
drone still carries more speed into close corners than it can turn out of.

## 27. Fallback

Every attitude-dependent path falls back to the old rate behaviour when
`attitude.valid` is False (verified). If `USE_ATTITUDE_CONTROL = False` you
get the v3 controller with the sign fix and the hover calibration.

## 28. Order to disable things, if v4 flies worse

1. `USE_ATTITUDE_CONTROL = False` — reverts §22/23/24, the largest change
2. `USE_PREDICTIVE_LATERAL = False` — reverts the lead term
3. `USE_VERTICAL_INERTIA = False` — reverts the whole vertical channel

Do **not** revert `HOVER_THRUST`; that one is measured twice and is not a
tuning opinion.

---
---

# PATCH v5 — after `v4_trial1`

The v4 structural fixes verified in your data: damping now negative while
climbing, roll saturation 46.8% → 0%, `|vlat|>3` 23.8% → 0%. Three real
problems remained, one of them hiding behind a logging lie of mine.

## 29. First, a confession about the log

The `settle`/`search`/`line_only` branches never passed `a_up`, `meas_pitch`,
or `thrust_trim` into the debug dict, so `state.csv` showed the **defaults —
zeros** — for those columns on those rows. I spent the first pass on your v4
data chasing an "attitude estimator death" that never happened: replaying your
`imu.csv` through the estimator gives 100% valid output. The zeros were my
logging. Fixed — every branch now logs its true values.

## 30. Why it still clipped gate 0/1: `settle` had no vertical feedback at all

Only 87 of 646 ticks were gate-tracking. The rest — `settle` and `line_only` —
commanded `HOVER + bank_comp` **open loop**: no rate damping, no trim, nothing.
With hover mis-set by a few thousandths the drone climbs unboundedly.

And it did, provably: your accelerometer shows a sustained **+1.5 m/s²** net
upward for ten straight seconds of `settle` (median |a| = 11.3 m/s² against
gravity's 9.81), during which the estimator faithfully integrated
`vvert → −12 m/s`, `vert → −42 m`. The drone was 40 m above the course.
The estimator wasn't broken — **it was the only part of the system that knew.**

So "clips the top of gate 0/1" in v4 was a *third* distinct mechanism: the
drone entered the gate already rising fast from the preceding no-gate stretch.
(v1/v2's was perception, v3's was my damping sign, v4's was the open-loop hold.
Each fix was real; each exposed the next layer.)

v5: every no-gate branch gets `+KD·vvert` damping and the learned trim; the
trim also learns *during* the hold from the vertical rate; and `vvert` gets a
slow leak (`VVERT_LEAK = 0.12/s`) so an unanchored integral can't run away for
ten seconds again.

## 31. "Confused when it sees 2 gates" — found, and it was two bugs

1. `HANDOFF_MIN_NEXT_RANGE_M = 4.0` **hard-rejected your gate 3**, which sits
   closer than 4 m behind gate 2. The handoff literally wasn't allowed to pick
   the real next gate. Now 2.0.
2. The handoff promoted the **farthest** plausible aperture. With gates 3 *and*
   4 in frame after crossing gate 2, it promoted gate 4 and skipped one. But we
   were already *tracking* the next gate as the secondary before the advance —
   v5 hands off to the candidate nearest the secondary's last image position,
   with farthest-plausible only as a fallback. Regression-tested: given
   {just-crossed at 1 m, true next at 7.8 m, distractor at 20 m}, old code
   picked 20, new code picks 7.8.

## 32. The undershoot

`PRED_LAT_MAX_LEAD_M` 2.0 → **1.0** — the lead term was pulling the aim up to a
full gate-width inside the turn on noisy `vlat`. `ATT_KD_LAT` 1.70 → 2.10 and
`SETPOINT_BIAS_FRAC` 0.25 → 0.45, from a 96-combination grid search across the
rig. I also swept a scheduled yaw gain (aggressive when the gate is far
off-boresight) — **every aggressive value re-created the pursuit curve and
scored worse**, so it ships disabled with the sweep documented.

## 33. Rig results, honestly

`sim_check.py` now runs 4 noise seeds (`python sim_check.py`):

| | gates | note |
|---|---|---|
| v4 config | 5–8/20 | |
| v5 config | **11/20** | vertical error ≤ 0.3 m on **all 20 crossings** |

**The vertical problem is solved in the rig on every seed.** The remaining
misses are all lateral, all on the two hardest corners, and correlate with
noise-driven speed variance (bad seeds carry 4–6 m/s into the hard-left).
That's an estimation-robustness ceiling, not a knob I can honestly tune from
here — and 11/20 is a number from *my* model of your course, tuned partly
against itself. The real track will differ.

## 34. What to look at in the next `state.csv`

- `roll_source` distribution — tracking share should be way above 13%, since
  the handoff no longer throws away the next gate.
- `state_vvert` should stay within ±3 in no-gate stretches (leak + damping).
- `thrust_trim` should drift slowly toward a stable value — that value plus
  0.2827 is your true hover.
- After crossing a gate with two gates visible: `state_rng` of the new lock
  should be the *near* one.

## 35. If it's worse

`USE_ATTITUDE_CONTROL = False` first, as before. The estimator handoff change
has no flag, but `HANDOFF_MIN_NEXT_RANGE_M = 4.0` restores the old floor if
gate association degrades.

---
---

# PATCH v6 — after `v5_trial1` + the screenshot

## 36. Your cyan-line idea is now the gate selector

The screenshot settled it: the racing line **threads through the aperture** of
every on-course gate. That is a vision-only answer to "which orange rectangle
is my gate" — the one the estimator has always lacked.

Implementation:
- `perception.py` counts cyan pixels in a **ring around** each gate's bbox
  (expanded box minus the box itself). The ring, not the aperture, because
  gate interiors can glow cyan on their own — the *approach line outside the
  frame* is the discriminator. Count lands on `GatePose.line_hits`.
- `estimation.py`, all three selection paths:
  - scoring: on-line gates get a large bonus, a **strong near-preference**
    (`z·0.28` vs the old `z·0.12`) and **softened boresight** (1.5 vs 4.0) —
    after a turn the true next gate is legitimately off-centre, which is
    exactly when boresight-dominant scoring grabbed a far straight-ahead
    distractor instead. That is your "ignored gate 2, went to the farther
    gate", mechanically.
  - handoff after a gate advance: **nearest line-carrying candidate wins
    outright**, ahead of the secondary-history match.
  - secondary selection: same bonus.
- Falls back to the old scoring when no line is visible (verified).

Synthetic-image test: near off-centre gate with the line through it vs a far
dead-centre distractor — old scoring picks the distractor, new picks the near
line gate. `state.csv` now logs `primary_line_hits` / `sec_line_hits` so the
next run shows whether the association is firing on the real renderer.

## 37. v5's "flew over gate 1": my trim-from-vvert idea, deleted

`a_up` carries ~±0.2 m/s² of attitude-leak bias (gravity leaking through a few
degrees of attitude error). Fine for damping over a second; poisonous
free-integrated for ten. On v5_trial1 the unanchored integral built a fake
−1.5 m/s `vvert`, and the hold-branch trim I added in v5 dutifully learned
from it: **trim pinned −0.030, thrust driven to MINIMUM (0.240) for four
seconds**, then the estimator whipsawed and the run ended in a 0.24↔0.40
thrust fight with `vvert` swinging ±7.

v6: trim-from-vvert **deleted** (trim learns only while tracking, where `vert`
anchors it; holds use the learned value). `VVERT_LEAK` 0.12 → **0.45** (~2 s
horizon: damping stays useful, navigation pretensions die). `vvert`'s thrust
influence clamped to ±2.5 m/s everywhere.

The lesson I should have applied one version earlier: **every unanchored
integral in this stack has eventually run away** — dead-reckoned bank, then
vvert, then the trim fed by vvert. Short horizons or measured anchors, nothing
else survives contact.

## 38. What to check in the next run

- `primary_line_hits` should be comfortably >20 while tracking on-course
  gates, and ~0 if it ever locks something bogus — that column is now the
  single most diagnostic number in the file.
- `thrust_trim` should move only during `state_setpoint` rows and stay small.
- The gate-2 handoff: after crossing, `state_rng` of the new lock should be
  the near gate, not the far one.

Rig: 11/20 unchanged (the rig has no vision, so the association isn't
exercised there — the synthetic-image test above covers it).

---
---

# PATCH v7 — after `v6_trial1`

## 39. Line association: CONFIRMED WORKING on the real renderer

`primary_line_hits` median **319**, ≥20 on 80% of tracking ticks. Gate
selection is anchored to the course. That part is done.

## 40. Line flight rebuilt as 3D pure pursuit — your spec, implemented

You called all three defects exactly. The old line mode steered on the near
row's lateral offset and did nothing else:

- **no vertical reference** — it could never descend to the path;
- **no forward drive** — its speed term keyed off gate-relative `vrng`,
  meaningless with no gate, so it hovered and yawed ("really only rotating");
- **and it barely ever ran** — the camera is tilted 20° UP, so when you're ON
  the path the near line is below the field of view. v6_trial1: 319 ticks of
  blind `settle` vs 34 of line following.

v7 (`line_pursuit`): perception finds the **farthest visible point** of the
cyan line (top-down mask scan), converts it through the intrinsics + mount
tilt + measured attitude into a level-frame ray, and the controller flies AT
it — bank toward it, coordinated yaw, thrust follows its **elevation** (path
below ⇒ descend, above ⇒ climb), and a constant −0.09 rad cruise pitch so the
vehicle translates. Bank-while-pitching, exactly the "pitch up-and-right while
rotating" you described. Sign-tested on synthetic frames both directions.

`roll_source` will now show `line_pursuit`; `settle` should nearly vanish.

## 41. "Over/into gates": aim below centre

v6_trial1 crossed at `vert = −0.35` median, p10 −0.60 — brushing the top rail
even with correct control. Prime suspect for the residual bias is close-range
bbox clipping skewing the centroid, but with one day left the pragmatic fix
wins: `VERT_AIM_OFFSET_M = 0.15` aims below centre. Swept 0.0–0.22 in the rig:
0.15 keeps 11/20 lateral and vertical p90 at +0.06 m. Costs nothing in a
1.5 m aperture; converts the observed bias into comfortable clearance.

## 42. Watch in the next state.csv

- `line_pursuit` share vs `settle` (want: settle ≈ 0)
- `vert_corr` on `line_pursuit` rows = the elevation thrust term — should go
  negative when the path drops away below
- crossings: `state_vert` at `rng<2.5` should centre near +0.15, not −0.35

---
---

# PATCH v8 — after `v7_trial1`

## 43. The vertical mystery is solved, and it wasn't the controller

Crossings while tracking are now CENTRED: `vert` median **+0.09**, p10 −0.16.
The climb happens AFTER: the gate outgrows the camera frame ~1 m out, the
lock dies, v7 fell into `settle`, and in those blind seconds the drone
drifted up ~1.5 m/s while coasting forward — over the top rail. Every "flew
over gate N" since v5 has been this doorstep blind spot, not the tracking.

**Commit-through (v8):** lock lost inside 2.6 m ⇒ wings level, slight nose
down, thrust at exact hover+trim (no climb terms, no floors), straight
through for 0.35–1.0 s scaled by closing speed. `roll_source` shows `commit`.
This matters double because flying OVER a gate means `active_gate_index`
never advances — threading gate 1 is a precondition for anything after it
counting at all.

## 44. Line pursuit was being hijacked

`vert_corr` sat at its +0.045 **climb clip** on essentially every pursuit tick
(p10 = +0.041). The lookahead took the topmost cyan band anywhere in frame —
and a far gate's cyan glow high in the image owned it, commanding permanent
climb. Now the lookahead is the topmost point of the **largest connected cyan
component** (the racing line itself; distractor-tested), and climb authority
from the line is capped at 0.020 while descend keeps the full 0.045 — the
failure mode was flying over things, never under.

## 45. The hairpin (gate 3 behind gate 2)

Pursuit speed now follows curvature: full cruise pitch on a straight line,
fading to zero as `|lat_ang|` grows, hard nose-up BRAKE past 0.85 rad. A
hairpin is flown as brake-and-rotate instead of a flyby into the wall — which
is the "flew past gate 2 into the side of the map, went backwards" sequence.

## 46. Next log

- `commit` rows should appear right before each gate advance
- `vert_corr` on `line_pursuit` rows should live BETWEEN the clips, not on one
- after gate 2: `state_rng` of the new lock small (gate 3), pitch braking

---
---

# PATCH v9 — after `v8_trial1`

All three of your calls, implemented:

## 47. Aim lower + follow the line down
- `VERT_AIM_OFFSET_M` 0.15 → **0.35** (crossings sat −0.18 above centre even
  with 0.15; the path descends through the gates; 0.40 m of floor clearance
  remains).
- Pursuit descend authority was PINNED at its −0.045 clip on every v8 tick —
  the lookahead saw the line dropping and the cap refused. Descend clip →
  **0.080**, gain 0.22 → 0.30. Climb cap stays tight at 0.020.
- **Commit now flies a shallow descent** (−0.008 thrust), not level — carrying
  through level while the path drops is how v8 arrived high.
- Line component filter relaxed 120 → 60 px (pursuit ran only 26 ticks vs
  settle's 299; the detector was going blind too easily).

## 48. "Turns too soon after passing" → post-pass straight hold
On a confirmed gate advance: **0.22 s of straight, level-winged, slightly
descending flight before any turn is allowed** — even if the next gate is
already locked. `roll_source` shows `post_pass_straight`. Commit is cancelled
at the advance (it's a before-the-gate device; it was eating the first second
after passage).

## 49. "The pitch and rotating thing" → coordinated yaw
`YAW_COORD_GAIN = 0.40`: yaw rate now follows bank in both gate mode and
pursuit, so a banked turn rotates the nose through it — bank+pitch+rotate
together instead of strafing sideways.

## 50. Honesty note: my rig disagrees with two of these
The offline rig scores drop with the straight-hold and yaw coordination
(9/20 → 6/20). The rig's geometry is my invention and you are watching the
real track, so your observation wins — but if the real track now turns too
LATE, the dials are: `POST_PASS_STRAIGHT_S` (0.22 → 0.15 or 0.0) and
`YAW_COORD_GAIN` (0.40 → 0.0). One flight each tells you.

---
---

# PATCH v10 — after `v9_trial1`

## 51. The doorstep brake slam — one mechanism, both symptoms

v9_trial1: **39% of near-gate ticks commanded nose-up brake > 0.15 rad**
(p90 +0.28, max +0.34 ≈ 20°), because the noisy range derivative spiked
`vrng` to +7 m/s near gates and the speed loop read phantom overspeed at the
worst possible place. That is:
- the "slowed down rapidly in front of gate 2 and fell backwards" — max brake
  to a standstill at the plane;
- AND the residual "flew over gate 1" — a 20° nose-up excursion at speed
  balloons the vehicle upward.

## 52. Fixes
- **No-brake corridor:** inside 3.5 m the vehicle is committed — brake pitch
  capped at 0.08 rad, target speed floored at `COMMIT_MIN_PUSH_SPEED_MS`
  (1.2). Hard braking happens before the corridor, never at the plane.
  Verified: vrng spiked to 7.0 at rng 2.2 now yields +0.07 brake, not +0.34.
- `MAX_BRAKE_PITCH_RAD` 0.38 → 0.26 globally (2.6 m/s² is still triple the
  original plan's assumption).
- **vrng innovation gate:** measured jumps > 2.5 m/s from the estimate blend
  at quarter gain — they are detection glitches, not accelerations.

## 53. On the rig
It scores 5/20 with these changes and preferred the doorstep brake — the
exact behavior that stopped your drone dead in front of gate 2. The rig and
the real track now disagree systematically on braking and post-gate
behavior; the real track wins. Treat rig numbers as a smoke test only.

---
---

# PATCH v11 — after `v10_trial1` (fine tuning)

- **Gate 1 climb finally traced to LAUNCH**: stabilize thrust was HOVER+0.015,
  sustaining the boost climb — control took over with the drone still rising
  1.4 m/s at gate height with 7.5 m to go. Now HOVER−0.002 (arrests climb),
  boost shortened 0.7→0.55 s, vertical thrust damping 0.030→0.042.
- **Edge contacts**: crossings laterally scattered to p90 +0.44, and the
  setpoint bias was still aiming 0.28 m off-centre AT the plane. Bias now
  tapers to zero inside 3 m (entry shaping on approach, dead-centre at the
  plane), and gate-crossing speed 2.4→2.15.
- Doorstep brake fix confirmed working in the data (p90 brake angle = the cap).

---
---

# PATCH v12 — after `v11_trial1`

Gate 1 is THROUGH (launch fix confirmed). Three remaining behaviors, all
found in your description and confirmed in the data:

- **Under gate 2**: the fixed 0.35 aim-low offset is wrong when the gate is
  ABOVE you — it aims low exactly when you need to climb (crossed at +0.20
  below). Aim is now asymmetric: 0.10 when below the gate, 0.35 otherwise.
  Climb thrust gain 0.030→0.040.
- **Inertia pushed past gate 2**: the no-brake corridor floored speed at 2.4
  even while 1+ m misaligned. The floor now applies only when roughly AIMED
  (|lat| ≤ 0.9); misaligned at the doorstep ⇒ moderate brake (0.16) and slow
  to 1.0 m/s to realign instead of ramming past. Verified both modes.
- **Side-to-side swinging at gate 3**: yaw hunting at zero speed — yaw cmd
  rail-to-rail ±0.28 while vrng ≈ 0, 4.8 m off-axis; yaw swings the camera,
  the detection flips sides, yaw flips. Yaw gain now scales down at close
  range (floor 0.35), and yaw-bank coordination scales with SPEED (it is
  physically meaningless at hover — that was the swing's driver). Lateral
  damping 2.1→2.4.

---

# PATCH v13 — after `v12_trial1`

Gate 1 top contact with a CENTRED approach (vert −0.09, vvert ~0, aim
active). v11 went through with the same numbers. This is blind-commit-gap
variance now, not a mechanism: ~±0.3 m of drift in the half-second after the
lock dies decides top-brush vs clean. `COMMIT_SINK_THRUST` 0.008 → 0.014
biases that blind gap downward. No other changes — the stack is at the
point where single runs are noise and only attempt volume converts.

---

# PATCH v14 — after `v13_trial1`

Gate 1 clean. Gate 2 crash had a real mechanism: the v12 realign slowdown
(1.0 m/s) killed momentum — the drone reached the plane, stalled (vrng −0.6
at rng 1.8), and lateral drift walked it into the frame while it wallowed at
the threshold. Its estimated position was INSIDE the aperture; it didn't
miss, it loitered. Fix: realign speed 1.0→1.6, align threshold 0.9→1.1,
commit push floor 1.2→1.6. Slow down to square up — never stop at a gate.

---

# PATCH v15 — after `v14_trial1`

## The swinging, root-caused at last

`state.csv` showed measured bank at **+0.00 for three seconds while
target_bank commanded 0.65**. Accel-derived roll is physically blind in a
coordinated turn — apparent gravity tilts WITH the vehicle, so it reads
level precisely when banked and turning. The attitude loop chased that
phantom zero, overbanked, the specific force finally deviated on the slip,
the command reversed: that oscillation IS "the swinging thing", both times
it appeared. Low gains masked it before; v14's speeds exposed it.

Fix: complementary bank filter. Integrate our own commanded roll rate
(tracks the maneuver, never reads zero while rolling) with a slow 1.1/s pull
toward the accel measurement (kills drift). Every roll loop now closes on
the fused estimate. Unit-tested with the accel frozen at zero: v14 railed
forever; v15 converges.

This is the same lesson as the vvert saga from the other side: pure
measurement was as wrong as pure integration — the answer was always fusion.

---

# PATCH v16 — after `v15_trial1`

Top of gate 1 with a CENTRED estimated approach (+0.06) = the close-range
perception bias again — and the v12 aim asymmetry was stripping the deep
protective offset at the doorstep because the biased vert readings straddled
its 0.3 threshold. The reduced offset now requires BOTH vert > 0.5 AND
rng > 4 (genuinely climbing to an elevated gate from afar). Close range
always gets the full 0.35 offset. One-line fix; the gate-2 climb behavior
is untouched.

---

# PATCH v17 — the advisor build

Advice from a VQ2 finisher (top-20, all 17 gates), two tricks implemented:

1. **Edge-aware centre reconstruction.** Their words: "the classical detector
   fails precisely when the gate is most visible — close range, frame
   overflow, the bottom edge cut off by the 20° up-tilt." That is our
   doorstep bug, diagnosed independently. When the bbox clips a frame edge,
   the centre is rebuilt from the UNCLIPPED edges plus the known square
   geometry (visible top edge + full width ⇒ true centre), instead of the
   biased centroid. Tested: a bottom-clipped gate reads its true centre.

2. **Command-model acceleration** ("the quadrotor is its own accelerometer").
   a_up now comes from commanded thrust + fused attitude, hover-calibrated
   live by the trim integrator — their self-calibration trick, which our
   trim already was. The measured accelerometer a_up (which poisoned vvert
   twice tonight, and which the advisor flat-out calls unusable) is out of
   the vertical loop. Tested: +10% thrust ⇒ +0.85 m/s², accel value ignored.

Their harder ideas (vanishing-point attitude, projected-contour IRLS
refinement, learned policy) are the roadmap for the Physical Qualifier —
not tonight. The GPT lit review is a reasonable survey but a six-week CNN
plan; set aside.

Note: the course is 17 gates. The stack is gate-generic; nothing changes.

---

# PATCH v18 — after `v17_trial1`

Gate 1 clean (the advisor's edge reconstruction works). The turn overshoot
had a config geometry bug: braking only engaged inside BRAKE_MARGIN (2.5m)
but the no-brake corridor begins at 3.5m — the braking window was the empty
0.1m between them, so every turn was entered at full cruise. BRAKE_MARGIN →
3.6: deceleration now completes BY the corridor entrance. And the post-
overshoot wallow was the fused bank railed at its clip for 3s; the
complementary pull is now adaptive (2.0/s on >0.6 rad disagreement), so a
railed estimate snaps back to the accel in ~0.5s. Both unit-tested.

---

# PATCH v19 — after `v18_trial1`

The swing in front of gate 2 is the two-turn entry problem: reach the gate,
THEN turn into it. Direct gate-homing cannot express that maneuver — but the
cyan racing line can; it arcs around and into every gate at the correct
entry angle by construction. v19 ARC REALIGN: when close (<4.5m), slow
(<1.6 m/s), badly misaligned (|lat|>0.9) and the line is visible, the
controller flies the line's arc instead of homing on the gate
(`roll_source=arc_realign`). Aligned or line-less cases unchanged. Pursuit
logic extracted to one method used by both paths; no other behavior touched
— one change, deliberately, per your "does a new thing every run."

---

# PATCH v20 — FINAL (safe mode)

"Up and over into the ground" = line pursuit at a gate face: the racing line
ASCENDS through the aperture, pursuit climbed the arc over the gate, then
dove on the line's far-side drop with v18's deepened descend authority.
Fixes: pursuit locked out for 1.2s after losing a close-range lock (commit
owns the pass-through), descend clip 0.080→0.050, aim offset 0.20→0.28
(gate-1 top clipped 2 of 3 runs), and SAFE MODE: cruise 2.5→2.0, gentler
line pitch. 17 gates at 2 m/s fits the run limit several times over —
completion is the whole objective. This is the last build: everything
remaining is variance, and attempts beat patches from here.

---

# PATCH v21 — after the first qual run (best yet)

Through-aligned at 1.71m from gate 2, the primary lock jumped 2.07→11.22m in
one tick — a switch to a different object — and steering followed it away.
The existing warning printed and was obeyed anyway. v21 DOORSTEP CONTINUITY
GUARD: inside 3.5m, a >3m one-tick distance jump drops the lock instead of
following it, so commit fires and carries the drone through the gate it was
already lined up on. COMMIT_TRIGGER widened 2.6→3.0 to match. Far-range
relocks unaffected (tested). One change only.
