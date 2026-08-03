# Team Yellowjacket — AIGP Autonomous Drone Racing Stack

Autonomous drone racing controller for the Anduril AI Grand Prix simulator (MAVLink-based, ~30-gate course). Solo project, built from scratch with no prior computer vision or robotics background — feedback very welcome.

## Status

Currently clears the first several gates using a state-estimator + setpoint-controller architecture. An earlier, simpler rate-mode controller (chase the gate's raw bearing) reliably orbited, rolled over, or hit gates around gate 2 — this stack was a rebuild from the ground up to fix that.

## Architecture

- **`perception.py`** — gate detection via HSV colour thresholding + contour detection, plus a lightweight pose estimate (relative position, distance) from apparent gate size and image-plane offset. Also samples the simulator's rendered guide line for lookahead steering.
- **`estimation.py`** (`SimpleGateEstimator`) — primary/secondary gate tracking with proximity-based lock stability, commit-range handling, and hardening against two specific failure modes found in flight logs: track-jump vetoes (rejecting implausible distance/bearing jumps on lock-switch or fresh acquisition) and pass-through capture rejection (a far gate seen through the one being crossed getting mistaken for the same gate).
- **`state.py`** (`RelativeStateEstimator`) — dead-reckoned position, velocity, and bank angle relative to the current gate. The sim's IMU is confirmed unusable for attitude estimation (no clean gravity vector at rest, no gyro/accel correlation), so velocity and bank are both derived by integrating our own commanded rates rather than from any onboard sensor. Range-rate (closing speed) gets a periodic measured correction from a held baseline (re-seeded every ~0.1s) rather than differentiating noisy per-frame detections.
- **`control.py`** (`SimpleGateController`) — steers to a moving position setpoint on the line toward the next gate (not raw bearing-chasing). Includes a brake-point speed plan (plans a gate-crossing speed from upcoming turn severity, then brakes on a physics-based parabola rather than a fixed near-gate threshold), a physical bank/thrust compensation (`hover_thrust / cos(bank)`, with a hard stop below the thrust ceiling), and a speed-gated roll ceiling (less roll authority permitted at higher closing speed).
- **`path_planner.py`** — blends the steering target between the primary and next (secondary) gate as the primary is approached, so the drone is already angled toward the next gate before crossing the current one.
- **`main.py`** — orchestrates the loop: connects to the sim over MAVLink, handles launch/race-phase sequencing, gate-advance detection, and recording.
- **`recorder.py`** — logs camera frames, IMU, and commands per run to `logs/<run_name>/` for offline analysis.
- **`review_run.py`** / **`analyze_gyro_axis.py`** — offline tools for replaying a recorded run and analyzing IMU data respectively.

## Known issues / open work

- Vertical (altitude) control authority in sustained turns is still being validated against the new bank compensation.
- Gate association can still be fragile in dense multi-gate views.
- No true localization/VIO — all state is relative to the current gate and reset at each gate advance.

## Running

Requires the AI GP simulator running locally and a Python venv with `pymavlink`, `opencv-python`, `numpy`.
