#!/usr/bin/env python3
"""
sim_check.py
Offline closed-loop test rig. Flies the REAL controller against a simple
physics model so control changes can be evaluated in seconds without the
DCL simulator running.

It is not a replacement for flying. Its job is to catch sign errors,
saturation and oscillation before you spend a run on them -- the class of
bug that has cost the last three iterations.

Plant, calibrated from v3_trial1 telemetry:
  * near-perfect body-rate tracking (commanded 0.28 rad/s produced ~0.28)
  * a_lat  =  g*tan(roll)
  * a_fwd  = -g*tan(pitch)          (nose down = forward)
  * a_up   =  (thrust/HOVER)*g*cos(roll)*cos(pitch) - g
  * linear drag
  * HOVER = 0.2827 (least-squares fit of a_up vs commanded thrust)

    python sim_check.py
"""
import sys

import numpy as np

sys.path.insert(0, ".")
import config
import control
from messages import GatePose

TRUE_HOVER = 0.2827
DRAG = 0.25
APERTURE_HALF = config.GATE_INNER_M / 2.0

CLK = {"t": 0.0}
control.now = lambda: CLK["t"]

# (forward_gap, lateral_offset, vertical_offset) of each gate from the last
COURSE = [
    (18.0,  0.0,  2.0),   # gate 0 - straight ahead, ABOVE the launch pad
    (16.0,  6.0,  0.0),   # gate 1 - right-hand turn
    (14.0, -7.0,  0.0),   # gate 2 - hard left
    (6.0,  -4.0,  0.0),   # gate 3 - very close to gate 2, the tight pair
    (16.0,  5.0,  2.0),   # gate 4 - right and climbing
]


class Vehicle:
    def __init__(self):
        self.p = np.zeros(3)          # world: [east, north(forward), up]
        self.v = np.zeros(3)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

    def step(self, cmd, dt):
        self.roll += cmd.body_rates[0] * dt
        self.pitch += cmd.body_rates[1] * dt
        self.yaw += cmd.body_rates[2] * dt
        self.roll = float(np.clip(self.roll, -1.2, 1.2))
        self.pitch = float(np.clip(self.pitch, -1.2, 1.2))

        a_lat = config.GRAVITY * np.tan(self.roll)
        a_fwd = -config.GRAVITY * np.tan(self.pitch)
        a_up = ((cmd.thrust / TRUE_HOVER) * config.GRAVITY
                * np.cos(self.roll) * np.cos(self.pitch) - config.GRAVITY)

        c, s = np.cos(self.yaw), np.sin(self.yaw)
        a_world = np.array([a_fwd * s + a_lat * c,
                            a_fwd * c - a_lat * s,
                            a_up])
        self.v += (a_world - DRAG * self.v) * dt
        self.p += self.v * dt


class FakeAttitude:
    valid = True

    def __init__(self, roll, pitch, a_up):
        self.roll = roll
        self.pitch = pitch
        self.a_up = a_up


def make_pose(veh, gate, noise, rng_state):
    """True relative geometry -> a GatePose in the controller's convention."""
    d = gate - veh.p
    c, s = np.cos(veh.yaw), np.sin(veh.yaw)
    fwd = d[1] * c + d[0] * s
    lat = d[0] * c - d[1] * s
    up = d[2]
    if fwd <= 0.25:
        return None, fwd, lat, up
    pos = np.array([lat, -up, fwd]) + rng_state.normal(0, noise, 3)
    return GatePose(timestamp=CLK["t"], position=pos, rvec=np.zeros(3),
                    rotation_matrix=np.eye(3), corners_2d=np.zeros((4, 2)),
                    confidence=1.0,
                    distance=float(np.linalg.norm(pos))), fwd, lat, up


def fly(label, noise=0.06, verbose=True, seed=7):
    rng_state = np.random.default_rng(seed)
    veh = Vehicle()
    ctrl = control.SimpleGateController()
    gates = []
    cur = np.zeros(3)
    for gap, dl, dv in COURSE:
        cur = cur + np.array([dl, gap, dv])
        gates.append(cur.copy())

    CLK["t"] = 0.0
    dt = 1 / 30.0
    gi = 0
    results = []
    prev_fwd = None
    a_up_meas = 0.0

    while CLK["t"] < 90 and gi < len(gates):
        CLK["t"] += dt
        pose, fwd, lat, up = make_pose(veh, gates[gi], noise, rng_state)
        sec = None
        if gi + 1 < len(gates):
            sec, _, _, _ = make_pose(veh, gates[gi + 1], noise, rng_state)

        att = FakeAttitude(veh.roll, veh.pitch, a_up_meas)
        cmd = ctrl.compute(pose, None, sec, None, None, att)

        v0 = veh.v[2]
        veh.step(cmd, dt)
        a_up_meas = (veh.v[2] - v0) / dt

        if prev_fwd is not None and prev_fwd > 0 and fwd <= 0:
            miss = float(np.hypot(lat, up))
            results.append((gi, lat, up, miss, float(np.linalg.norm(veh.v))))
            gi += 1
            ctrl.on_gate_advance()
            prev_fwd = None
            continue
        if fwd is not None and fwd < 0.3 and prev_fwd is not None and fwd > prev_fwd:
            results.append((gi, lat, up, float(np.hypot(lat, up)), float(np.linalg.norm(veh.v))))
            gi += 1
            ctrl.on_gate_advance()
            prev_fwd = None
            continue
        if fwd is not None and (fwd > 45.0 or abs(lat) > 25.0):
            results.append((gi, lat, up, float(np.hypot(lat, up)), float(np.linalg.norm(veh.v))))
            gi += 1
            ctrl.on_gate_advance()
            prev_fwd = None
            continue
        prev_fwd = fwd

    passed = sum(1 for r in results if abs(r[1]) < APERTURE_HALF and abs(r[2]) < APERTURE_HALF)
    if verbose:
        print(f"\n{label}")
        print(f"  {'gate':>4} {'lat':>7} {'vert':>7} {'miss':>7} {'speed':>6}   result")
        for gi_, lat, up, miss, spd in results:
            ok = abs(lat) < APERTURE_HALF and abs(up) < APERTURE_HALF
            why = "THROUGH" if ok else (
                ("clips TOP" if up < -APERTURE_HALF else "clips BOTTOM") if abs(up) >= APERTURE_HALF
                else ("wide RIGHT" if lat < 0 else "wide LEFT"))
            print(f"  {gi_:>4} {lat:+7.2f} {up:+7.2f} {miss:7.2f} {spd:6.2f}   {why}")
        print(f"  ---> {passed}/{len(gates)} gates cleared")
    return passed, len(gates), results


if __name__ == "__main__":
    total_p = total_n = 0
    for seed in (7, 11, 23, 41):
        p, n, _ = fly(f"seed {seed}", seed=seed, verbose=(seed == 7))
        total_p += p
        total_n += n
    print(f"\nACROSS 4 SEEDS: {total_p}/{total_n} gates")
