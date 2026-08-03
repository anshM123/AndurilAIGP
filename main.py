#!/usr/bin/env python3
"""
main.py
State-based controller stack. Timing printer shows the REAL state fields
(state_lat/rng/vert/vlat/vvert/vrng, lat_err/vert_err) AND (this
revision) the new speed-plan / bank fields: bank= (dead-reckoned bank
estimate), v_tgt= (brake-profile allowed speed now), v_gate= (planned
gate-crossing speed for the corner ahead), roll_lim= (speed-gated roll
ceiling). Log invariant to check: |rates[0]| <= roll_lim on every line.
"""
from __future__ import annotations

import argparse
import signal
import sys
import time
from typing import Optional

import numpy as np
import cv2

import config
from messages import now, ControlCommand
from drone_interface import DroneInterface
from recorder import DataRecorder
from perception import GateDetector
from estimation import SimpleGateEstimator
from control import SimpleGateController
from attitude import AttitudeEstimator


PHASE_IDLE = "IDLE"
PHASE_COUNTDOWN = "COUNTDOWN"
PHASE_LIVE = "LIVE"
PHASE_FINISHED = "FINISHED"


def race_phase(race_status):
    if not race_status:
        return PHASE_IDLE, None
    finish = race_status.get("race_finish_time_ns")
    if isinstance(finish, (int, float)) and finish >= 0:
        return PHASE_FINISHED, None
    start = race_status.get("race_start_boot_time_ms")
    if not isinstance(start, (int, float)) or start <= 0:
        return PHASE_IDLE, None
    sim_now = race_status.get("sim_boot_time_ms")
    if not isinstance(sim_now, (int, float)) or sim_now <= 0:
        return PHASE_IDLE, None
    if sim_now < start:
        return PHASE_COUNTDOWN, int(start - sim_now)
    return PHASE_LIVE, 0


class AutonomyNode:
    def __init__(self, record: bool = True, run_name: Optional[str] = None, show_viz: bool = True):
        self.interface = DroneInterface()
        self.detector = GateDetector()
        self.estimator = SimpleGateEstimator(alpha=0.4)
        self.controller = SimpleGateController()
        self.attitude = AttitudeEstimator()

        self.recorder: Optional[DataRecorder] = None
        if record:
            self.recorder = DataRecorder(run_name=run_name)

        self.show_viz = show_viz
        self._running = False
        self._loop_count = 0
        self._stale_ticks = 0
        self._none_cmd_count = 0
        self._last_loop_t = now()
        self._last_primary_dist = None
        self._last_gate_idx: Optional[int] = None
        self._last_cmd: Optional[ControlCommand] = None
        self._rate_window = []

        # Keep the telemetry window available from process start.  The old
        # viewer was only created after the race became LIVE, which made it
        # look as if visualization was broken during countdown/connection.
        if self.show_viz:
            try:
                cv2.namedWindow("Anduril GP - Live Tracking", cv2.WINDOW_NORMAL)
                cv2.resizeWindow("Anduril GP - Live Tracking", 960, 540)
                splash = np.zeros((360, 640, 3), dtype=np.uint8)
                cv2.putText(splash, "Anduril GP telemetry", (28, 110),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 220, 255), 2)
                cv2.putText(splash, "Connecting to simulator...", (28, 160),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (220, 220, 220), 2)
                cv2.putText(splash, "Press Q to stop visualization", (28, 210),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (180, 180, 180), 1)
                cv2.imshow("Anduril GP - Live Tracking", splash)
                cv2.waitKey(1)
            except cv2.error as exc:
                print(f"[viz] disabled: {exc}", flush=True)
                self.show_viz = False

        signal.signal(signal.SIGINT, self._signal_handler)
        signal.signal(signal.SIGTERM, self._signal_handler)

    def _signal_handler(self, sig, frame):
        print("\n[main] Shutdown signal received.")
        self._running = False

    def _safe_command(self, cmd) -> ControlCommand:
        if cmd is None:
            self._none_cmd_count += 1
            if self._none_cmd_count <= 5 or self._none_cmd_count % 50 == 0:
                print("[main] WARNING: controller.compute() returned None -- holding "
                      f"hover (occurrence #{self._none_cmd_count}). control.py bug.")
            return ControlCommand(
                timestamp=now(),
                body_rates=np.array([0.0, 0.0, 0.0]),
                thrust=config.HOVER_THRUST,
                source="none_guard",
            )
        return cmd

    def start(self) -> None:
        print("[main] Starting autonomy node (Perception + Estimation + Control)...")
        if not self.interface.connect():
            print("[main] ERROR: failed to connect")
            sys.exit(1)

        try:
            for _ in range(10):
                self.interface.send_neutral(thrust=config.COUNTDOWN_THRUST)
                time.sleep(0.02)

            reset_ok = self.interface.reset_sim()
            if not reset_ok:
                print("[main] WARNING: sim reset was not confirmed accepted. If the next "
                      "race start is rejected, a manual sim restart is likely required.")
            self.interface.arm()

            print("[main] Waiting for race to go LIVE...")
            print("[main] (Drone will stay at zero thrust on the pad until race starts)")

            last_phase = None
            while True:
                race_status = self.interface.get_race_status()
                phase, ms_to_start = race_phase(race_status)

                if phase != last_phase:
                    print(f"[main] phase -> {phase} | raw status: {race_status} | ms_to_start={ms_to_start}")
                    last_phase = phase

                if self.show_viz:
                    status = np.zeros((360, 640, 3), dtype=np.uint8)
                    cv2.putText(status, f"SIMULATOR: {phase}", (24, 90),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                                (0, 255, 0) if phase == PHASE_LIVE else (0, 220, 255), 2)
                    if ms_to_start is not None:
                        cv2.putText(status, f"start in {ms_to_start/1000.0:.2f}s", (24, 135),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (220, 220, 220), 2)
                    cv2.putText(status, "Waiting for camera/control handoff...", (24, 190),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (180, 180, 180), 1)
                    cv2.imshow("Anduril GP - Live Tracking", status)
                    if cv2.waitKey(1) & 0xFF == ord('q'):
                        self._running = False
                        break

                if phase == PHASE_LIVE:
                    print("\n[main] RACE LIVE! Running scripted launch...\n")
                    break

                self.interface.send_neutral(thrust=config.COUNTDOWN_THRUST)
                time.sleep(0.01)

            self._running = True
            self._launch_sequence()
            self._wait_for_first_frame()
            self._main_loop()
        finally:
            self._shutdown()

    def _launch_sequence(self) -> None:
        t0 = now()
        print(f"[main] Launch: boost {config.LAUNCH_BOOST_THRUST:.3f} for "
              f"{config.LAUNCH_BOOST_S:.1f}s, then stabilize "
              f"{config.LAUNCH_STABILIZE_THRUST:.3f} to {config.LAUNCH_TOTAL_S:.1f}s")

        while self._running:
            elapsed = now() - t0
            if elapsed >= config.LAUNCH_TOTAL_S:
                break

            thrust = (config.LAUNCH_BOOST_THRUST if elapsed < config.LAUNCH_BOOST_S
                      else config.LAUNCH_STABILIZE_THRUST)

            cmd = ControlCommand(
                timestamp=now(),
                body_rates=np.array([0.0, 0.0, 0.0]),
                thrust=thrust,
                source="launch",
            )
            self.interface.send_command(cmd)
            self._last_cmd = cmd
            if self.recorder:
                self.recorder.record_command(cmd)

            time.sleep(config.CONTROL_DT)

        print("[main] Launch sequence complete.\n")

    def _wait_for_first_frame(self) -> None:
        print("[main] Waiting for first camera frame before control begins "
              "(holding hover)...")
        waited_since = now()
        warned = False
        while self._running:
            frame = self.interface.get_camera_frame()
            if frame is not None:
                if self.recorder:
                    self.recorder.record_camera(frame)
                imu = self.interface.get_imu()
                if self.recorder and imu is not None:
                    self.recorder.record_imu(imu)

                att = self.attitude.update(imu)
                detections, poses = self.detector.detect_and_estimate(frame, att)
                line_reading = self.detector.detect_track_line(frame)
                line_profile = self.detector.sample_line_profile(frame)
                line_la = self.detector.line_lookahead_angles(frame, att)
                primary = self.estimator.update(poses, imu)
                secondary = self.estimator.get_secondary()
                cmd = self._safe_command(
                    self.controller.compute(primary, imu, secondary, line_reading,
                                            line_profile, att, line_la)
                )
                self.interface.send_command(cmd)
                self._last_cmd = cmd
                if self.recorder:
                    self.recorder.record_command(cmd)

                waited_ms = (now() - waited_since) * 1000.0
                print(f"[main] First camera frame received after {waited_ms:.0f}ms. "
                      f"Handing off to control loop.\n")
                return

            self.interface.send_neutral(thrust=config.HOVER_THRUST)

            waited = now() - waited_since
            if waited > 3.0 and not warned:
                print("[main] WARNING: still no camera frame after 3s of hover. "
                      "Check the vision UDP feed (port 5600). Holding hover.")
                warned = True

            time.sleep(0.005)

    def _check_gate_advance(self) -> None:
        race_status = self.interface.get_race_status()
        if not race_status:
            return
        gate_idx = race_status.get("active_gate_index")
        if not isinstance(gate_idx, int):
            return
        if self._last_gate_idx is None:
            self._last_gate_idx = gate_idx
            print(f"[main] active_gate_index baseline = {gate_idx}")
            return
        # The simulator can briefly publish a stale lower index during a
        # collision/visibility transition.  Treat gate progress as monotonic
        # for the lifetime of this run; accepting a regression would reset the
        # estimator/controller to an already-cleared gate and make the vehicle
        # fly back toward the wrong target.
        if gate_idx < self._last_gate_idx:
            print(f"[main] ignoring stale gate regression "
                  f"{self._last_gate_idx} -> {gate_idx}", flush=True)
            return
        if gate_idx != self._last_gate_idx:
            print(f"\n[main] *** GATE ADVANCE: {self._last_gate_idx} -> {gate_idx} *** "
                  f"dropping old lock, entering search-for-next\n")
            self.estimator.on_gate_advance()
            self.controller.on_gate_advance(gate_idx)
            self._last_gate_idx = gate_idx

    def _main_loop(self) -> None:
        target_dt = config.CONTROL_DT
        print(f"[main] Loop target ~{config.CONTROL_RATE_HZ:.0f} Hz")
        print("[main] State-based controller + gate-index sequencing active. "
              "Press 'q' or Ctrl+C to stop.\n")

        while self._running:
            loop_start = now()

            self._check_gate_advance()

            frame = self.interface.get_camera_frame()
            imu = self.interface.get_imu()

            if frame is None:
                self._stale_ticks += 1
                if self._last_cmd is not None:
                    self.interface.send_command(self._last_cmd)
                else:
                    self.interface.send_neutral(thrust=config.HOVER_THRUST)
                time.sleep(0.002)
                continue

            if self.recorder:
                self.recorder.record_camera(frame)
                if imu is not None:
                    self.recorder.record_imu(imu)

            att = self.attitude.update(imu)
            detections, poses = self.detector.detect_and_estimate(frame, att)
            line_reading = self.detector.detect_track_line(frame)
            line_profile = self.detector.sample_line_profile(frame)
            line_la = self.detector.line_lookahead_angles(frame, att)
            primary = self.estimator.update(poses, imu)
            secondary = self.estimator.get_secondary()
            cmd = self._safe_command(
                self.controller.compute(primary, imu, secondary, line_reading,
                                        line_profile, att, line_la)
            )

            self.interface.send_command(cmd)
            self._last_cmd = cmd
            if self.recorder:
                self.recorder.record_command(cmd)

            self._update_timing(loop_start, detections, poses, primary, secondary, cmd, line_reading)
            if self.recorder:
                self.recorder.record_state(now(), self.controller.roll_debug, cmd)
            self._loop_count += 1

            if self.recorder:
                self.recorder.maybe_flush()

            if self.show_viz and self._loop_count % 2 == 0:
                vis = self.detector.draw_detections(frame.image, detections, poses)

                if primary is not None:
                    lookahead = primary.position * (config.LOOKAHEAD_DISTANCE / max(primary.distance, 0.1))
                    vis = self.detector.draw_path_and_lookahead(vis, poses, primary, lookahead)

                    c = primary.corners_2d.mean(axis=0).astype(int)
                    cv2.circle(vis, tuple(c), 14, (0, 0, 255), 2)
                    cv2.putText(vis, f"PRIMARY {primary.distance:.1f}m",
                                (c[0] - 45, c[1] + 28),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)

                    if secondary is not None:
                        sc = secondary.corners_2d.mean(axis=0).astype(int)
                        cv2.circle(vis, tuple(sc), 12, (255, 0, 255), 2)
                        cv2.putText(vis, f"NEXT? {secondary.distance:.1f}m",
                                    (sc[0] - 45, sc[1] + 24),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
                        cv2.line(vis, tuple(c), tuple(sc), (255, 0, 255), 1)

                rd = self.controller.roll_debug
                gate_txt = f"gate_idx={self._last_gate_idx}" if self._last_gate_idx is not None else "gate_idx=?"
                cv2.putText(vis, f"{gate_txt} | lat={rd.get('state_lat',0):+.2f} "
                                 f"vert={rd.get('vert_err',0):+.2f} rng={rd.get('state_rng',0):.1f} | "
                                 f"bank={rd.get('est_bank',0):+.2f} v_tgt={rd.get('target_speed',0):.2f} | "
                                 f"cmd={self._last_cmd.source if self._last_cmd else '-'}",
                            (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

                cv2.imshow("Anduril GP - Live Tracking", vis)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    self._running = False

            elapsed = now() - loop_start
            sleep_t = target_dt - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)

    def _update_timing(self, loop_start, detections, poses, primary, secondary, cmd, line_reading=None):
        att = self.attitude.get()
        now_t = now()
        dt = now_t - self._last_loop_t
        self._last_loop_t = now_t

        self._rate_window.append(1.0 / max(dt, 1e-6))
        if len(self._rate_window) > 40:
            self._rate_window.pop(0)
        loop_rate = float(np.mean(self._rate_window))

        JUMP_WARN_THRESHOLD_M = 4.0
        if primary is not None and self._last_primary_dist is not None:
            jump = primary.distance - self._last_primary_dist
            if abs(jump) > JUMP_WARN_THRESHOLD_M:
                print(f"[WARNING] primary distance jumped {self._last_primary_dist:.2f}m "
                      f"-> {primary.distance:.2f}m (delta={jump:+.2f}m) in a single tick -- "
                      f"likely a lock switch to a different object, not real motion.")
                # v21: at the gate face, ACT on it -- drop the lock so commit
                # threads the gate we were aligned on (the first qual run
                # followed exactly this jump away from gate 2 at 1.71m).
                if (jump > config.DOORSTEP_JUMP_VETO_M
                        and self._last_primary_dist < config.DOORSTEP_JUMP_RANGE_M):
                    print("[main] DOORSTEP JUMP -> dropping lock; commit takes over")
                    self.estimator.doorstep_drop()
                    primary = None
        self._last_primary_dist = primary.distance if primary is not None else None

        if self._loop_count % config.PRINT_TIMING_EVERY_N_LOOPS == 0:
            n_det = len(detections)
            n_pose = len(poses)
            gate_str = f"g{self._last_gate_idx}" if self._last_gate_idx is not None else "g?"

            if primary is not None:
                px, py, pz = primary.position
                rates = cmd.body_rates
                rd = self.controller.roll_debug

                if secondary is not None:
                    sx, sy, sz = secondary.position
                    next_str = f" next: x={sx:+5.2f} z={sz:5.2f}m"
                else:
                    next_str = " next: none"

                print(
                    f"[timing] {loop_rate:5.1f} Hz | {gate_str} | gates={n_det:2d} poses={n_pose:2d} | "
                    f"primary: x={px:+6.2f} y={py:+6.2f} z={pz:5.2f}m |{next_str} | "
                    f"rates=[{rates[0]:+5.2f} {rates[1]:+5.2f} {rates[2]:+5.2f}] thrust={cmd.thrust:.3f} | "
                    f"src={rd.get('roll_source','?')} "
                    f"STATE[lat={rd.get('state_lat',0):+.2f} rng={rd.get('state_rng',0):5.2f} "
                    f"vlat={rd.get('state_vlat',0):+.2f} vvert={rd.get('state_vvert',0):+.2f} "
                    f"vrng={rd.get('state_vrng', rd.get('closing_speed',0)):+.2f} "
                    f"bank={rd.get('est_bank',0):+.2f}] "
                    f"lat_err={rd.get('lat_err',0):+.2f} vert_err={rd.get('vert_err',0):+.2f} "
                    f"setpoint_lat={rd.get('setpoint_lat',0):+.2f} turn_sev={rd.get('turn_severity',0):.2f} "
                    f"v_tgt={rd.get('target_speed',0):4.2f} v_gate={rd.get('v_gate',0):4.2f} "
                    f"roll_lim={rd.get('roll_limit',0):4.2f}"
                    f" | ATT[{'ok' if rd.get('att_valid') else '--'} "
                    f"roll={np.degrees(att.roll):+5.1f} pitch={np.degrees(att.pitch):+5.1f}] "
                    f"line={('%+.2f' % rd['line_offset']) if rd.get('line_offset') is not None else '  none'} "
                    f"ttg={rd.get('ttg',0):4.2f} pred_lat={rd.get('predicted_lat',0):+5.2f}"
                    f" | VERT[vvert={rd.get('state_vvert',0):+5.2f} a_up={rd.get('a_up',0):+5.2f} "
                    f"damp={rd.get('vert_damp',0):+.3f} trim={rd.get('thrust_trim',0):+.3f}]"
                )
            else:
                rd = self.controller.roll_debug
                print(f"[timing] {loop_rate:5.1f} Hz | {gate_str} | gates={n_det:2d} poses={n_pose:2d} | "
                      f"no primary -- cmd={cmd.source} "
                      f"rates=[{cmd.body_rates[0]:+5.2f} {cmd.body_rates[1]:+5.2f} {cmd.body_rates[2]:+5.2f}] "
                      f"thrust={cmd.thrust:.3f} bank={rd.get('est_bank',0):+.2f}")

    def _shutdown(self):
        print("[main] Shutting down...")
        try:
            self.interface.send_neutral(thrust=config.COUNTDOWN_THRUST)
        except Exception:
            pass
        self.interface.close()
        if self.recorder:
            self.recorder.close()
        cv2.destroyAllWindows()
        print(f"[main] Clean exit. ({self._stale_ticks} stale ticks, "
              f"{self._none_cmd_count} None-command hovers)")


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--no-record", action="store_true")
    p.add_argument("--no-viz", action="store_true")
    p.add_argument("--run-name", type=str, default=None)
    return p.parse_args()


if __name__ == "__main__":
    args = parse_args()
    node = AutonomyNode(
        record=not args.no_record and config.RECORD_BY_DEFAULT,
        run_name=args.run_name,
        show_viz=not args.no_viz,
    )
    node.start()
