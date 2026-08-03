"""
drone_interface.py
Real interface for the Anduril AI GP simulator.

v-next: get_camera_frame() now returns None unless a NEW image has
arrived since the last call (per-image sequence number from the vision
thread). frame_id is now the true camera frame count, so recorded ids
and every "per-frame" heuristic downstream are honest instead of
"per-100Hz-tick".
"""

from __future__ import annotations

import threading
import time
import struct
from typing import Optional, Dict
import numpy as np
import cv2

from pymavlink import mavutil

from messages import CameraFrame, ImuMeasurement, BatteryStatus, ControlCommand, now
import config

MAVLINK_CMD_SIM_RESET = 31000


class DroneInterface:
    def __init__(self):
        self._connected = False
        self._sim_conn = None
        self._mavlink_thread = None
        self._vision_thread = None
        self._running = False
        self._boot_ms = None

        self._latest_image: Optional[np.ndarray] = None
        self._latest_imu: Optional[dict] = None
        self._latest_race_status: Optional[dict] = None
        self._latest_ack: Optional[dict] = None
        self._last_mode = None

        self._image_seq = 0        # incremented by vision thread per decoded frame
        self._consumed_seq = 0     # last seq handed out via get_camera_frame

        self._vision_chunks: Dict[int, Dict[int, bytes]] = {}
        self._expected_chunks: Dict[int, int] = {}
        self._chunk_first_seen: Dict[int, float] = {}

        self._lock = threading.Lock()

    def connect(self) -> bool:
        print("[DroneInterface] Connecting to real simulator...")
        try:
            self._sim_conn = mavutil.mavlink_connection('udpin:127.0.0.1:14550')
            self._sim_conn.wait_heartbeat(timeout=10)
            print("[DroneInterface] Heartbeat received. Connected.")
            # The controller sends body-rate setpoints.  Angle mode applies
            # an additional attitude hold around those commands and can fight
            # the rate loop, especially during gate handoff. Request Acro
            # explicitly when the simulator exposes a named mode; retain a
            # graceful fallback for endpoints that do not implement modes.
            try:
                self._sim_conn.set_mode("ACRO")
                print("[DroneInterface] Requested ACRO flight mode.")
            except Exception as mode_err:
                print(f"[DroneInterface] ACRO mode request unavailable: {mode_err}")
            self._boot_ms = int(time.time() * 1000)
        except Exception as e:
            print(f"[DroneInterface] Connection failed: {e}")
            return False

        self._running = True
        self._mavlink_thread = threading.Thread(target=self._mavlink_loop, daemon=True)
        self._vision_thread = threading.Thread(target=self._vision_loop, daemon=True)

        self._mavlink_thread.start()
        self._vision_thread.start()

        self._connected = True
        return True

    def reset_sim(self) -> bool:
        if not self._connected or self._sim_conn is None:
            print("[DroneInterface] reset_sim(): not connected, skipped.")
            return False

        with self._lock:
            self._latest_ack = None

        send_t = time.time()
        print("[DroneInterface] Resetting sim to pad state...")
        self._sim_conn.mav.command_long_send(
            self._sim_conn.target_system,
            self._sim_conn.target_component,
            MAVLINK_CMD_SIM_RESET,
            0, 0, 0, 0, 0, 0, 0, 0,
        )

        timeout_s = 2.0
        ack = None
        while time.time() - send_t < timeout_s:
            self.send_neutral(thrust=config.COUNTDOWN_THRUST)
            with self._lock:
                candidate = self._latest_ack
            if candidate is not None and candidate["t"] >= send_t:
                ack = candidate
                break
            time.sleep(0.02)

        if ack is None:
            print("[DroneInterface] reset_sim(): no COMMAND_ACK received within "
                  f"{timeout_s:.1f}s -- sim may not support this command ID, or may "
                  "be ignoring it silently.")
            return False

        if ack["command"] != MAVLINK_CMD_SIM_RESET:
            print(f"[DroneInterface] reset_sim(): most recent ACK was for a different "
                  f"command ({ack['command']}, not {MAVLINK_CMD_SIM_RESET}). "
                  f"Treating reset as unconfirmed.")
            return False

        result_names = {
            v: k for k, v in vars(mavutil.mavlink).items()
            if k.startswith("MAV_RESULT_") and isinstance(v, int)
        }
        result_str = result_names.get(ack["result"], f"unknown({ack['result']})")
        print(f"[DroneInterface] reset_sim(): ACK result = {result_str}")

        if ack["result"] == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            settle_t0 = time.time()
            while time.time() - settle_t0 < 0.5:
                self.send_neutral(thrust=config.COUNTDOWN_THRUST)
                time.sleep(0.02)
            return True

        return False

    def arm(self) -> None:
        if not self._connected or self._sim_conn is None:
            return
        print("[DroneInterface] Arming...")
        self._sim_conn.mav.command_long_send(
            self._sim_conn.target_system,
            self._sim_conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0,
        )

    def close(self) -> None:
        if not self._connected:
            return
        print("[DroneInterface] Closing connection.")
        self._running = False
        if self._mavlink_thread:
            self._mavlink_thread.join(timeout=1.0)
        if self._vision_thread:
            self._vision_thread.join(timeout=1.0)
        if self._sim_conn:
            self._sim_conn.close()
        self._connected = False

    def get_camera_frame(self) -> Optional[CameraFrame]:
        """Returns a frame ONLY if a new image arrived since the last call.
        None means 'nothing new yet', not 'camera broken'."""
        with self._lock:
            if self._latest_image is None or self._image_seq == self._consumed_seq:
                return None
            self._consumed_seq = self._image_seq
            img = self._latest_image.copy()
            seq = self._image_seq
        return CameraFrame(
            timestamp=now(),
            image=img,
            frame_id=seq,
        )

    def get_imu(self) -> Optional[ImuMeasurement]:
        with self._lock:
            if self._latest_imu is None:
                return None
            imu = self._latest_imu
            return ImuMeasurement(
                timestamp=now(),
                angular_velocity=np.array(imu.get("gyro", [0, 0, 0]), dtype=float),
                linear_acceleration=np.array(imu.get("accel", [0, 0, 9.81]), dtype=float),
            )

    def get_battery(self) -> Optional[BatteryStatus]:
        return BatteryStatus(timestamp=now(), voltage=15.8, percentage=100.0)

    def get_race_status(self) -> Optional[dict]:
        with self._lock:
            return dict(self._latest_race_status) if self._latest_race_status else None

    def send_command(self, cmd: ControlCommand) -> None:
        if not self._connected or self._sim_conn is None:
            return

        if self._boot_ms is None:
            self._boot_ms = int(time.time() * 1000)

        time_boot_ms = int(time.time() * 1000) - self._boot_ms
        time_boot_ms = time_boot_ms & 0xFFFFFFFF

        self._sim_conn.mav.set_attitude_target_send(
            time_boot_ms,
            self._sim_conn.target_system,
            self._sim_conn.target_component,
            0b10000000,
            [1.0, 0.0, 0.0, 0.0],
            float(cmd.body_rates[0]),
            float(cmd.body_rates[1]),
            float(cmd.body_rates[2]),
            float(cmd.thrust),
        )

    def send_neutral(self, thrust: float = config.COUNTDOWN_THRUST) -> None:
        if not self._connected or self._sim_conn is None:
            return

        if self._boot_ms is None:
            self._boot_ms = int(time.time() * 1000)

        time_boot_ms = int(time.time() * 1000) - self._boot_ms
        time_boot_ms = time_boot_ms & 0xFFFFFFFF

        self._sim_conn.mav.set_attitude_target_send(
            time_boot_ms,
            self._sim_conn.target_system,
            self._sim_conn.target_component,
            0b10000000,
            [1.0, 0.0, 0.0, 0.0],
            0.0,
            0.0,
            0.0,
            float(thrust),
        )

    def _mavlink_loop(self):
        while self._running and self._sim_conn:
            try:
                msg = self._sim_conn.recv_match(blocking=False)
                if msg is None:
                    time.sleep(0.001)
                    continue

                if msg.get_type() == "HEARTBEAT":
                    mode = getattr(msg, "custom_mode", None)
                    if mode != self._last_mode:
                        self._last_mode = mode
                        print(f"[DroneInterface] Heartbeat custom_mode={mode} "
                              f"base_mode={getattr(msg, 'base_mode', None)} "
                              f"autopilot={getattr(msg, 'autopilot', None)} "
                              f"system_status={getattr(msg, 'system_status', None)}",
                              flush=True)
                elif msg.get_type() == "HIGHRES_IMU":
                    with self._lock:
                        self._latest_imu = {
                            "accel": (msg.xacc, msg.yacc, msg.zacc),
                            "gyro": (msg.xgyro, msg.ygyro, msg.zgyro),
                        }
                elif msg.get_type() == "COMMAND_ACK":
                    with self._lock:
                        self._latest_ack = {
                            "command": msg.command,
                            "result": msg.result,
                            "t": time.time(),
                        }
                elif msg.get_type() == "ENCAPSULATED_DATA":
                    raw = bytes(msg.data)
                    if len(raw) > 1 and raw[0] == 1:
                        try:
                            _, sim_boot, start_boot, finish_ns, gate_idx, _ = struct.unpack_from("<BQqqIq", raw)
                            with self._lock:
                                self._latest_race_status = {
                                    "sim_boot_time_ms": int(sim_boot),
                                    "race_start_boot_time_ms": int(start_boot),
                                    "race_finish_time_ns": int(finish_ns),
                                    "active_gate_index": int(gate_idx),
                                }
                        except Exception:
                            pass
            except Exception:
                time.sleep(0.01)

    def _vision_loop(self):
        import socket
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("0.0.0.0", 5600))
        sock.settimeout(0.5)

        header_format = "<IHHIIQ"
        header_sz = struct.calcsize(header_format)

        while self._running:
            try:
                packet, _ = sock.recvfrom(65536)
                if len(packet) < header_sz:
                    continue

                frame_id, chunk_id, total_chunks, jpeg_size, payload_size, sim_time_ns = \
                    struct.unpack(header_format, packet[:header_sz])

                if frame_id not in self._vision_chunks:
                    self._vision_chunks[frame_id] = {}
                    self._expected_chunks[frame_id] = total_chunks
                    self._chunk_first_seen[frame_id] = time.time()

                # Evict partial frames that will never complete (dropped UDP
                # chunks). Without this the dicts grow without bound for the
                # whole 8-minute run.
                if len(self._vision_chunks) > 8:
                    cutoff = time.time() - 1.0
                    for stale in [k for k, t0 in self._chunk_first_seen.items()
                                  if t0 < cutoff]:
                        self._vision_chunks.pop(stale, None)
                        self._expected_chunks.pop(stale, None)
                        self._chunk_first_seen.pop(stale, None)

                self._vision_chunks[frame_id][chunk_id] = packet[header_sz:]

                if len(self._vision_chunks[frame_id]) == total_chunks:
                    jpeg_bytes = b"".join(self._vision_chunks[frame_id][i] for i in range(total_chunks))
                    img = cv2.imdecode(np.frombuffer(jpeg_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)

                    if img is not None:
                        with self._lock:
                            self._latest_image = img
                            self._image_seq += 1

                    self._vision_chunks.pop(frame_id, None)
                    self._expected_chunks.pop(frame_id, None)
                    self._chunk_first_seen.pop(frame_id, None)

            except socket.timeout:
                continue
            except Exception:
                time.sleep(0.01)

        sock.close()
