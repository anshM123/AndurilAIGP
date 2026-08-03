"""
recorder.py
-----------
Synchronized data recorder for Phase-1 development and dataset collection.

Records:
  - camera frames (as image files)
  - IMU samples
  - control commands that were sent
  - basic timing / health stats

All data is timestamped so that offline tools can perfectly replay or
align the streams later.
"""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Optional, Dict, Any, List
import csv
import cv2
import numpy as np

from messages import CameraFrame, ImuMeasurement, ControlCommand, now
import config


class DataRecorder:
    def __init__(self, run_name: Optional[str] = None):
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        self.run_name = run_name or f"run_{timestamp}"
        self.root = config.LOG_DIR / self.run_name
        self.root.mkdir(parents=True, exist_ok=True)

        self.img_dir = self.root / "images"
        self.img_dir.mkdir(exist_ok=True)

        # CSV files for high-rate numeric data
        self.imu_path = self.root / "imu.csv"
        self.cmd_path = self.root / "commands.csv"
        self.timing_path = self.root / "timing.csv"
        self.state_path = self.root / "state.csv"
        self.meta_path = self.root / "meta.json"

        self._imu_file = open(self.imu_path, "w", newline="")
        self._cmd_file = open(self.cmd_path, "w", newline="")
        self._timing_file = open(self.timing_path, "w", newline="")

        self._imu_writer = csv.writer(self._imu_file)
        self._cmd_writer = csv.writer(self._cmd_file)
        self._timing_writer = csv.writer(self._timing_file)
        self._state_file = open(self.state_path, "w", newline="")
        self._state_writer = csv.writer(self._state_file)
        self._state_header_written = False

        # headers
        self._imu_writer.writerow(
            ["timestamp", "wx", "wy", "wz", "ax", "ay", "az"]
        )
        self._cmd_writer.writerow(
            ["timestamp", "seq", "roll_rate", "pitch_rate", "yaw_rate", "thrust", "source"]
        )
        self._timing_writer.writerow(
            ["timestamp", "loop_rate_hz", "camera_age_ms", "imu_age_ms",
             "camera_to_command_ms", "dropped_frames"]
        )

        self._frame_count = 0
        self._last_flush = now()
        self._closed = False

        # Write basic metadata
        meta = {
            "run_name": self.run_name,
            "start_time_wall": time.strftime("%Y-%m-%d %H:%M:%S"),
            "image_format": config.RECORD_IMAGE_FORMAT,
        }
        with open(self.meta_path, "w") as f:
            json.dump(meta, f, indent=2)

        print(f"[Recorder] Logging to {self.root}")

    # ------------------------------------------------------------------
    def record_camera(self, frame: CameraFrame) -> None:
        if self._closed:
            return
        self._frame_count += 1
        fname = f"{frame.frame_id:06d}_{frame.timestamp:.6f}.{config.RECORD_IMAGE_FORMAT}"
        path = self.img_dir / fname

        if config.RECORD_IMAGE_FORMAT.lower() in ("jpg", "jpeg"):
            cv2.imwrite(str(path), frame.image,
                        [int(cv2.IMWRITE_JPEG_QUALITY), config.RECORD_IMAGE_QUALITY])
        else:
            cv2.imwrite(str(path), frame.image)

    def record_imu(self, imu: ImuMeasurement) -> None:
        if self._closed:
            return
        self._imu_writer.writerow([
            f"{imu.timestamp:.6f}",
            f"{imu.angular_velocity[0]:.6f}",
            f"{imu.angular_velocity[1]:.6f}",
            f"{imu.angular_velocity[2]:.6f}",
            f"{imu.linear_acceleration[0]:.6f}",
            f"{imu.linear_acceleration[1]:.6f}",
            f"{imu.linear_acceleration[2]:.6f}",
        ])

    def record_command(self, cmd: ControlCommand) -> None:
        if self._closed:
            return
        self._cmd_writer.writerow([
            f"{cmd.timestamp:.6f}",
            cmd.sequence,
            f"{cmd.body_rates[0]:.6f}",
            f"{cmd.body_rates[1]:.6f}",
            f"{cmd.body_rates[2]:.6f}",
            f"{cmd.thrust:.6f}",
            cmd.source,
        ])

    def record_timing(self, stats: Dict[str, Any]) -> None:
        if self._closed:
            return
        self._timing_writer.writerow([
            f"{now():.6f}",
            f"{stats.get('loop_rate_hz', 0):.2f}",
            f"{stats.get('camera_age_ms', 0):.2f}",
            f"{stats.get('imu_age_ms', 0):.2f}",
            f"{stats.get('camera_to_command_ms', 0):.2f}",
            stats.get('dropped_frames', 0),
        ])

    STATE_FIELDS = [
        "roll_source", "state_lat", "state_vert", "state_rng",
        "target_bank", "meas_pitch", "target_pitch_angle",
        "primary_line_hits", "sec_line_hits",
        "state_vlat", "state_vvert", "state_vrng", "state_healthy",
        "est_bank", "att_valid", "a_up", "vert_err", "predicted_lat",
        "ttg", "ttg_v", "line_offset", "line_term", "thrust_trim",
        "vert_damp", "vert_corr", "target_speed", "v_gate", "roll_limit",
        "turn_severity", "setpoint_lat", "lat_err",
    ]

    def record_state(self, t: float, rd: dict, cmd) -> None:
        """Dump the controller's internal state every tick.

        This did not exist, and record_timing() was never called from main.py
        either -- timing.csv came out header-only on every run. Which meant the
        only way to find out what the estimator believed was to reconstruct it
        from imu.csv. Now it is just a column.
        """
        if self._closed:
            return
        if not self._state_header_written:
            self._state_writer.writerow(
                ["timestamp", "thrust", "roll_rate", "pitch_rate", "yaw_rate"]
                + self.STATE_FIELDS)
            self._state_header_written = True
        row = [f"{t:.6f}", f"{cmd.thrust:.4f}",
               f"{cmd.body_rates[0]:.4f}", f"{cmd.body_rates[1]:.4f}",
               f"{cmd.body_rates[2]:.4f}"]
        for k in self.STATE_FIELDS:
            v = rd.get(k)
            row.append("" if v is None else (f"{v:.4f}" if isinstance(v, float) else v))
        self._state_writer.writerow(row)

    def maybe_flush(self) -> None:
        """Flush file buffers periodically so data is not lost on crash."""
        if now() - self._last_flush > config.RECORDER_FLUSH_INTERVAL_S:
            self._imu_file.flush()
            self._cmd_file.flush()
            self._timing_file.flush()
            self._state_file.flush()
            self._last_flush = now()

    def close(self) -> None:
        if self._closed:
            return
        self._imu_file.close()
        self._cmd_file.close()
        self._timing_file.close()
        self._state_file.close()
        self._closed = True
        print(f"[Recorder] Closed.  {self._frame_count} frames saved to {self.root}")
