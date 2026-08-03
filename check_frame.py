#!/usr/bin/env python3
"""
check_frame.py
Standalone camera diagnostic. Grabs ONE frame off the vision UDP stream and
answers the two questions the conformance patch could not answer offline:

  1. Is the stream really 640x360? (config now assumes it)
  2. Are the gates actually ORANGE? The spec drawing in VADR-TS-003 sec 3.7
     shows a BLUE frame with a white aperture, but perception.py thresholds
     orange for gates and cyan (H 85-110) for the guide line. If the gates
     are blue, the line detector may be firing on gate frames instead.

Writes frame.png, mask_orange.png, mask_line.png next to this script.

IMPORTANT: this binds UDP 5600, the same port main.py uses. Stop main.py
before running it, or you will get "address already in use".

    python check_frame.py
"""
import socket
import struct
import sys
import time

import cv2
import numpy as np

HEADER_FMT = "<IHHIIQ"
HEADER_SZ = struct.calcsize(HEADER_FMT)
TIMEOUT_S = 15.0


def grab_one_frame():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", 5600))
    sock.settimeout(1.0)

    chunks, expected = {}, {}
    t0 = time.time()
    print(f"[check] Listening on UDP 5600 (header {HEADER_SZ}B, spec says 24B)...")

    try:
        while time.time() - t0 < TIMEOUT_S:
            try:
                packet, _ = sock.recvfrom(65536)
            except socket.timeout:
                continue
            if len(packet) < HEADER_SZ:
                continue

            frame_id, chunk_id, total, jpeg_size, payload_size, sim_ns = \
                struct.unpack(HEADER_FMT, packet[:HEADER_SZ])

            chunks.setdefault(frame_id, {})[chunk_id] = packet[HEADER_SZ:]
            expected[frame_id] = total

            if len(chunks[frame_id]) == total:
                blob = b"".join(chunks[frame_id][i] for i in range(total))
                img = cv2.imdecode(np.frombuffer(blob, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    print(f"[check] frame_id={frame_id} chunks={total} "
                          f"jpeg_size={jpeg_size}B sim_time_ns={sim_ns}")
                    return img
    finally:
        sock.close()
    return None


def hue_report(hsv, name, lo, hi):
    mask = cv2.inRange(hsv, np.array(lo), np.array(hi))
    n = int(cv2.countNonZero(mask))
    pct = 100.0 * n / mask.size
    print(f"  {name:<14} H{lo[0]}-{hi[0]:<4} -> {n:>7} px ({pct:5.2f}% of frame)")
    return mask, n


def main():
    img = grab_one_frame()
    if img is None:
        print("[check] No complete frame in "
              f"{TIMEOUT_S:.0f}s. Is the sim running and the race loaded? "
              "Is main.py still holding port 5600?")
        sys.exit(1)

    h, w = img.shape[:2]
    print(f"\n[check] RESOLUTION: {w} x {h}")
    if (w, h) == (640, 360):
        print("  -> matches spec sec 3.8. config.py intrinsics are correct.")
    else:
        print(f"  -> MISMATCH. config.py assumes 640x360 and sets cx=320, cy=180.")
        print(f"     For {w}x{h}, cx should be {w/2:.0f} and cy should be {h/2:.0f},")
        print(f"     and fx=fy should be {w/2:.0f} if HFoV is really 90 degrees.")

    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    print("\n[check] COLOUR THRESHOLDS (current perception.py values):")
    mask_orange, n_orange = hue_report(hsv, "gate (orange)", [5, 100, 100], [25, 255, 255])
    mask_line, n_line = hue_report(hsv, "line (cyan)", [85, 60, 140], [110, 255, 255])

    print("\n[check] Broad hue sweep, to find what is ACTUALLY in view:")
    bands = {
        "red/orange": ([0, 80, 80], [25, 255, 255]),
        "yellow":     ([25, 80, 80], [35, 255, 255]),
        "green":      ([35, 80, 80], [85, 255, 255]),
        "cyan/blue":  ([85, 80, 80], [130, 255, 255]),
        "magenta":    ([130, 80, 80], [179, 255, 255]),
    }
    for name, (lo, hi) in bands.items():
        m = cv2.inRange(hsv, np.array(lo), np.array(hi))
        print(f"  {name:<12} {100.0 * cv2.countNonZero(m) / m.size:5.2f}%")

    if n_orange < 200 and n_line > 2000:
        print("\n[check] VERDICT: almost no orange, lots of cyan/blue. The gates are")
        print("  very likely BLUE and your gate detector is finding nothing --")
        print("  swap lower_orange/upper_orange in perception.py for the blue band.")
    elif n_orange > 1000:
        print("\n[check] VERDICT: orange is present. Gate detector thresholds look OK.")

    cv2.imwrite("frame.png", img)
    cv2.imwrite("mask_orange.png", mask_orange)
    cv2.imwrite("mask_line.png", mask_line)
    print("\n[check] Wrote frame.png, mask_orange.png, mask_line.png. "
          "Open them and confirm the masks land on what you expect.")


if __name__ == "__main__":
    main()
