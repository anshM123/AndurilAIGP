#!/usr/bin/env python3
"""
test_reset.py
Isolated check: does the sim actually ACK MAVLINK_CMD_SIM_RESET (31000)
with MAV_RESULT_ACCEPTED? Connects, resets, reports, disconnects.
No arming, no race wait, no flight -- run this before spending a full
launch attempt on it.
"""
import sys
from drone_interface import DroneInterface


def main():
    iface = DroneInterface()
    print("Connecting...")
    if not iface.connect():
        print("FAILED: could not connect. Is the simulator running?")
        sys.exit(1)

    print("Connected. Sending reset...")
    ok = iface.reset_sim()

    print()
    if ok:
        print("RESULT: reset_sim() confirmed ACCEPTED by the sim.")
        print("-> Safe to rely on this call before arm() in main.py.")
    else:
        print("RESULT: reset_sim() was NOT confirmed accepted (see printed reason above).")
        print("-> Do not trust this call yet. If a race start ever gets rejected")
        print("   after a crash, plan on manually restarting the sim process")
        print("   until we find a command this sim actually honors.")

    iface.close()


if __name__ == "__main__":
    main()