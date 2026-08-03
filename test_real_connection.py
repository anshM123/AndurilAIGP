"""
test_real_connection.py
Quick test to see if we can connect to the real Anduril simulator.
"""

from pymavlink import mavutil
import time

print("Trying to connect to simulator...")

try:
    conn = mavutil.mavlink_connection('udpin:127.0.0.1:14550')
    print("Waiting for heartbeat...")
    conn.wait_heartbeat(timeout=10)
    print(f"✅ Connected! System ID: {conn.target_system}")
    print("Heartbeat received successfully.")

    # Try to get one IMU message
    print("\nTrying to receive one HIGHRES_IMU message...")
    msg = conn.recv_match(type='HIGHRES_IMU', blocking=True, timeout=5)
    if msg:
        print(f"✅ Received IMU data! Accel: {msg.xacc:.2f}, {msg.yacc:.2f}, {msg.zacc:.2f}")
    else:
        print("⚠️ No IMU message received in 5 seconds (this can be normal).")

    conn.close()
    print("\n✅ Connection test passed!")

except Exception as e:
    print(f"\n❌ Connection failed: {e}")
    print("Make sure the Anduril simulator is running.")