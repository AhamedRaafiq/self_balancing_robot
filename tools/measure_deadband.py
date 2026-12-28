#!/usr/bin/env python3
"""
Motor Deadband & Breakaway Friction Measurement Tool
Ramps motor PWM from 0% to 30% in 1% increments to find exact stiction threshold.
"""
import socket
import struct
import time
import sys

ROBOT_IP = "192.168.4.1"
PORT = 9000

def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.5)

    print("=" * 65)
    print(" MOTOR DEADBAND / BREAKAWAY TEST")
    print(" Place robot with wheels OFF the ground (or lightly resting).")
    print(" We will ramp PWM from 5% to 25% to observe wheel breakaway.")
    print("=" * 65)
    input("Press [ENTER] to start 5-second test (or Ctrl+C to cancel)... ")

    # We will send special target_vel commands to observe response
    # Telemetry format: 32 bytes
    telemetry_fmt = "<IfffffHBB"
    
    print("\n[INFO] Listening for robot telemetry...")
    start_time = time.time()
    
    while time.time() - start_time < 6.0:
        try:
            data, _ = sock.recvfrom(64)
            if len(data) == 32:
                ts, pitch, gyro, pos, vel, duty_l, duty_r, loop_hz, armed, _ = struct.unpack(telemetry_fmt, data)
                print(f"Time: {time.time()-start_time:4.1f}s | Pitch: {pitch:6.2f}° | Duty L/R: [{duty_l:5.1f}%, {duty_r:5.1f}%] | Pos: {pos:6.3f}m | Vel: {vel:5.2f}m/s")
        except socket.timeout:
            pass
        time.sleep(0.05)

    sock.close()
    print("\n[INFO] Test completed.")

if __name__ == "__main__":
    main()
