#!/usr/bin/env python3
import socket
import struct
import time
import sys

# Format: < (little-endian), I (uint32), 6x f (float), H (uint16), 2x B (uint8) = 32 bytes
TELEMETRY_PKT_FMT = "<IffffffHBB"
PKT_SIZE = struct.calcsize(TELEMETRY_PKT_FMT)

UDP_IP = "0.0.0.0"
UDP_PORT = 9000

def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.bind((UDP_IP, UDP_PORT))

    print(f"================================================================")
    print(f" ESP32-S3 Wireless Telemetry Listener (Listening on port {UDP_PORT})")
    print(f"================================================================")
    print(f" Expected Packet Size: {PKT_SIZE} bytes")
    print(f" Waiting for live UDP packets from robot (192.168.4.1)...\n")
    print(f"{'Time (ms)':>10} | {'Pitch (deg)':>11} | {'Gyro (dps)':>10} | {'Pos (m)':>8} | {'Vel (m/s)':>9} | {'Duty L/R (%)':>14} | {'Loop Hz':>8} | {'Armed':>5}")
    print("-" * 95)

    pkt_count = 0
    start_time = time.time()

    try:
        while True:
            data, addr = sock.recvfrom(128)
            if len(data) == PKT_SIZE:
                pkt_count += 1
                (timestamp_ms, pitch_deg, gyro_dps, pos_m, vel_mps,
                 duty_l, duty_r, loop_hz, armed, _) = struct.unpack(TELEMETRY_PKT_FMT, data)

                duty_str = f"{duty_l:+5.1f} / {duty_r:+5.1f}"
                armed_str = "YES" if armed else "NO"

                # Print every packet or throttle if needed (here we print real-time)
                print(f"{timestamp_ms:10d} | {pitch_deg:+11.2f} | {gyro_dps:+10.1f} | {pos_m:+8.3f} | {vel_mps:+9.2f} | {duty_str:>14} | {loop_hz:8d} | {armed_str:>5}")
            else:
                print(f"Received malformed packet from {addr}: {len(data)} bytes (expected {PKT_SIZE})")

    except KeyboardInterrupt:
        elapsed = time.time() - start_time
        rate = pkt_count / elapsed if elapsed > 0 else 0
        print("\n" + "=" * 95)
        print(f" Stopped. Received {pkt_count} packets in {elapsed:.2f} s ({rate:.1f} Hz telemetry rate)")
        print("=" * 95)

if __name__ == "__main__":
    main()
