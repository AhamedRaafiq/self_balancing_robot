import socket
import struct
import sys

# Format: < (little-endian)
# I: timestamp_ms (uint32, 4B)
# f: pitch_deg (float, 4B)
# f: gyro_dps (float, 4B)
# f: pos_m (float, 4B)
# f: vel_mps (float, 4B)
# f: duty_left (float, 4B)
# f: duty_right (float, 4B)
# H: loop_hz (uint16, 2B)
# B: armed (uint8, 1B)
# B: reserved (uint8, 1B)
# Total = 32 bytes
PACKET_FMT = "<I6fHBB"
PACKET_SIZE = struct.calcsize(PACKET_FMT)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(("0.0.0.0", 9000))

print("=" * 68)
print("   Self-Balancing Robot: Live Wireless Telemetry (50 Hz)")
print("=" * 68)
print(f"{'Time(s)':>8} | {'Pitch(deg)':>10} | {'Gyro(dps)':>10} | {'Pos(m)':>8} | {'Loop Hz':>8} | {'Armed':>6}")
print("-" * 68)

try:
    while True:
        data, addr = sock.recvfrom(128)
        if len(data) == PACKET_SIZE:
            ts, pitch, gyro, pos, vel, dl, dr, hz, armed, _ = struct.unpack(PACKET_FMT, data)
            armed_str = "YES" if armed else "NO"
            print(f"{ts/1000.0:8.2f} | {pitch:10.2f} | {gyro:10.2f} | {pos:8.2f} | {hz:8d} | {armed_str:>6}", flush=True)
except KeyboardInterrupt:
    print("\nListener stopped.")
finally:
    sock.close()
