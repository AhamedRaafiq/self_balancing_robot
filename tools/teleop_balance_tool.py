#!/usr/bin/env python3
import socket
import struct
import sys
import time
import select
import tty
import termios

# Networking constants
ROBOT_IP = "192.168.4.1"
UDP_PORT = 9000

# Packet Formats
# Telemetry: timestamp(I), pitch(f), gyro(f), pos(f), vel(f), duty_l(f), duty_r(f), loop_hz(H), armed(B), reserved(B) = 32 bytes
TELEM_FORMAT = "<IffffffHBB"
TELEM_SIZE = struct.calcsize(TELEM_FORMAT)

# Command: target_vel(f), target_yaw(f), enable_motors(B), reserved(3s) = 12 bytes
CMD_FORMAT = "<ffB3s"
CMD_SIZE = struct.calcsize(CMD_FORMAT)

def get_key_nonblocking():
    dr, _, _ = select.select([sys.stdin], [], [], 0)
    if dr:
        return sys.stdin.read(1)
    return None

def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", UDP_PORT))
    sock.setblocking(False)

    print("=" * 65)
    print("      SELF-BALANCING ROBOT: WIRELESS TELEOP & DASHBOARD      ")
    print("=" * 65)
    print(f" Connecting to Robot at {ROBOT_IP}:{UDP_PORT} ...")
    print(" Controls:")
    print("   [SPACE] : Toggle Motors Arm / Disarm (Enable)")
    print("   [w / s] : Forward / Backward Speed (+/- 0.05 m/s)")
    print("   [a / d] : Turn Left / Right (+/- 5.0 deg/s)")
    print("   [x]     : Emergency Stop & Disarm")
    print("   [q]     : Quit Tool")
    print("=" * 65)

    enable_motors = 0
    target_vel = 0.0
    target_yaw = 0.0

    last_cmd_time = 0.0
    last_print_time = 0.0

    # Save terminal settings for raw character input
    old_settings = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())

    # Latest telemetry state
    ts = 0
    pitch = 0.0
    gyro = 0.0
    pos = 0.0
    vel = 0.0
    duty_l = 0.0
    duty_r = 0.0
    loop_hz = 0
    armed = 0

    try:
        while True:
            now = time.time()

            # 1. Process Keyboard Input
            k = get_key_nonblocking()
            if k:
                if k == " ":
                    enable_motors = 1 if enable_motors == 0 else 0
                    if enable_motors == 0:
                        target_vel = 0.0
                        target_yaw = 0.0
                elif k == "w":
                    if enable_motors:
                        target_vel = min(target_vel + 0.05, 0.40)
                elif k == "s":
                    if enable_motors:
                        target_vel = max(target_vel - 0.05, -0.40)
                elif k == "a":
                    if enable_motors:
                        target_yaw = max(target_yaw - 5.0, -45.0)
                elif k == "d":
                    if enable_motors:
                        target_yaw = min(target_yaw + 5.0, 45.0)
                elif k == "x":
                    enable_motors = 0
                    target_vel = 0.0
                    target_yaw = 0.0
                elif k == "q" or ord(k) == 27:  # q or ESC
                    enable_motors = 0
                    cmd_pkt = struct.pack(CMD_FORMAT, 0.0, 0.0, 0, b"\x00\x00\x00")
                    sock.sendto(cmd_pkt, (ROBOT_IP, UDP_PORT))
                    break

            # 2. Receive Telemetry Packets (Drain buffer to get freshest)
            while True:
                try:
                    data, addr = sock.recvfrom(64)
                    if len(data) == TELEM_SIZE:
                        ts, pitch, gyro, pos, vel, duty_l, duty_r, loop_hz, armed, _ = struct.unpack(TELEM_FORMAT, data)
                except BlockingIOError:
                    break

            # 3. Send Command Packet at 20 Hz (every 50 ms)
            if now - last_cmd_time >= 0.05:
                cmd_pkt = struct.pack(CMD_FORMAT, target_vel, target_yaw, enable_motors, b"\x00\x00\x00")
                try:
                    sock.sendto(cmd_pkt, (ROBOT_IP, UDP_PORT))
                except Exception:
                    pass
                last_cmd_time = now

            # 4. Display Dashboard at 10 Hz (every 100 ms)
            if now - last_print_time >= 0.10:
                arm_str = "\033[92m[ARMED - ACTIVE]\033[0m" if armed else "\033[93m[DISARMED - SAFE]\033[0m"
                cmd_str = "\033[92mENABLED\033[0m" if enable_motors else "\033[91mDISABLED\033[0m"

                sys.stdout.write(
                    f"\r\033[KCMD:{cmd_str} | Status:{arm_str} | "
                    f"Pitch:{pitch:6.2f}\u00b0 | Gyro:{gyro:6.1f}\u00b0/s | "
                    f"Pos:{pos:6.3f}m | Vel:{vel:5.2f}m/s | "
                    f"Duty L/R:[{duty_l:5.1f}%, {duty_r:5.1f}%] | Loop:{loop_hz}Hz"
                )
                sys.stdout.flush()
                last_print_time = now

            time.sleep(0.01)

    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        # Send safe disarm
        try:
            cmd_pkt = struct.pack(CMD_FORMAT, 0.0, 0.0, 0, b"\x00\x00\x00")
            sock.sendto(cmd_pkt, (ROBOT_IP, UDP_PORT))
        except Exception:
            pass
        sock.close()
        print("\n\n[INFO] Teleoperation tool closed safely.\n")

if __name__ == "__main__":
    main()
