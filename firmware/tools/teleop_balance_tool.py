import socket
import struct
import sys
import time
import threading
import select
import termios
import tty

# Telemetry packet: 32 bytes (<I6fHBB)
TELEM_FMT = "<I6fHBB"
TELEM_SIZE = struct.calcsize(TELEM_FMT)

# Command packet: 12 bytes (<ffB3B)
CMD_FMT = "<ffB3B"
CMD_SIZE = struct.calcsize(CMD_FMT)

ROBOT_IP = "192.168.4.1"
ROBOT_PORT = 9000

class TeleopBalanceTool:
    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", ROBOT_PORT))
        self.sock.settimeout(0.1)

        self.running = True
        self.enable_motors = 0
        self.target_vel = 0.0
        self.target_yaw = 0.0

        self.latest_telem = None
        self.last_rx_time = 0.0

    def rx_thread_fn(self):
        while self.running:
            try:
                data, _ = self.sock.recvfrom(128)
                if len(data) == TELEM_SIZE:
                    self.latest_telem = struct.unpack(TELEM_FMT, data)
                    self.last_rx_time = time.time()
            except socket.timeout:
                pass
            except Exception:
                pass

    def tx_thread_fn(self):
        while self.running:
            try:
                pkt = struct.pack(CMD_FMT, self.target_vel, self.target_yaw, self.enable_motors, 0, 0, 0)
                self.sock.sendto(pkt, (ROBOT_IP, ROBOT_PORT))
            except Exception:
                pass
            time.sleep(0.05) # 20 Hz command rate

    def run(self):
        rx_thread = threading.Thread(target=self.rx_thread_fn, daemon=True)
        tx_thread = threading.Thread(target=self.tx_thread_fn, daemon=True)
        rx_thread.start()
        tx_thread.start()

        old_settings = termios.tcgetattr(sys.stdin)
        try:
            tty.setcbreak(sys.stdin.fileno())
            print("\033[2J\033[H", end="") # Clear screen

            while self.running:
                # Check for keyboard input
                r, _, _ = select.select([sys.stdin], [], [], 0.05)
                if r:
                    ch = sys.stdin.read(1)
                    if ch == ' ':
                        self.enable_motors = 1 if self.enable_motors == 0 else 0
                    elif ch == 'd' or ch == 'x':
                        self.enable_motors = 0
                        self.target_vel = 0.0
                        self.target_yaw = 0.0
                    elif ch == 'q' or ord(ch) == 27: # ESC or 'q'
                        self.enable_motors = 0
                        pkt = struct.pack(CMD_FMT, 0.0, 0.0, 0, 0, 0, 0)
                        self.sock.sendto(pkt, (ROBOT_IP, ROBOT_PORT))
                        self.running = False
                        break

                # Render dashboard
                print("\033[H", end="") # Move to top
                print("================================================================")
                print("       SELF-BALANCING ROBOT: WIRELESS CONTROL DASHBOARD        ")
                print("================================================================")

                link_status = "CONNECTED (50 Hz)" if (time.time() - self.last_rx_time) < 0.5 else "DISCONNECTED / WAITING..."
                print(f" Radio Link: {link_status:<30}")

                if self.latest_telem:
                    ts, pitch, gyro, pos, vel, dl, dr, hz, armed, _ = self.latest_telem
                    armed_str = "\033[92mARMED (ACTIVE)\033[0m" if armed else "\033[93mSTANDBY (DISABLED)\033[0m"
                    cmd_str = "\033[92mENABLE REQUESTED\033[0m" if self.enable_motors else "\033[91mDISABLED\033[0m"

                    print(f" Motor Command State : {cmd_str}")
                    print(f" Controller State    : {armed_str}")
                    print("-" * 64)
                    print(f" Loop Frequency      : {hz} Hz (Core 0)")
                    print(f" Pitch Angle         : {pitch:+6.2f} deg  (Arm window: +/-3.0 deg)")
                    print(f" Gyro Rate           : {gyro:+6.2f} dps")
                    print(f" Wheel Position      : {pos:+6.2f} m")
                    print(f" Linear Velocity     : {vel:+6.2f} m/s")
                    print(f" Left Motor Duty     : {dl:+6.1f} %")
                    print(f" Right Motor Duty    : {dr:+6.1f} %")
                else:
                    print("\n Waiting for telemetry packets...\n")

                print("-" * 64)
                print(" CONTROLS:")
                print("   [SPACE] : Toggle Enable/Disable Motors")
                print("   [d] / [x]: Instant Disarm / E-Stop")
                print("   [q] / ESC: Quit & Disarm")
                print("================================================================")

        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
            self.running = False
            self.sock.close()
            print("\nDashboard closed. Motors disarmed.")

if __name__ == "__main__":
    tool = TeleopBalanceTool()
    tool.run()
