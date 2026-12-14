"""
sim/visualize_balance.py
================================================================================
Real-Time Interactive 3D MuJoCo Visualizer & Keyboard Teleop for SBR
================================================================================
Controls:
  [W] : Drive Forward (+0.25 m/s)
  [S] : Drive Backward (-0.25 m/s)
  [A] : Steer Left
  [D] : Steer Right
  [X] : Stop / Brake & Hold Position
  [P] : Apply Dynamic Push Impulse (+0.10 N·s)
  [R] : Reset Robot State
  [Q] : Quit Simulation
  
Mouse Controls in 3D Viewer:
  • Left-Click + Drag       : Orbit Camera
  • Right-Click + Drag      : Pan Camera
  • Scroll Wheel            : Zoom
  • Ctrl + Right-Click Drag : Grab & Push robot with 3D mouse spring!
================================================================================
"""

import os
import sys
import select
import termios
import tty
import time
import numpy as np
import mujoco
import mujoco.viewer

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from actuator_dynamics import DCMotorModel
from sensor_pipeline import IMUSensorModel, EncoderModel, AttitudeEstimator

MODEL_XML_PATH = os.path.join(SCRIPT_DIR, "robot_sbr.xml")


class NonBlockingKeyboard:
    """Captures single keypresses from the terminal without blocking execution."""
    def __init__(self):
        self.old_settings = termios.tcgetattr(sys.stdin)

    def start(self):
        tty.setcbreak(sys.stdin.fileno())

    def get_key(self):
        rlist, _, _ = select.select([sys.stdin], [], [], 0.0)
        if rlist:
            return sys.stdin.read(1)
        return None

    def stop(self):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)


def main():
    print("=" * 80)
    print("LAUNCHING INTERACTIVE 3D MUJOCO TELEOPERATION SUITE")
    print("=" * 80)
    print("Keyboard Driving Controls (Type keys in terminal):")
    print("  [W] : Drive Forward  |  [S] : Drive Backward")
    print("  [A] : Turn Left      |  [D] : Turn Right")
    print("  [X] : Stop / Hold    |  [P] : Dynamic Impulse Push")
    print("  [R] : Reset Upright  |  [Q] : Quit Simulation")
    print("=" * 80)

    # 1. Load MuJoCo Model
    model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
    data = mujoco.MjData(model)

    # 2. Instantiate Hardware Models
    motor = DCMotorModel(v_batt_nom=12.0)
    imu = IMUSensorModel(dt=0.002, seed=42)
    enc_l = EncoderModel(cpr=1022.4, dt=0.002, vel_filter_alpha=0.30)
    enc_r = EncoderModel(cpr=1022.4, dt=0.002, vel_filter_alpha=0.30)
    estimator = AttitudeEstimator(dt=0.002, alpha=0.985)

    # Master Discrete LQR Feedback Gains: u = -K * x
    K = np.array([-2.499878, -2.288220, -3.565860, -0.457813])
    R_w = 0.0335
    track_width = 0.1450
    max_traction_tau = 0.36  # Total ground traction limit (Nm)

    # Physics timing
    dt_physics = model.opt.timestep
    dt_control = 0.0020
    substeps = int(np.round(dt_control / dt_physics))

    # Teleoperation Targets
    target_vel = 0.0       # Target linear speed [m/s]
    target_yaw_rate = 0.0  # Target turning speed [rad/s]
    target_pos = 0.0       # Accumulated position setpoint [m]

    def reset_robot():
        nonlocal target_vel, target_yaw_rate, target_pos
        target_vel = 0.0
        target_yaw_rate = 0.0
        target_pos = 0.0

        mujoco.mj_resetData(model, data)
        init_pitch_rad = np.radians(0.0)
        data.qpos[0] = 0.0
        data.qpos[2] = R_w + 0.065917
        data.qpos[3] = 1.0
        mujoco.mj_forward(model, data)

        estimator.pitch_est = 0.0
        init_accel = data.sensordata[3:6]
        imu.calibrate_boot_bias(num_samples=200, init_accel=init_accel)

    reset_robot()

    kb = NonBlockingKeyboard()
    kb.start()

    # Dynamic impulse state
    impulse_steps_remaining = 0
    impulse_force = 0.0

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer.cam.distance = 0.95
            viewer.cam.elevation = -15.0
            viewer.cam.azimuth = 135.0

            step_counter = 0

            while viewer.is_running():
                step_start = time.perf_counter()

                # --- 1. Process Keyboard Teleoperation Input ---
                key = kb.get_key()
                if key:
                    key = key.lower()
                    if key == "w":
                        target_vel = min(target_vel + 0.10, 0.40)
                    elif key == "s":
                        target_vel = max(target_vel - 0.10, -0.40)
                    elif key == "a":
                        target_yaw_rate = min(target_yaw_rate + 0.50, 2.0)
                    elif key == "d":
                        target_yaw_rate = max(target_yaw_rate - 0.50, -2.0)
                    elif key == "x" or key == " ":
                        target_vel = 0.0
                        target_yaw_rate = 0.0
                        # Lock current position as reference
                        target_pos = cart_pos if "cart_pos" in locals() else 0.0
                    elif key == "p":
                        print(" >> [IMPULSE] Applying +2.0 N push disturbance!")
                        impulse_force = 2.0
                        impulse_steps_remaining = 25  # 25 steps * 2ms = 50 ms
                    elif key == "r":
                        print(" >> [RESET] Resetting robot to upright balance.")
                        reset_robot()
                    elif key == "q":
                        print(" >> Exiting simulation...")
                        break

                # Decay yaw rate smoothly when turning key released
                if abs(target_yaw_rate) > 0.05:
                    target_yaw_rate *= 0.98
                else:
                    target_yaw_rate = 0.0

                # --- 2. Sensor Pipeline Update (500 Hz) ---
                l_pos = data.qpos[7]
                r_pos = data.qpos[8]
                l_vel = data.qvel[6]
                r_vel = data.qvel[7]

                raw_gyro = data.sensordata[0:3]
                raw_accel = data.sensordata[3:6]
                acc_cal, gyro_cal = imu.update(raw_accel, raw_gyro)
                est_pitch = estimator.update(acc_cal, gyro_cal)
                est_pitch_rate = gyro_cal[1]
                meas_yaw_rate = gyro_cal[2]

                q_pos_l, q_vel_l = enc_l.update(l_pos)
                q_pos_r, q_vel_r = enc_r.update(r_pos)
                avg_wheel_angle = 0.5 * (q_pos_l + q_pos_r)
                avg_wheel_vel = 0.5 * (q_vel_l + q_vel_r)

                cart_pos = R_w * (avg_wheel_angle + est_pitch)
                cart_vel = R_w * (avg_wheel_vel + est_pitch_rate)

                # Integrate target position when moving
                target_pos += target_vel * dt_control

                # --- 3. Closed-Loop LQR & Steering Control ---
                if abs(est_pitch) > np.radians(35.0):
                    # Cut power if fallen
                    tau_act_l, tau_act_r = 0.0, 0.0
                else:
                    # Balance error state: [pos_err, vel_err, pitch_err, pitch_rate_err]
                    pos_err = cart_pos - target_pos
                    vel_err = cart_vel - target_vel
                    pitch_err = est_pitch
                    pitch_rate_err = est_pitch_rate

                    error_state = np.array([pos_err, vel_err, pitch_err, pitch_rate_err])
                    tau_balance = -float(np.dot(K, error_state))
                    tau_balance = np.clip(tau_balance, -max_traction_tau, max_traction_tau)

                    # Differential Steering Yaw Control (PD on yaw rate)
                    k_yaw = 0.04
                    yaw_rate_err = meas_yaw_rate - target_yaw_rate
                    tau_steer = -k_yaw * yaw_rate_err

                    # Combine balance + steering
                    tau_l_cmd = (tau_balance / 2.0) - tau_steer
                    tau_r_cmd = (tau_balance / 2.0) + tau_steer

                    # Motor Feedforward + Dynamic Drive
                    v_cmd_l = motor.torque_to_voltage_feedforward(tau_l_cmd, q_vel_l)
                    v_cmd_r = motor.torque_to_voltage_feedforward(tau_r_cmd, q_vel_r)

                    tau_act_l, _ = motor.forward_step(v_cmd_l, l_vel)
                    tau_act_r, _ = motor.forward_step(v_cmd_r, r_vel)

                data.ctrl[0] = tau_act_l
                data.ctrl[1] = tau_act_r

                # --- 4. Physics Substepping with External Disturbance ---
                for _ in range(substeps):
                    if impulse_steps_remaining > 0:
                        data.xfrc_applied[model.body("chassis").id, 0] = impulse_force
                    else:
                        data.xfrc_applied[model.body("chassis").id, 0] = 0.0

                    mujoco.mj_step(model, data)

                if impulse_steps_remaining > 0:
                    impulse_steps_remaining -= 1

                # --- 5. Smooth Camera Tracking ---
                viewer.cam.lookat[0] = data.qpos[0]
                viewer.cam.lookat[1] = data.qpos[1]
                viewer.cam.lookat[2] = data.qpos[2]
                viewer.sync()

                # --- 6. Telemetry Display (every 100 ms) ---
                if step_counter % 50 == 0:
                    qw, qx, qy, qz = data.qpos[3], data.qpos[4], data.qpos[5], data.qpos[6]
                    true_pitch = np.arcsin(np.clip(2.0 * (qw * qy - qz * qx), -1.0, 1.0))
                    print(
                        f"\rCmd Vel: {target_vel:+4.2f} m/s | "
                        f"Actual Vel: {cart_vel:+5.2f} m/s | "
                        f"Pitch: {np.degrees(true_pitch):+5.2f}° | "
                        f"Pos: {cart_pos*1000:+6.1f} mm | "
                        f"Yaw Rate: {np.degrees(meas_yaw_rate):+5.1f}°/s",
                        end="",
                        flush=True,
                    )

                step_counter += 1

                # Lock to 1x real-time speed
                elapsed = time.perf_counter() - step_start
                sleep_time = dt_control - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)

    finally:
        kb.stop()
        print("\n\nInteractive Teleoperation session closed cleanly.")


if __name__ == "__main__":
    main()