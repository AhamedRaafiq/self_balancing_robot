"""
sim/diagnose_physics.py
================================================================================
Physics, Sign Convention, and Closed-Loop LQR Diagnostic Suite for SBR
================================================================================
"""

import os
import sys
import numpy as np
import mujoco

from actuator_dynamics import DCMotorModel
from sensor_pipeline import IMUSensorModel, EncoderModel, AttitudeEstimator

MODEL_XML_PATH = os.path.join(os.path.dirname(__file__), "robot_sbr.xml")


def test_open_loop_signs():
    print("=" * 75)
    print("TEST 1: OPEN-LOOP VOLTAGE & COORDINATE SIGN CHECK")
    print("=" * 75)

    model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
    data = mujoco.MjData(model)
    motor = DCMotorModel(v_batt_nom=12.0)

    mujoco.mj_resetData(model, data)
    data.qpos[2] = 0.099417
    data.qpos[3] = 1.0
    mujoco.mj_forward(model, data)

    v_test = 3.0
    print(f"Applying constant +{v_test:.1f} V to both motors for 100 ms...")

    for _ in range(50):
        w_l = data.qvel[6]
        w_r = data.qvel[7]
        tau_l, _ = motor.forward_step(v_test, w_l)
        tau_r, _ = motor.forward_step(v_test, w_r)
        data.ctrl[0] = tau_l
        data.ctrl[1] = tau_r
        mujoco.mj_step(model, data)

    x_pos = data.qpos[0]
    l_pos = data.qpos[7]
    r_pos = data.qpos[8]
    qw, qy = data.qpos[3], data.qpos[5]
    pitch_deg = np.degrees(np.arcsin(np.clip(2.0 * (qw * qy), -1.0, 1.0)))

    print(f"  -> Cart Linear Position X : {x_pos * 1000:+.2f} mm  (Expected: POSITIVE)")
    print(f"  -> Left Wheel Joint Pos   : {l_pos:+.3f} rad (Expected: POSITIVE)")
    print(f"  -> Right Wheel Joint Pos  : {r_pos:+.3f} rad (Expected: POSITIVE)")
    print(f"  -> Body Pitch Tilt        : {pitch_deg:+.3f} deg (Expected: NEGATIVE / backward lean)")

    correct_x = x_pos > 0.0
    correct_wheels = (l_pos > 0.0) and (r_pos > 0.0)
    correct_pitch = pitch_deg < 0.0

    if correct_x and correct_wheels and correct_pitch:
        print("[PASS] Actuator torque and coordinate frame signs are 100% CONSISTENT.\n")
    else:
        print("[FAIL] Sign mismatch detected! Check joint axes or torque signs.\n")


def test_closed_loop_recovery():
    print("=" * 75)
    print("TEST 2: CLOSED-LOOP +5 DEG PUSH RECOVERY (2.0 SECONDS)")
    print("=" * 75)

    model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
    data = mujoco.MjData(model)

    # Initialize at +5 degrees pitch tilt
    mujoco.mj_resetData(model, data)
    init_pitch_rad = np.radians(5.0)
    data.qpos[2] = 0.0335 + 0.065917 * np.cos(init_pitch_rad)
    data.qpos[0] = -0.065917 * np.sin(init_pitch_rad)
    data.qpos[3] = np.cos(init_pitch_rad / 2.0)
    data.qpos[5] = np.sin(init_pitch_rad / 2.0)
    mujoco.mj_forward(model, data)

    imu = IMUSensorModel(dt=0.002, seed=42)
    init_accel = data.sensordata[3:6]
    imu.calibrate_boot_bias(num_samples=200, init_accel=init_accel)

    enc_l = EncoderModel(cpr=1022.4, dt=0.002, vel_filter_alpha=0.30)
    enc_r = EncoderModel(cpr=1022.4, dt=0.002, vel_filter_alpha=0.30)
    estimator = AttitudeEstimator(dt=0.002, alpha=0.985)
    estimator.pitch_est = init_pitch_rad

    motor = DCMotorModel(v_batt_nom=12.0)

    # Discrete LQR Gains: u = -K x
    K = np.array([-2.499878, -2.288220, -3.565860, -0.457813])
    R_w = 0.0335

    print(f"{'Time [s]':>8} | {'True Pitch':>11} | {'Est Pitch':>11} | {'Pos [mm]':>9} | {'V_cmd [V]':>9} | {'Tau [Nm]':>9}")
    print("-" * 75)

    recovered = False
    for step in range(1000):  # 1000 steps @ 2ms = 2.0 seconds
        t = step * 0.002

        # 1. Ground truth state from MuJoCo
        qw, qx, qy, qz = data.qpos[3], data.qpos[4], data.qpos[5], data.qpos[6]
        true_pitch = np.arcsin(np.clip(2.0 * (qw * qy - qz * qx), -1.0, 1.0))

        if abs(true_pitch) > np.radians(45.0):
            print(f"[{t:6.3f}s] Robot fell over! Pitch = {np.degrees(true_pitch):.1f} deg")
            break

        l_pos, r_pos = data.qpos[7], data.qpos[8]
        l_vel, r_vel = data.qvel[6], data.qvel[7]

        # 2. Sensor pipeline simulation
        raw_gyro = data.sensordata[0:3]
        raw_accel = data.sensordata[3:6]
        acc_cal, gyro_cal = imu.update(raw_accel, raw_gyro)
        est_pitch = estimator.update(acc_cal, gyro_cal)
        est_pitch_rate = gyro_cal[1]

        # Encoders
        q_pos_l, q_vel_l = enc_l.update(l_pos)
        q_pos_r, q_vel_r = enc_r.update(r_pos)
        avg_wheel_angle = 0.5 * (q_pos_l + q_pos_r)
        avg_wheel_vel = 0.5 * (q_vel_l + q_vel_r)

        # Contact point kinematics
        cart_pos = R_w * (avg_wheel_angle + est_pitch)
        cart_vel = R_w * (avg_wheel_vel + est_pitch_rate)

        # 3. LQR Control: u = -K x
        state = np.array([cart_pos, cart_vel, est_pitch, est_pitch_rate])
        tau_cmd_total = float(-np.dot(K, state))

        # Clamp total torque to ground traction envelope
        tau_cmd_total = np.clip(tau_cmd_total, -0.36, 0.36)
        tau_cmd_each = tau_cmd_total / 2.0

        # Feedforward voltage calculation
        v_cmd_l = motor.torque_to_voltage_feedforward(tau_cmd_each, l_vel)
        v_cmd_r = motor.torque_to_voltage_feedforward(tau_cmd_each, r_vel)

        tau_act_l, i_l = motor.forward_step(v_cmd_l, l_vel)
        tau_act_r, i_r = motor.forward_step(v_cmd_r, r_vel)

        data.ctrl[0] = tau_act_l
        data.ctrl[1] = tau_act_r

        mujoco.mj_step(model, data)

        if step % 100 == 0 or step == 999:
            print(f"{t:8.3f} | {np.degrees(true_pitch):10.3f}° | {np.degrees(est_pitch):10.3f}° | {cart_pos*1000:8.1f} | {v_cmd_l:8.2f} | {(tau_act_l + tau_act_r):8.4f}")

    if abs(true_pitch) < np.radians(1.0) and abs(cart_pos) < 0.15:
        print("\n[SUCCESS] Robot stabilized upright with pitch < 1.0 deg and translation < 150 mm!")
        recovered = True
    else:
        print(f"\n[INFO] Final Pitch: {np.degrees(true_pitch):.2f} deg, Final Pos: {cart_pos*1000:.1f} mm")

    return recovered


if __name__ == "__main__":
    test_open_loop_signs()
    test_closed_loop_recovery()