#!/usr/bin/env python3
"""
Autonomous Self-Balancing Robot - Phase 2 / Milestone 2.3
Master Closed-Loop Multi-Rate Simulation Runner
Author: Ahamed Raafiq
"""

import os
import sys
import numpy as np
import mujoco

from actuator_dynamics import DCMotorModel
from sensor_pipeline import IMUSensorModel, EncoderModel, AttitudeComplementaryFilter

XML_PATH = os.path.expanduser("~/self_balancing_robot/sim/robot_sbr.xml")

class SBRSimulation:
    def __init__(self, xml_path=XML_PATH, dt_physics=0.0002, dt_control=0.002, V_battery=12.0):
        self.xml_path = xml_path
        self.model = mujoco.MjModel.from_xml_path(self.xml_path)
        self.data = mujoco.MjData(self.model)

        self.dt_physics = dt_physics
        self.dt_control = dt_control
        self.n_substeps = int(round(self.dt_control / self.dt_physics))
        self.model.opt.timestep = self.dt_physics

        self.V_battery = float(V_battery)
        self.R_w = 0.0335
        self.l_cog = 0.065917

        # Physical Actuator Models (Left & Right)
        self.motor_left = DCMotorModel()
        self.motor_right = DCMotorModel()

        # Synthetic Sensors & Estimator
        self.imu = IMUSensorModel(dt_control=self.dt_control)
        self.encoder_left = EncoderModel(cpr=1022.4, dt_control=self.dt_control)
        self.encoder_right = EncoderModel(cpr=1022.4, dt_control=self.dt_control)
        self.att_filter = AttitudeComplementaryFilter(alpha=0.985, dt=self.dt_control)

        # Discrete LQR Gains (Ts = 2.0 ms, Bryson's Rule)
        self.K_x = -2.499878
        self.K_x_dot = -2.288220
        self.K_theta = -3.565860
        self.K_theta_dot = -0.457813

        # Safety & State Limits
        self.max_tilt_cutoff_rad = np.radians(35.0)

    def reset(self, initial_pitch_deg=0.0, initial_x=0.0):
        """Reset robot state to specified initial pose."""
        mujoco.mj_resetData(self.model, self.data)

        th_rad = np.radians(initial_pitch_deg)
        half_th = th_rad / 2.0

        # Exact CoG positioning to prevent ground contact shock
        x_cog = initial_x + self.l_cog * np.sin(th_rad)
        z_cog = self.R_w + self.l_cog * np.cos(th_rad)

        self.data.qpos[0:3] = [x_cog, 0.0, z_cog]
        self.data.qpos[3:7] = [np.cos(half_th), 0.0, np.sin(half_th), 0.0]
        self.data.qpos[7:] = 0.0
        self.data.qvel[:] = 0.0
        self.data.ctrl[:] = 0.0

        # Reset estimators & calibrate boot bias
        self.imu.calibrate_boot_bias()
        self.att_filter.estimated_pitch = th_rad
        self.encoder_left.prev_ticks = 0
        self.encoder_right.prev_ticks = 0

        mujoco.mj_forward(self.model, self.data)

    def get_ground_truth_pitch(self):
        """Extract exact ground-truth pitch angle (rad) from quaternion."""
        w, x, y, z = self.data.qpos[3:7]
        sin_p = 2.0 * (w * y - z * x)
        sin_p = np.clip(sin_p, -1.0, 1.0)
        return float(np.arcsin(sin_p))

    def step_control(self, use_sensor_noise=True):
        """Execute 1 Control Step (Ts = 2.0 ms) across N physics substeps."""
        true_pitch = self.get_ground_truth_pitch()
        true_pitch_rate = float(self.data.qvel[4])
        true_phi_l = float(self.data.qpos[7])
        true_phi_r = float(self.data.qpos[8])
        true_w_l = float(self.data.qvel[6])
        true_w_r = float(self.data.qvel[7])

        acc_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_accel")
        true_acc_x = float(self.data.sensordata[self.model.sensor_adr[acc_id] + 0])
        true_acc_z = float(self.data.sensordata[self.model.sensor_adr[acc_id] + 2])

        if use_sensor_noise:
            filt_gyro, noisy_ax, noisy_az = self.imu.update(true_pitch_rate, true_acc_x, true_acc_z)
            est_pitch = self.att_filter.update(filt_gyro, noisy_ax, noisy_az)
            meas_gyro = filt_gyro
            
            _, est_wl = self.encoder_left.update(true_phi_l)
            _, est_wr = self.encoder_right.update(true_phi_r)
            wheel_pos = (self.encoder_left.quantized_pos + self.encoder_right.quantized_pos) / 2.0
            wheel_vel = (est_wl + est_wr) / 2.0
        else:
            est_pitch = true_pitch
            meas_gyro = true_pitch_rate
            wheel_pos = (true_phi_l + true_phi_r) / 2.0
            wheel_vel = (true_w_l + true_w_r) / 2.0

        est_x = self.R_w * (wheel_pos + est_pitch)
        est_x_dot = self.R_w * (wheel_vel + meas_gyro)

        if abs(est_pitch) > self.max_tilt_cutoff_rad:
            tau_total_cmd = 0.0
            V_cmd_left = 0.0
            V_cmd_right = 0.0
            emergency_trip = True
        else:
            emergency_trip = False
            tau_total_cmd = -(self.K_x * est_x +
                              self.K_x_dot * est_x_dot +
                              self.K_theta * est_pitch +
                              self.K_theta_dot * meas_gyro)

            tau_per_motor = tau_total_cmd / 2.0
            V_cmd_left = self.motor_left.torque_to_voltage(tau_per_motor, true_w_l, self.V_battery)
            V_cmd_right = self.motor_right.torque_to_voltage(tau_per_motor, true_w_r, self.V_battery)

        total_current = 0.0
        tau_delivered_l = 0.0
        tau_delivered_r = 0.0

        for _ in range(self.n_substeps):
            if not emergency_trip:
                tau_delivered_l, ia_l, _ = self.motor_left.compute_torque(V_cmd_left, self.data.qvel[6], self.V_battery)
                tau_delivered_r, ia_r, _ = self.motor_right.compute_torque(V_cmd_right, self.data.qvel[7], self.V_battery)
                total_current = ia_l + ia_r

                self.data.ctrl[0] = tau_delivered_l
                self.data.ctrl[1] = tau_delivered_r
            else:
                self.data.ctrl[0] = 0.0
                self.data.ctrl[1] = 0.0

            mujoco.mj_step(self.model, self.data)

        true_cart_x = float(self.data.qpos[0])

        return {
            "time": float(self.data.time),
            "true_pitch_deg": np.degrees(true_pitch),
            "est_pitch_deg": np.degrees(est_pitch),
            "true_pitch_rate": true_pitch_rate,
            "meas_gyro": meas_gyro,
            "true_cart_x": true_cart_x,
            "est_cart_x": est_x,
            "est_cart_x_dot": est_x_dot,
            "tau_cmd_total": tau_total_cmd,
            "tau_delivered_total": tau_delivered_l + tau_delivered_r,
            "V_cmd_left": V_cmd_left,
            "total_current_A": total_current,
            "emergency_trip": emergency_trip
        }