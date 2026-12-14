"""
sim/sensor_pipeline.py
================================================================================
Hardware-Accurate Sensor Pipeline Simulation
--------------------------------------------------------------------------------
1. IMUSensorModel: MPU6500 6-DOF IMU with Gaussian noise, random-walk bias drift,
   Stage 0 boot calibration, and 2nd-order Butterworth DLPF (92 Hz).
2. EncoderModel: Dual Quadrature Encoders (1022.4 CPR) with tick quantization
   and 1st-order IIR filtered velocity estimation.
3. AttitudeEstimator: Discrete Complementary Filter fusing Gyro + Accelerometer.
================================================================================
"""

import numpy as np
from scipy import signal


class IMUSensorModel:
    """
    Simulates an MPU6500 IMU running at 500 Hz (Ts = 2 ms) with hardware DLPF.
    """
    def __init__(self, dt=0.002, seed=42):
        self.dt = dt
        self.rng = np.random.RandomState(seed)
        
        # MPU6500 Noise Characteristics
        self.accel_noise_std = 0.04   # m/s^2
        self.gyro_noise_std = 0.0035  # rad/s (~0.2 deg/s)
        
        # Turn-on bias offsets
        self.accel_bias = np.array([0.02, -0.01, 0.05])
        self.gyro_bias = np.array([0.001, 0.008, -0.002])
        
        # Calibrated bias estimates
        self.calib_gyro_bias = np.zeros(3)
        self.calib_accel_bias = np.zeros(3)
        
        # 92 Hz 2nd-Order Butterworth Digital Low-Pass Filter
        fs = 1.0 / dt
        fc = 92.0
        self.b_dlpf, self.a_dlpf = signal.butter(2, fc / (fs / 2.0), btype='low')
        self.zi_base = signal.lfilter_zi(self.b_dlpf, self.a_dlpf)
        
        self.accel_filter_state = np.zeros((3, len(self.zi_base)))
        self.gyro_filter_state = np.zeros((3, len(self.zi_base)))

    def calibrate_boot_bias(self, num_samples=200, init_accel=None):
        """Simulates Stage-0 boot calibration and initializes DLPF filter states."""
        static_accel = init_accel if init_accel is not None else np.array([0.0, 0.0, 9.80665])
        
        # Initialize filter states to exact steady state to eliminate startup transients
        for i in range(3):
            self.accel_filter_state[i] = self.zi_base * (static_accel[i] + self.accel_bias[i])
            self.gyro_filter_state[i] = self.zi_base * self.gyro_bias[i]
            
        gyro_samples = []
        for _ in range(num_samples):
            gyro_noisy = self.gyro_bias + self.rng.normal(0.0, self.gyro_noise_std, size=3)
            gyro_samples.append(gyro_noisy)
            
        self.calib_gyro_bias = np.mean(gyro_samples, axis=0)

    def update(self, true_accel, true_gyro):
        """
        Takes true body acceleration and angular velocity, applies sensor noise,
        bias, DLPF filtering, and returns calibrated measurements.
        """
        acc_noisy = true_accel + self.accel_bias + self.rng.normal(0.0, self.accel_noise_std, size=3)
        gyro_noisy = true_gyro + self.gyro_bias + self.rng.normal(0.0, self.gyro_noise_std, size=3)

        acc_filtered = np.zeros(3)
        gyro_filtered = np.zeros(3)
        for i in range(3):
            acc_filtered[i], self.accel_filter_state[i] = signal.lfilter(
                self.b_dlpf, self.a_dlpf, [acc_noisy[i]], zi=self.accel_filter_state[i]
            )
            gyro_filtered[i], self.gyro_filter_state[i] = signal.lfilter(
                self.b_dlpf, self.a_dlpf, [gyro_noisy[i]], zi=self.gyro_filter_state[i]
            )

        gyro_calibrated = gyro_filtered - self.calib_gyro_bias
        acc_calibrated = acc_filtered
        return acc_calibrated, gyro_calibrated


class EncoderModel:
    """
    Simulates JGA25-370 Quadrature Encoder (1022.4 CPR total).
    Includes integer tick quantization and filtered velocity estimation.
    """
    def __init__(self, cpr=1022.4, dt=0.002, vel_filter_alpha=0.30):
        self.cpr = cpr
        self.dt = dt
        self.alpha = vel_filter_alpha
        self.rad_per_count = (2.0 * np.pi) / cpr
        self.last_quantized_angle = 0.0
        self.filtered_vel_rads = 0.0

    def update(self, true_wheel_angle_rad):
        raw_ticks = int(np.round(true_wheel_angle_rad / self.rad_per_count))
        quantized_angle = raw_ticks * self.rad_per_count
        raw_vel = (quantized_angle - self.last_quantized_angle) / self.dt
        self.last_quantized_angle = quantized_angle
        self.filtered_vel_rads = (self.alpha * raw_vel) + ((1.0 - self.alpha) * self.filtered_vel_rads)
        return quantized_angle, self.filtered_vel_rads


class AttitudeEstimator:
    """
    Discrete Complementary Filter:
    theta_est = alpha * (theta_est + gyro_y * dt) + (1 - alpha) * theta_acc
    """
    def __init__(self, dt=0.002, alpha=0.985):
        self.dt = dt
        self.alpha = alpha
        self.pitch_est = 0.0

    def update(self, accel_xyz, gyro_xyz):
        ax, ay, az = accel_xyz
        gy = gyro_xyz[1]  # Pitch rate in rad/s
        
        # Pitch from accelerometer
        pitch_acc = np.arctan2(-ax, az)
        
        # Gyro integration + Accel fusion
        pitch_gyro_pred = self.pitch_est + gy * self.dt
        self.pitch_est = (self.alpha * pitch_gyro_pred) + ((1.0 - self.alpha) * pitch_acc)
        return self.pitch_est