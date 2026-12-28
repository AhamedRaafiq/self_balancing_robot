#!/usr/bin/env python3
"""
Balance-Dominant Discrete DARE LQR Gain Generator
Self-Balancing Robot v3 (900g Power Bank Configuration)
Ts = 2.0 ms (500 Hz)
"""
import numpy as np
import scipy.linalg
import scipy.signal

# --- Physical Parameters ---
m_c = 0.8000       # Chassis + PowerBank mass (kg)
m_w = 0.1000       # Dual wheels mass (kg)
m_total = 0.9000   # Total mass (kg)
R_w = 0.0335       # Wheel radius (m)
l = 0.069188       # Axle-to-CoG distance (m)
I_p = 0.0030550    # Pitch inertia (kg*m^2)
I_w = 0.5 * m_w * (R_w**2) # Wheel inertia (kg*m^2)
g = 9.80665        # Gravity (m/s^2)

# Motor & Drive Parameters
G = 21.3           # Gear ratio
eta = 0.70         # Gearbox efficiency
R_a = 10.0         # Motor armature resistance (Ohms)
Kt = 0.0140        # Torque constant (N*m/A)
Ke = 0.0140        # Back-EMF constant (V/(rad/s))
V_batt = 7.4       # Nominal 2S Li-ion voltage (V)

# Actuator constants
K_tau_to_V = (R_a / (2.0 * eta * G * Kt))
Torque_to_Duty = (K_tau_to_V / V_batt) * 100.0

# Inverted Pendulum Linearized Continuous State-Space Matrices: State = [x, v, theta, theta_dot]^T
M = m_total + (2.0 * I_w / (R_w**2))
det_E = (M * (I_p + m_c * (l**2))) - ((m_c * l)**2)

# Dynamic equations
a23 = -(m_c**2) * (l**2) * g / det_E
a43 = (M * m_c * g * l) / det_E

b2 = ((I_p + m_c * (l**2)) / R_w + m_c * l) / det_E
b4 = -(m_c * l / R_w + M) / det_E

A_c = np.array([
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, a23, 0.0],
    [0.0, 0.0, 0.0, 1.0],
    [0.0, 0.0, a43, 0.0]
], dtype=np.float64)

B_c = np.array([
    [0.0],
    [b2],
    [0.0],
    [b4]
], dtype=np.float64)

# Discretization at Ts = 2.0 ms (500 Hz)
Ts = 0.002
sys_disc = scipy.signal.cont2discrete((A_c, B_c, np.eye(4), np.zeros((4, 1))), Ts, method='zoh')
A_d = sys_disc[0]
B_d = sys_disc[1]

# Balance-Dominant LQR Tuning Weights:
# Prioritize Pitch (140.0) and Damping (5.5) over Position (0.15)
Q = np.diag([0.15, 0.85, 140.0, 5.5])
R = np.array([[0.65]])

# Solve Discrete Algebraic Riccati Equation (DARE)
P = scipy.linalg.solve_discrete_are(A_d, B_d, Q, R)
K = np.linalg.inv(R + B_d.T @ P @ B_d) @ (B_d.T @ P @ A_d)

K_x = float(K[0, 0])
K_v = float(K[0, 1])
K_theta = float(K[0, 2])
K_theta_dot = float(K[0, 3])

print("=" * 65)
print(" DISCRETE DARE LQR GAIN CALCULATION (500 Hz)")
print("=" * 65)
print(f"  K_x         = {K_x:12.6f} N*m/m")
print(f"  K_v         = {K_v:12.6f} N*m/(m/s)")
print(f"  K_theta     = {K_theta:12.6f} N*m/rad")
print(f"  K_theta_dot = {K_theta_dot:12.6f} N*m/(rad/s)")
print(f"  Torque->PWM = {Torque_to_Duty:12.4f} %/(N*m)")
print("=" * 65)

# Generate C header with aliases for both controllers
header_code = f"""#pragma once

// Auto-generated Balance-Dominant DARE LQR Gains (Ts = 2.0 ms / 500 Hz)
// System Mass = 0.900 kg, Axle-CoG = 0.0692 m
#define LQR_K_X                     ({K_x:.6f}f)
#define LQR_K_V                     ({K_v:.6f}f)
#define LQR_K_THETA                 ({K_theta:.6f}f)
#define LQR_K_THETA_DOT             ({K_theta_dot:.6f}f)
#define LQR_TORQUE_TO_DUTY_FACTOR   ({Torque_to_Duty:.4f}f)

// Aliases for ctrl/lqr_controller.c
#define LQR_GAIN_K_X                LQR_K_X
#define LQR_GAIN_K_V                LQR_K_V
#define LQR_GAIN_K_THETA            LQR_K_THETA
#define LQR_GAIN_K_OMEGA            LQR_K_THETA_DOT
#define MAX_LQR_DUTY_PCT            85.0f
"""

with open("firmware/main/lqr_gains.h", "w") as f:
    f.write(header_code)

print("[INFO] firmware/main/lqr_gains.h successfully generated.")
