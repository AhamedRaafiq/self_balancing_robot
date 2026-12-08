#!/usr/bin/env python3
"""
Autonomous Two-Wheeled Self-Balancing Robot - Phase 1 Model Redesign (v2)
Incorporates:
  1. Isolated body Center of Gravity (CoG) from assembly measurements
  2. Relative rotor inertia dynamic coupling in Euler-Lagrange equations
  3. Discrete LQR synthesis (dlqr) using Bryson's Rule
  4. True discrete-time (Ts = 2 ms) simulation with voltage/torque saturation
  5. Realistic sensor observability analysis (Encoders + IMU)
"""

import numpy as np
import scipy.linalg as la
import scipy.signal as signal
import json
import os

# ==============================================================================
# 1. PARAMETER DASHBOARD
# ==============================================================================
# Mass & Geometry
M_TOTAL_MEASURED = 0.7000     # kg (total assembly mass)
M_WHEEL_SINGLE   = 0.0500     # kg (single rubber wheel mass)
M_WHEELS_TOTAL   = 2 * M_WHEEL_SINGLE  # kg (0.100 kg)
M_BODY           = M_TOTAL_MEASURED - M_WHEELS_TOTAL  # kg (0.600 kg)

R_WHEEL          = 0.0335     # m (wheel radius = 33.5 mm)
TRACK_WIDTH_L    = 0.1450     # m (wheel center-to-center track width)

# Center of Gravity Calibration:
# Measured ground-to-CoG of full assembly = 90.0 mm
H_COG_ASSEMBLY_MEASURED = 0.0900 # m
# Isolate Body CoG height from ground:
# M_TOTAL * H_ASSEMBLY = M_BODY * H_BODY + M_WHEELS * R_WHEEL
H_COG_BODY = (M_TOTAL_MEASURED * H_COG_ASSEMBLY_MEASURED - M_WHEELS_TOTAL * R_WHEEL) / M_BODY
# Distance from wheel axle centerline to body CoG:
L_AXLE_TO_BODY_COG = H_COG_BODY - R_WHEEL  # m (~0.0659 m)

# Chassis Bounding Box for Body Inertia
BODY_HEIGHT_H    = 0.1800     # m
BODY_DEPTH_D     = 0.0550     # m
BODY_WIDTH_W     = 0.1200     # m

# Pitch Inertia about Body CoG
I_PITCH_BODY_COM = (1.0 / 12.0) * M_BODY * (BODY_HEIGHT_H**2 + BODY_DEPTH_D**2)
# Single Wheel Inertia
I_WHEEL_SINGLE   = 0.5 * M_WHEEL_SINGLE * (R_WHEEL**2)
I_WHEELS_TOTAL   = 2.0 * I_WHEEL_SINGLE

# Motor & Drive Electromechanics
GEAR_RATIO_G     = 21.3       # 21.3:1 gearbox ratio
GEARBOX_EFF      = 0.70       # Gearbox efficiency
V_NOMINAL        = 12.0       # V
I_STALL_SINGLE   = 1.20       # A (Stall current per motor)
R_ARMATURE       = V_NOMINAL / I_STALL_SINGLE # 10.0 Ohms
K_T_SINGLE       = 0.017613   # N*m/A (motor torque constant)
K_E_SINGLE       = 0.017613   # V*s/rad (back-EMF constant)

# Total Reflected Rotor Inertia (marked for SysID calibration)
I_ROTOR_SINGLE   = 2.0e-6     # kg*m^2 (motor armature inertia)
J_ROTOR_TOTAL    = 2.0 * (GEAR_RATIO_G**2) * I_ROTOR_SINGLE # kg*m^2

# Gravitational acceleration
G_GRAV           = 9.80665    # m/s^2

# Control Loop Timing
SAMPLE_RATE_HZ   = 500.0      # Hz
T_SAMPLE         = 1.0 / SAMPLE_RATE_HZ # 0.002 s (2.0 ms)

# Max Actuator Limits
TAU_STALL_TOTAL  = 2.0 * (K_T_SINGLE * I_STALL_SINGLE * GEAR_RATIO_G * GEARBOX_EFF) # N*m (~0.6303 N*m)

print("="*78)
print(" 1. PHYSICAL PARAMETERS AUDIT")
print("="*78)
print(f"Total Measured Mass:          {M_TOTAL_MEASURED*1000:.1f} g")
print(f"Chassis Body Mass (m):        {M_BODY*1000:.1f} g")
print(f"Wheel Mass Total (M):         {M_WHEELS_TOTAL*1000:.1f} g")
print(f"Wheel Radius (Rw):            {R_WHEEL*1000:.1f} mm")
print(f"Assembly CoG Height:          {H_COG_ASSEMBLY_MEASURED*1000:.1f} mm")
print(f"Body-only CoG Height:         {H_COG_BODY*1000:.2f} mm")
print(f"Axle-to-Body-CoG Lever (l):   {L_AXLE_TO_BODY_COG*1000:.2f} mm  (Updated from 56.5 mm)")
print(f"Body Pitch Inertia (I_p,com): {I_PITCH_BODY_COM*1e6:.2f} g*cm^2 ({I_PITCH_BODY_COM:.6f} kg*m^2)")
print(f"Total Reflected Rotor (J_r):  {J_ROTOR_TOTAL*1e6:.2f} g*cm^2 ({J_ROTOR_TOTAL:.6f} kg*m^2)")
print(f"Armature Resistance (Ra):     {R_ARMATURE:.2f} Ohm per motor (Stall Current = {I_STALL_SINGLE:.2f} A)")
print(f"Total Peak Stall Torque:      {TAU_STALL_TOTAL:.4f} N*m")

# ==============================================================================
# 2. EULER-LAGRANGE EQUATIONS WITH RELATIVE ROTOR COUPLING
# ==============================================================================
# The rotor spins relative to the chassis body:
# omega_rotor = G * (x_dot / Rw - theta_dot)
# Kinetic energy gains cross-term coupling across generalized coordinates [x, theta]

M11 = M_BODY + M_WHEELS_TOTAL + (I_WHEELS_TOTAL + J_ROTOR_TOTAL) / (R_WHEEL**2)
M12 = M_BODY * L_AXLE_TO_BODY_COG - (J_ROTOR_TOTAL / R_WHEEL)
M21 = M12
M22 = I_PITCH_BODY_COM + M_BODY * (L_AXLE_TO_BODY_COG**2) + J_ROTOR_TOTAL

DET_M0 = M11 * M22 - (M12**2)
M_INV = np.linalg.inv(np.array([[M11, M12], [M21, M22]]))

# Gravity torque gradient
MGL = M_BODY * G_GRAV * L_AXLE_TO_BODY_COG

# State-Space Continuous Matrices: x = [x, x_dot, theta, theta_dot]^T, u = tau
A_c = np.zeros((4, 4))
A_c[0, 1] = 1.0
A_c[1, 2] = M_INV[0, 1] * MGL
A_c[2, 3] = 1.0
A_c[3, 2] = M_INV[1, 1] * MGL

B_c = np.zeros((4, 1))
B_c[1, 0] = (M_INV[0, 0] / R_WHEEL) - M_INV[0, 1]
B_c[3, 0] = (M_INV[1, 0] / R_WHEEL) - M_INV[1, 1]

print("\n" + "="*78)
print(" 2. MASS MATRIX & CONTINUOUS STATE-SPACE MATRICES (u = Torque)")
print("="*78)
print(f"M11 = {M11:10.6f} kg")
print(f"M12 = {M12:10.6f} kg*m  (Negative due to rotor reaction coupling!)")
print(f"M22 = {M22:10.6f} kg*m^2")
print(f"det(M0) = {DET_M0:10.8f} kg^2*m^2")
print("\nContinuous System Matrix A_c:")
print(np.array2string(A_c, formatter={'float_kind': lambda x: f"{x:12.6f}"}))
print("\nContinuous Input Matrix B_c:")
print(np.array2string(B_c, formatter={'float_kind': lambda x: f"{x:12.6f}"}))

# Continuous Open-Loop Poles
open_loop_poles_c = np.linalg.eigvals(A_c)
print(f"\nContinuous Open-Loop Poles: {np.sort(open_loop_poles_c)}")
natural_freq_rad_s = np.sqrt(A_c[3, 2])
falling_time_const_ms = (1.0 / natural_freq_rad_s) * 1000.0
print(f"Unstable Pole: +{natural_freq_rad_s:.4f} rad/s -> Natural Fall Time Constant: {falling_time_const_ms:.2f} ms")

# ==============================================================================
# 3. OBSERVABILITY WITH REAL SENSORS
# ==============================================================================
# Sensors: Wheel Encoders (x), IMU Pitch Angle (theta), IMU Gyro Pitch Rate (theta_dot)
# Measurement vector y = [x, theta, theta_dot]^T
C_sensors = np.array([
    [1.0, 0.0, 0.0, 0.0],  # Encoder wheel odometry: x
    [0.0, 0.0, 1.0, 0.0],  # IMU Fusion / Complementary Filter: theta
    [0.0, 0.0, 0.0, 1.0]   # IMU Gyroscope Z-axis: theta_dot
])
D_sensors = np.zeros((3, 1))

# Kalman Observability Matrix O = [C; C*A; C*A^2; C*A^3]
Obs_matrix = np.vstack([C_sensors @ np.linalg.matrix_power(A_c, i) for i in range(4)])
obs_rank = np.linalg.matrix_rank(Obs_matrix)

print("\n" + "="*78)
print(" 3. SENSOR OBSERVABILITY AUDIT (Encoders + IMU)")
print("="*78)
print(f"Measurement Matrix C shape: {C_sensors.shape}")
print(f"Kalman Observability Matrix Rank: {obs_rank} / 4  -> {'FULLY OBSERVABLE (100%)' if obs_rank == 4 else 'UNOBSERVABLE'}")

# ==============================================================================
# 4. EXACT DISCRETIZATION (Ts = 2 ms, ZOH)
# ==============================================================================
sys_c = signal.StateSpace(A_c, B_c, C_sensors, D_sensors)
sys_d = sys_c.to_discrete(T_SAMPLE, method='zoh')
A_d = sys_d.A
B_d = sys_d.B

print("\n" + "="*78)
print(f" 4. DISCRETE STATE-SPACE MATRICES (Ts = {T_SAMPLE*1000:.1f} ms, 500 Hz)")
print("="*78)
print("Discrete System Matrix A_d:")
print(np.array2string(A_d, formatter={'float_kind': lambda x: f"{x:12.6f}"}))
print("\nDiscrete Input Matrix B_d:")
print(np.array2string(B_d, formatter={'float_kind': lambda x: f"{x:12.6f}"}))

# ==============================================================================
# 5. DISCRETE LQR GAIN SYNTHESIS (Bryson's Rule)
# ==============================================================================
# Maximum allowable state errors:
#   x_max      = 0.10 m (10 cm)
#   x_dot_max  = 0.50 m/s
#   theta_max  = 0.0873 rad (5.0 degrees)
#   theta_dot  = 1.50 rad/s (~86 deg/s)
#   tau_max    = 0.25 N*m (conservative torque limit within rated continuous bounds)

x_max     = 0.10
x_dot_max = 0.50
th_max    = 0.087266  # 5.0 deg
th_d_max  = 1.50
tau_max   = 0.25

Q_bryson = np.diag([
    1.0 / (x_max**2),      # 100.0
    1.0 / (x_dot_max**2),  # 4.0
    1.0 / (th_max**2),     # 131.31
    1.0 / (th_d_max**2)    # 0.444
])

R_bryson = np.array([[1.0 / (tau_max**2)]]) # 16.0

# Solve Discrete Algebraic Riccati Equation (DARE)
P_dare = la.solve_discrete_are(A_d, B_d, Q_bryson, R_bryson)
# K_d = (R + B_d^T * P * B_d)^(-1) * (B_d^T * P * A_d)
K_d = np.linalg.inv(R_bryson + B_d.T @ P_dare @ B_d) @ (B_d.T @ P_dare @ A_d)

# Discrete Closed-Loop System Matrix
A_cl_d = A_d - B_d @ K_d
discrete_poles = np.linalg.eigvals(A_cl_d)
pole_magnitudes = np.abs(discrete_poles)
equivalent_s_poles = np.log(discrete_poles) / T_SAMPLE

print("\n" + "="*78)
print(" 5. DISCRETE LQR (dlqr) SYNTHESIS RESULTS (Bryson's Rule)")
print("="*78)
print(f"Q Matrix diagonal: {np.diag(Q_bryson)}")
print(f"R Matrix scalar:   {R_bryson[0,0]:.4f}")
print(f"\nOptimal Discrete LQR Gain Vector K:")
print(f"  K_x         = {K_d[0, 0]:10.6f} N*m/m")
print(f"  K_x_dot     = {K_d[0, 1]:10.6f} N*m/(m/s)")
print(f"  K_theta     = {K_d[0, 2]:10.6f} N*m/rad")
print(f"  K_theta_dot = {K_d[0, 3]:10.6f} N*m/(rad/s)")

print("\nClosed-Loop Discrete Eigenvalues (z-plane):")
for i, (z, mag, s) in enumerate(zip(discrete_poles, pole_magnitudes, equivalent_s_poles)):
    print(f"  Pole z_{i+1} = {z.real:10.6f} + {z.imag:10.6f}j | |z| = {mag:8.6f} | Eq. s = {s.real:8.2f} + {s.imag:8.2f}j rad/s")

all_stable = np.all(pole_magnitudes < 1.0)
fastest_continuous_bandwidth = np.max(np.abs(equivalent_s_poles.real))
print(f"\nAll discrete poles strictly inside unit circle (|z| < 1): {all_stable}")
print(f"Fastest closed-loop continuous mode: {fastest_continuous_bandwidth:.2f} rad/s (< 200 rad/s limit: {fastest_continuous_bandwidth < 200.0})")

# ==============================================================================
# 6. TRUE DISCRETE 500 Hz SIMULATION (+5 DEGREE PUSH RECOVERY)
# ==============================================================================
sim_time_s = 4.0
n_steps = int(sim_time_s / T_SAMPLE)
time_vec = np.linspace(0, sim_time_s, n_steps)

# Initial condition: +5.0 degrees tilt, at rest
x_state = np.array([0.0, 0.0, np.radians(5.0), 0.0])

history_x = []
history_th = []
history_u = []
history_v_batt = []

for k in range(n_steps):
    # Control calculation at discrete sample instant
    # u = -K * x
    u_cmd = -float(K_d @ x_state)
    
    # Actuator Torque Saturation: [-TAU_STALL_TOTAL, +TAU_STALL_TOTAL]
    u_applied = np.clip(u_cmd, -TAU_STALL_TOTAL, TAU_STALL_TOTAL)
    
    # Save state
    history_x.append(x_state[0])
    history_th.append(np.degrees(x_state[2]))
    history_u.append(u_applied)
    
    # State update via exact discrete ZOH transition
    x_state = A_d @ x_state + (B_d.flatten() * u_applied)

history_x = np.array(history_x)
history_th = np.array(history_th)
history_u = np.array(history_u)

# Find settling time (within 2% of initial tilt = 0.1 deg)
settled_indices = np.where(np.abs(history_th) < 0.10)[0]
pitch_settling_time_s = time_vec[settled_indices[0]] if len(settled_indices) > 0 else 999.0
max_rollback_m = np.max(np.abs(history_x))
max_u_demand = np.max(np.abs(history_u))

print("\n" + "="*78)
print(" 6. DISCRETE 500 Hz CLOSED-LOOP DYNAMIC RESPONSE (+5.0° INITIAL TILT)")
print("="*78)
print(f"Peak Initial Torque Command:  {max_u_demand:.4f} N*m (Saturation limit: {TAU_STALL_TOTAL:.4f} N*m)")
print(f"Actuator Saturated:           {'YES (Briefly)' if max_u_demand >= TAU_STALL_TOTAL else 'NO (Linear Region)'}")
print(f"Pitch Settling Time (|th|<0.1°): {pitch_settling_time_s*1000:.1f} ms")
print(f"Max Cart Rollback Distance:   {max_rollback_m*1000:.2f} mm")
print(f"Final Steady-State Pitch:     {history_th[-1]:.6f}°")
print(f"Final Steady-State Position:  {history_x[-1]*1000:.4f} mm")

# Save redesign summary JSON
redesign_summary = {
    "parameters": {
        "m_body_kg": float(M_BODY),
        "m_wheels_total_kg": float(M_WHEELS_TOTAL),
        "m_total_kg": float(M_TOTAL_MEASURED),
        "r_wheel_m": float(R_WHEEL),
        "l_axle_to_cog_m": float(L_AXLE_TO_BODY_COG),
        "track_width_m": float(TRACK_WIDTH_L),
        "i_pitch_body_kg_m2": float(I_PITCH_BODY_COM),
        "j_rotor_total_kg_m2": float(J_ROTOR_TOTAL),
        "r_armature_ohm": float(R_ARMATURE),
        "k_t_nm_per_a": float(K_T_SINGLE),
        "k_e_vs_per_rad": float(K_E_SINGLE)
    },
    "state_space_continuous": {
        "A": A_c.tolist(),
        "B": B_c.tolist()
    },
    "state_space_discrete_500hz": {
        "A_d": A_d.tolist(),
        "B_d": B_d.tolist()
    },
    "lqr_design": {
        "Q_bryson": np.diag(Q_bryson).tolist(),
        "R_bryson": float(R_bryson[0, 0]),
        "K": K_d.tolist()[0],
        "discrete_poles_magnitude": pole_magnitudes.tolist(),
        "equivalent_s_poles_rad_s": [float(s.real) for s in equivalent_s_poles]
    }
}

os.makedirs(os.path.expanduser("~/self_balancing_robot/sim"), exist_ok=True)
with open(os.path.expanduser("~/self_balancing_robot/sim/phase1_redesign_v2.json"), "w") as f:
    json.dump(redesign_summary, f, indent=2)

print("\n[SUCCESS] Redesign data exported to ~/self_balancing_robot/sim/phase1_redesign_v2.json")
