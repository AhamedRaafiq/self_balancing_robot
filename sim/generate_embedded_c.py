import os
import csv
import numpy as np
import scipy.linalg as la
import control as ct

# ==============================================================================
# 🎛️ USER TUNING & HARDWARE CONFIGURATION DASHBOARD (EDIT VALUES HERE)
# ==============================================================================

# --- 1. Physical Robot Measurements (As-Built Hardware) ---
BODY_MASS_KG              = 0.6000   # Mass of chassis, battery, PCB, motors (without wheels) [kg]
WHEEL_PAIR_MASS_KG        = 0.1000   # Combined mass of both rubber wheels (2 x 50g) [kg]
WHEEL_RADIUS_M            = 0.0335   # Outer wheel radius (67mm diameter / 2) [meters]
COG_HEIGHT_FROM_GROUND_M  = 0.0900   # Measured Center of Gravity height from floor [meters] (90mm)
WHEEL_TRACK_WIDTH_M       = 0.1450   # Distance between left & right wheel contact points [meters] (145mm)
BODY_PITCH_INERTIA_KGM2   = 0.0018   # Body pitch moment of inertia about CoG [kg*m^2]
GRAVITY_MPS2              = 9.80665  # Standard gravity [m/s^2]

# --- 2. LQR Tuning Weights (Increase Q to penalize error harder; Increase R to save motor current) ---
Q_POS                     = 5.0      # Penalty on floor position drift (x)
Q_VEL                     = 3.0      # Penalty on rolling velocity (x_dot)
Q_THETA                   = 85.0     # Penalty on body pitch tilt angle (theta) -> MAIN BALANCE KNOB
Q_THETADOT                = 12.0     # Penalty on pitch falling speed (theta_dot) -> DAMPING KNOB
R_EFFORT                  = 0.25     # Penalty on motor force/current effort (u) -> SMOOTHNESS KNOB

# --- 3. Motor & Safety Constraints (TB6612FNG + JGA25-370) ---
MOTOR_MAX_DUTY_CYCLE      = 1000.0   # 10-bit MCPWM maximum duty (0 to 1000)
MOTOR_DEADBAND_DUTY       = 120.0    # Minimum PWM duty required to overcome gearbox friction
MAX_TILT_SAFETY_DEG       = 30.0     # Emergency motor cutoff angle [degrees]

# --- 4. Windows MATLAB Hand-off Mode ---
# Set to True if you exported new gains from Windows MATLAB into data/matlab_gains.csv
USE_MATLAB_CSV_GAINS      = False

# ==============================================================================
# ⚙️ END OF USER DASHBOARD — AUTOMATIC MATH & CODE GENERATION BELOW
# ==============================================================================

print("[*] Running Self-Balancing Robot LQR & Cross-OS Export Pipeline...")

# Derived Geometry
m = BODY_MASS_KG
M = WHEEL_PAIR_MASS_KG
R_w = WHEEL_RADIUS_M
h_cog = COG_HEIGHT_FROM_GROUND_M
l = h_cog - R_w  # Axle centerline to CoG lever arm (m)
L_track = WHEEL_TRACK_WIDTH_M
I_pitch = BODY_PITCH_INERTIA_KGM2
g = GRAVITY_MPS2
max_tilt_rad = np.deg2rad(MAX_TILT_SAFETY_DEG)

print(f"    -> Total Mass: {m + M:.3f} kg | Axle-to-CoG (l): {l*1000:.1f} mm | Wheel Radius: {R_w*1000:.1f} mm")

# State-Space Matrices: x = [position, velocity, pitch_theta, pitch_rate]
denom = I_pitch * (M + m) + M * m * (l**2)

A = np.array([
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, - (m**2 * g * (l**2)) / denom, 0.0],
    [0.0, 0.0, 0.0, 1.0],
    [0.0, 0.0, (m * g * l * (M + m)) / denom, 0.0]
])

B = np.array([
    [0.0],
    [(I_pitch + m * (l**2)) / denom],
    [0.0],
    [- (m * l) / denom]
])

# Controllability Check
rank = np.linalg.matrix_rank(ct.ctrb(A, B))
assert rank == 4, f"ERROR: System uncontrollable! Rank={rank}/4"

# Check if loading from Windows MATLAB CSV or solving in Python
base_dir = os.path.expanduser("~/self_balancing_robot")
matlab_csv_path = os.path.join(base_dir, "data", "matlab_gains.csv")

if USE_MATLAB_CSV_GAINS and os.path.exists(matlab_csv_path):
    print(f"[*] Loading K matrix exported from Windows MATLAB: {matlab_csv_path}")
    K = np.loadtxt(matlab_csv_path, delimiter=",")
    source_tag = "Windows MATLAB LQR Export"
else:
    Q = np.diag([Q_POS, Q_VEL, Q_THETA, Q_THETADOT])
    R = np.array([[R_EFFORT]])
    K_mat, S, E = ct.lqr(A, B, Q, R)
    K = K_mat[0]
    source_tag = "Ubuntu Python-Control LQR Solver"
    print(f"[+] Closed-Loop Eigenvalues: {np.round(E, 3)}")

print(f"[+] Active LQR Gains ({source_tag}):")
print(f"    K_pos      = {K[0]:.6f}")
print(f"    K_vel      = {K[1]:.6f}")
print(f"    K_theta    = {K[2]:.6f}")
print(f"    K_thetadot = {K[3]:.6f}")

# 1. Export ESP-IDF C Header (lqr_gains.h)
header_file = os.path.join(base_dir, "firmware", "main", "lqr_gains.h")
c_code = f"""/**
 * @file lqr_gains.h
 * @brief Auto-generated LQR control gains and hardware constants.
 * @source {source_tag}
 * @specs Body={m:.3f}kg, Wheels={M:.3f}kg, Rw={R_w:.4f}m, CoG_lever={l:.4f}m, Track={L_track:.4f}m
 * DO NOT EDIT MANUALLY — Edit top of sim/generate_embedded_c.py and re-run.
 */

#ifndef LQR_GAINS_H_
#define LQR_GAINS_H_

#ifdef __cplusplus
extern "C" {{
#endif

// Physical Dimensions (As-Built Hardware)
#define ROBOT_WHEEL_RADIUS_M        {R_w:.6f}f
#define ROBOT_WHEEL_SEPARATION_M    {L_track:.6f}f
#define ROBOT_BODY_MASS_KG          {m:.4f}f
#define ROBOT_TOTAL_MASS_KG         {m + M:.4f}f
#define ROBOT_AXLE_TO_COG_M         {l:.6f}f

// Optimal LQR State Feedback Gains
// Control Law: u = - (K_pos*x + K_vel*v + K_theta*theta + K_thetadot*theta_dot)
#define LQR_K_POS                   ({K[0]:.6f}f)
#define LQR_K_VEL                   ({K[1]:.6f}f)
#define LQR_K_THETA                 ({K[2]:.6f}f)
#define LQR_K_THETADOT              ({K[3]:.6f}f)

// Motor Driver & Safety Constraints
#define MOTOR_MAX_DUTY_CYCLE        {MOTOR_MAX_DUTY_CYCLE:.1f}f
#define MOTOR_DEADBAND_DUTY         {MOTOR_DEADBAND_DUTY:.1f}f
#define MAX_TILT_SAFETY_RAD         {max_tilt_rad:.6f}f

#ifdef __cplusplus
}}
#endif

#endif // LQR_GAINS_H_
"""
with open(header_file, "w") as f:
    f.write(c_code)

# 2. Export ROS 2 YAML Config for Runtime Reference
yaml_file = os.path.join(base_dir, "ros2_ws", "src", "sbr_bringup", "config", "lqr_params.yaml")
yaml_code = f"""# Auto-generated LQR & Physical Parameters ({source_tag})
sbr_controller:
  ros__parameters:
    wheel_radius_m: {R_w:.6f}
    wheel_separation_m: {L_track:.6f}
    axle_to_cog_m: {l:.6f}
    k_pos: {K[0]:.6f}
    k_vel: {K[1]:.6f}
    k_theta: {K[2]:.6f}
    k_thetadot: {K[3]:.6f}
"""
with open(yaml_file, "w") as f:
    f.write(yaml_code)

print(f"[+] Updated C Header : {header_file}")
print(f"[+] Updated ROS YAML : {yaml_file}")
