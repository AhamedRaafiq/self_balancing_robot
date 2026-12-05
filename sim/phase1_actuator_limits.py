#!/usr/bin/env python3
"""
==============================================================================
  Phase 1 — Step 1.5: Frequency Response, Actuator Limits & PWM Mapping
  Self-Balancing Robot | Ahamed Raafiq | ROS 2 Jazzy + ESP-IDF v6.0.2
==============================================================================
  Maps torque control signals (u) to motor voltages, computes PWM scaling,
  evaluates back-EMF damping, and calculates critical tilt saturation angles.
==============================================================================
"""

import json
import os
import math
import numpy as np

def compute_actuator_limits():
    print("=" * 72)
    print("  PHASE 1 — STEP 1.5: ACTUATOR LIMITS & PWM REGISTER MAPPING")
    print("  Self-Balancing Robot | Ahamed Raafiq")
    print("=" * 72)

    # 1. Load parameters from Step 1.1
    param_path = os.path.expanduser('~/self_balancing_robot/sim/phase1_parameters.json')
    with open(param_path, 'r') as f:
        params = json.load(f)

    p_comp = params['composite']
    p_motor = params['motor']
    p_mass = params['mass']

    m = p_comp['m_body_kg']
    l = p_comp['l_m']
    g = 9.80665
    R_w = p_comp['R_w_m']
    R_a = p_comp['R_a_ohm']
    K_t = p_comp['K_t_NmA']
    K_e = p_comp['K_e_Vs']
    G = p_comp['G']
    eta_g = p_comp['eta_g']
    V_nom = p_motor['V_nom_V']
    I_stall = p_motor['I_stall_A']
    I_cont = p_motor['I_cont_A']

    # 2. Combined Electromechanical Torque Constants
    # Combined effective torque constant for 2 motors
    K_t_prime = 2.0 * K_t * G * eta_g  # [N·m/A] at wheel axle
    K_voltage = K_t_prime / R_a         # [N·m/V]
    B_emf = (K_t_prime * K_e * G) / R_a # [N·m·s/rad] Back-EMF damping

    # 3. Peak and Continuous Torque Limits
    tau_stall_total = p_motor['tau_stall_total_Nm']
    tau_cont_total  = p_motor['tau_cont_total_Nm']

    # 4. Critical Gravity Torque & Recoverable Angles
    tau_gravity_per_rad = m * g * l  # [N·m/rad] for small angles: tau_g = m*g*l*sin(theta)

    # Static recoverable angle (at continuous thermal current limit)
    sin_theta_static = min(1.0, tau_cont_total / tau_gravity_per_rad)
    theta_static_deg = math.degrees(math.asin(sin_theta_static))

    # Dynamic peak recoverable angle (at stall torque limit)
    sin_theta_dynamic = min(1.0, tau_stall_total / tau_gravity_per_rad)
    theta_dynamic_deg = math.degrees(math.asin(sin_theta_dynamic))

    # Safe operating tilt limit for controller (safety trip cutoff in firmware)
    theta_cutoff_deg = 35.0  # [deg] Standard tilt cutoff limit for self-balancers

    # 5. PWM Mapping & Deadzone
    # ESP32-S3 MCPWM Configurations: 10-bit (0-1023) and 14-bit (0-16383)
    PWM_MAX_10BIT = 1023
    PWM_MAX_14BIT = 16383

    # Gain from Torque (N·m) to 10-bit PWM integer count at nominal 12V
    K_tau_to_pwm_10bit = PWM_MAX_10BIT / tau_stall_total
    K_tau_to_pwm_14bit = PWM_MAX_14BIT / tau_stall_total

    # Motor Deadzone Estimation (typical JGA25-370 gear friction: ~1.0V)
    V_deadzone_est = 1.0  # [V]
    deadzone_pct = (V_deadzone_est / V_nom) * 100.0
    pwm_deadzone_10bit = int((V_deadzone_est / V_nom) * PWM_MAX_10BIT)

    # 6. Maximum Forward Speed & Back-EMF at Full Velocity
    omega_wheel_max = p_motor['omega_nl_out_rads'] # [rad/s]
    v_linear_max = omega_wheel_max * R_w           # [m/s]
    tau_at_vmax = max(0.0, K_voltage * V_nom - B_emf * omega_wheel_max)

    print("\n[Task 1.5.1] ELECTROMECHANICAL SENSITIVITY & DAMPING:")
    print("-" * 72)
    print(f"  Combined 2-motor torque constant (K_t') = {K_t_prime:.6f} N·m/A (axle)")
    print(f"  Torque-to-Voltage Sensitivity (K_v)     = {K_voltage:.6f} N·m/V")
    print(f"  Back-EMF Damping Coefficient (B_emf)    = {B_emf:.6f} N·m·s/rad")
    print(f"  Max No-load Linear Speed (v_max)        = {v_linear_max:.2f} m/s ({v_linear_max*3.6:.2f} km/h)")

    print("\n[Task 1.5.2] PWM REGISTER CONVERSION CONSTANTS:")
    print("-" * 72)
    print(f"  10-Bit PWM Scaling (0 - 1023)           = {K_tau_to_pwm_10bit:.2f} counts / (N·m)")
    print(f"  14-Bit PWM Scaling (0 - 16383)          = {K_tau_to_pwm_14bit:.2f} counts / (N·m)")
    print(f"  Estimated Static Friction Deadzone      = {V_deadzone_est:.2f} V ({deadzone_pct:.1f}% PWM = {pwm_deadzone_10bit} counts)")

    print("\n[Task 1.5.3] CRITICAL TILT & RECOVERY LIMITS:")
    print("-" * 72)
    print(f"  Gravitational toppling gradient (m·g·l) = {tau_gravity_per_rad:.4f} N·m/rad")
    print(f"  Rated Continuous Holding Torque         = {tau_cont_total:.4f} N·m")
    print(f"  Peak Dynamic Stall Torque               = {tau_stall_total:.4f} N·m")
    print(f"  Max Continuous Tilt Hold Angle          = ±{theta_static_deg:.2f}°")
    print(f"  Max Dynamic Peak Recoverable Tilt Angle = ±{theta_dynamic_deg:.2f}° (at 100% stall torque)")
    print(f"  Firmware Safety Cutoff Threshold        = ±{theta_cutoff_deg:.1f}°")
    print("=" * 72)

    # Save actuator data to JSON
    actuator_out = {
        "K_t_prime": float(K_t_prime),
        "K_voltage": float(K_voltage),
        "B_emf": float(B_emf),
        "tau_stall_total_Nm": float(tau_stall_total),
        "tau_cont_total_Nm": float(tau_cont_total),
        "tau_gravity_gradient": float(tau_gravity_per_rad),
        "theta_static_max_deg": float(theta_static_deg),
        "theta_dynamic_max_deg": float(theta_dynamic_deg),
        "theta_cutoff_deg": float(theta_cutoff_deg),
        "v_linear_max_mps": float(v_linear_max),
        "K_tau_to_pwm_10bit": float(K_tau_to_pwm_10bit),
        "K_tau_to_pwm_14bit": float(K_tau_to_pwm_14bit),
        "pwm_deadzone_10bit": int(pwm_deadzone_10bit)
    }
    with open(os.path.expanduser('~/self_balancing_robot/sim/phase1_actuators.json'), 'w') as f:
        json.dump(actuator_out, f, indent=2)
    print("  ✅ Step 1.5 Actuator specs saved to: ~/self_balancing_robot/sim/phase1_actuators.json\n")

if __name__ == "__main__":
    compute_actuator_limits()

