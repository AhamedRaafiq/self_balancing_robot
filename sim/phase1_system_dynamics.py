#!/usr/bin/env python3
"""
==============================================================================
  Phase 1 — Step 1.1: Physical Parameter Matrix & Inertia Tensor Formulation
  Self-Balancing Robot | Ahamed Raafiq | ROS 2 Jazzy + ESP-IDF v6.0.2
==============================================================================
  This script computes ALL physical, inertial, and electromechanical constants
  for the as-built self-balancing robot. These values feed directly into:
    - Step 1.2: Euler-Lagrange derivation
    - Step 1.3: State-space linearization (A, B matrices)
    - Step 1.5: PWM saturation mapping
    - MuJoCo MJCF model (Phase 2)
    - ESP32 firmware lqr_gains.h
==============================================================================
"""

import json
import os
import math

# ============================================================================
#  USER TUNING DASHBOARD — Change ONLY these values to match your hardware
# ============================================================================

# --- Task 1.1.1: Mass & Geometry ---
M_BODY      = 0.600    # [kg] Chassis + battery + electronics (above axle)
M_WHEEL     = 0.050    # [kg] Single wheel mass (100g total / 2)
L_AXLE_COG  = 0.0565   # [m]  Axle-to-CoG lever arm (h_CoG - R_w = 90 - 33.5 mm)
R_WHEEL     = 0.0335   # [m]  Wheel outer radius (67mm diameter / 2)
TRACK_WIDTH = 0.1450   # [m]  Center-to-center distance between wheels

# Chassis bounding box (for cuboid inertia approximation)
H_CHASSIS   = 0.180    # [m] Total height of chassis (vertical)
D_CHASSIS   = 0.055    # [m] Depth of chassis (front-to-back, travel direction)
W_CHASSIS   = 0.120    # [m] Width of chassis (left-to-right, along axle)

# --- Task 1.1.3: Rotor Inertia Estimate ---
I_ROTOR     = 2.0e-6   # [kg·m²] Motor rotor inertia (typical for 25mm DC motor)
GEAR_RATIO  = 21.3     # [-]: JGA25-370 planetary gearbox ratio
ETA_GEARBOX = 0.70     # [-]: Gearbox mechanical efficiency (typical 65-75%)

# --- Task 1.1.4: Motor Electrical Parameters (from BOM) ---
V_NOM       = 12.0     # [V]  Nominal supply voltage (3S Li-Ion)
OMEGA_NL_OUT_RPM = 280.0  # [RPM] No-load speed at OUTPUT shaft (BOM spec)
I_STALL     = 1.2      # [A]  Stall current per motor (BOM spec)
I_NOLOAD    = 0.10     # [A]  No-load current (typical estimate for JGA25-370)

# ============================================================================
#  COMPUTED CONSTANTS — Do NOT edit below this line
# ============================================================================

def compute_all_parameters():
    """Compute all physical, inertial, and motor parameters."""

    results = {}

    # ---- Derived Masses ----
    M_total_wheels = 2.0 * M_WHEEL
    M_total = M_BODY + M_total_wheels

    results["mass"] = {
        "m_body_kg":        M_BODY,
        "m_wheel_single_kg": M_WHEEL,
        "m_wheels_total_kg": M_total_wheels,
        "m_total_kg":        M_total,
        "l_axle_to_cog_m":   L_AXLE_COG,
        "R_wheel_m":         R_WHEEL,
        "track_width_m":     TRACK_WIDTH,
    }

    # ---- Task 1.1.2: Body Pitch Inertia ----
    # Cuboid about CoG, pitch axis (Y-axis, parallel to width)
    I_pitch_COM = (M_BODY / 12.0) * (H_CHASSIS**2 + D_CHASSIS**2)

    # Parallel Axis Theorem: shift from CoG down to wheel axle
    J_body_axle = I_pitch_COM + M_BODY * L_AXLE_COG**2

    results["inertia_body"] = {
        "I_pitch_COM_kgm2":  I_pitch_COM,
        "J_body_axle_kgm2":  J_body_axle,
        "chassis_h_m":       H_CHASSIS,
        "chassis_d_m":       D_CHASSIS,
        "chassis_w_m":       W_CHASSIS,
        "formula":           "I_COM = m/12 * (h² + d²); J_axle = I_COM + m*l²",
    }

    # ---- Task 1.1.3: Wheel & Reflected Rotor Inertia ----
    I_wheel_single = 0.5 * M_WHEEL * R_WHEEL**2
    I_wheels_total = 2.0 * I_wheel_single

    I_rotor_reflected_single = GEAR_RATIO**2 * I_ROTOR
    I_rotor_reflected_total  = 2.0 * I_rotor_reflected_single

    # Total rotational inertia at the wheel axle (wheels + reflected rotors)
    I_axle_total = I_wheels_total + I_rotor_reflected_total

    results["inertia_wheels"] = {
        "I_wheel_single_kgm2":       I_wheel_single,
        "I_wheels_total_kgm2":       I_wheels_total,
        "I_rotor_single_kgm2":       I_ROTOR,
        "I_rotor_reflected_single_kgm2": I_rotor_reflected_single,
        "I_rotor_reflected_total_kgm2":  I_rotor_reflected_total,
        "I_axle_total_kgm2":         I_axle_total,
        "gear_ratio":                GEAR_RATIO,
        "gearbox_efficiency":        ETA_GEARBOX,
    }

    # ---- Task 1.1.4: Motor Electrical Constants ----
    # Convert no-load speed to motor shaft rad/s
    omega_nl_out_rads = OMEGA_NL_OUT_RPM * 2.0 * math.pi / 60.0
    omega_nl_motor_rads = omega_nl_out_rads * GEAR_RATIO

    # Armature resistance
    R_a = V_NOM / I_STALL

    # Back-EMF constant (at motor shaft)
    # At no-load: V = K_e * omega + I_nl * R_a  =>  K_e = (V - I_nl*R_a) / omega
    K_e = (V_NOM - I_NOLOAD * R_a) / omega_nl_motor_rads

    # Torque constant (SI: numerically equal to K_e)
    K_t = K_e

    # Stall torque
    tau_stall_motor = K_t * I_STALL
    tau_stall_output = tau_stall_motor * GEAR_RATIO * ETA_GEARBOX
    tau_stall_total = 2.0 * tau_stall_output  # Both motors

    # Continuous torque (at rated continuous current)
    I_CONT = 0.6  # [A] from BOM / plan
    tau_cont_motor = K_t * I_CONT
    tau_cont_output = tau_cont_motor * GEAR_RATIO * ETA_GEARBOX
    tau_cont_total = 2.0 * tau_cont_output

    # Motor electrical time constant (for Step 1.5 frequency analysis)
    L_a_estimate = 1.0e-3  # [H] Typical armature inductance for 25mm motor
    tau_electrical = L_a_estimate / R_a

    results["motor"] = {
        "V_nom_V":              V_NOM,
        "omega_nl_out_RPM":     OMEGA_NL_OUT_RPM,
        "omega_nl_out_rads":    round(omega_nl_out_rads, 4),
        "omega_nl_motor_rads":  round(omega_nl_motor_rads, 4),
        "I_stall_A":            I_STALL,
        "I_noload_A":           I_NOLOAD,
        "I_cont_A":             I_CONT,
        "R_a_ohm":              round(R_a, 4),
        "K_e_Vs_per_rad":       round(K_e, 6),
        "K_t_Nm_per_A":         round(K_t, 6),
        "tau_stall_motor_Nm":   round(tau_stall_motor, 6),
        "tau_stall_output_Nm":  round(tau_stall_output, 4),
        "tau_stall_total_Nm":   round(tau_stall_total, 4),
        "tau_cont_output_Nm":   round(tau_cont_output, 4),
        "tau_cont_total_Nm":    round(tau_cont_total, 4),
        "L_a_estimate_H":       L_a_estimate,
        "tau_electrical_s":     round(tau_electrical, 6),
    }

    # ---- Summary Composite Values (for state-space in Step 1.3) ----
    results["composite"] = {
        "M_total_kg":       M_total,
        "m_body_kg":        M_BODY,
        "I_pitch_COM_kgm2": I_pitch_COM,
        "J_body_axle_kgm2": J_body_axle,
        "I_wheels_kgm2":    I_wheels_total,
        "I_rotor_refl_kgm2": I_rotor_reflected_total,
        "l_m":              L_AXLE_COG,
        "R_w_m":            R_WHEEL,
        "K_t_NmA":          K_t,
        "K_e_Vs":           K_e,
        "R_a_ohm":          R_a,
        "G":                GEAR_RATIO,
        "eta_g":            ETA_GEARBOX,
    }

    return results


def print_report(results):
    """Print a clean, formatted engineering report to the terminal."""

    sep = "=" * 72
    thin = "-" * 72

    print(f"\n{sep}")
    print("  PHASE 1 — STEP 1.1: PHYSICAL PARAMETER MATRIX")
    print("  Self-Balancing Robot | Ahamed Raafiq")
    print(sep)

    # --- Mass & Geometry ---
    m = results["mass"]
    print(f"\n{'[Task 1.1.1] MASS & GEOMETRY':^72}")
    print(thin)
    print(f"  Body chassis mass (m)          = {m['m_body_kg']:.3f} kg")
    print(f"  Single wheel mass (m_w)        = {m['m_wheel_single_kg']:.3f} kg")
    print(f"  Total wheel mass (M)           = {m['m_wheels_total_kg']:.3f} kg")
    print(f"  Total robot mass (m_total)     = {m['m_total_kg']:.3f} kg")
    print(f"  Axle-to-CoG lever arm (l)      = {m['l_axle_to_cog_m']:.4f} m  ({m['l_axle_to_cog_m']*1000:.1f} mm)")
    print(f"  Wheel radius (R_w)             = {m['R_wheel_m']:.4f} m  ({m['R_wheel_m']*1000:.1f} mm)")
    print(f"  Track width (L)                = {m['track_width_m']:.4f} m  ({m['track_width_m']*1000:.1f} mm)")

    # --- Body Inertia ---
    ib = results["inertia_body"]
    print(f"\n{'[Task 1.1.2] BODY PITCH INERTIA (Cuboid + Parallel Axis)':^72}")
    print(thin)
    print(f"  Chassis dimensions (h×d×w)     = {ib['chassis_h_m']*1000:.0f} × {ib['chassis_d_m']*1000:.0f} × {ib['chassis_w_m']*1000:.0f} mm")
    print(f"  I_pitch about CoG              = {ib['I_pitch_COM_kgm2']:.6f} kg·m²")
    print(f"  J_body about wheel axle        = {ib['J_body_axle_kgm2']:.6f} kg·m²")
    print(f"  Formula: I_COM = m/12·(h²+d²) = {M_BODY}/12·({H_CHASSIS}²+{D_CHASSIS}²)")
    print(f"  Parallel axis: J = I + m·l²   = {ib['I_pitch_COM_kgm2']:.6f} + {M_BODY}×{L_AXLE_COG}²")

    # --- Wheel & Rotor Inertia ---
    iw = results["inertia_wheels"]
    print(f"\n{'[Task 1.1.3] WHEEL & REFLECTED ROTOR INERTIA':^72}")
    print(thin)
    print(f"  Single wheel I (solid cyl.)    = {iw['I_wheel_single_kgm2']:.8f} kg·m²")
    print(f"  Both wheels I_total            = {iw['I_wheels_total_kgm2']:.8f} kg·m²")
    print(f"  Single rotor I (estimate)      = {iw['I_rotor_single_kgm2']:.2e} kg·m²")
    print(f"  Reflected through G={GEAR_RATIO}:1    = {iw['I_rotor_reflected_single_kgm2']:.6f} kg·m² per motor")
    print(f"  Both reflected rotors          = {iw['I_rotor_reflected_total_kgm2']:.6f} kg·m²")
    print(f"  Total at axle (wheels+rotors)  = {iw['I_axle_total_kgm2']:.6f} kg·m²")

    # --- Motor Constants ---
    mo = results["motor"]
    print(f"\n{'[Task 1.1.4] MOTOR ELECTRICAL & ELECTROMECHANICAL CONSTANTS':^72}")
    print(thin)
    print(f"  Nominal voltage (V_nom)        = {mo['V_nom_V']:.1f} V")
    print(f"  No-load speed (output shaft)   = {mo['omega_nl_out_RPM']:.0f} RPM = {mo['omega_nl_out_rads']:.2f} rad/s")
    print(f"  No-load speed (motor shaft)    = {mo['omega_nl_motor_rads']:.1f} rad/s  (×{GEAR_RATIO} gearbox)")
    print(f"  Stall current (I_stall)        = {mo['I_stall_A']:.2f} A")
    print(f"  No-load current (I_noload)     = {mo['I_noload_A']:.2f} A")
    print(f"  Armature resistance (R_a)      = {mo['R_a_ohm']:.2f} Ω")
    print(f"  Back-EMF constant (K_e)        = {mo['K_e_Vs_per_rad']:.6f} V·s/rad")
    print(f"  Torque constant (K_t)          = {mo['K_t_Nm_per_A']:.6f} N·m/A")
    print(f"  Stall torque (motor shaft)     = {mo['tau_stall_motor_Nm']:.6f} N·m")
    print(f"  Stall torque (output, 1 motor) = {mo['tau_stall_output_Nm']:.4f} N·m  (η={ETA_GEARBOX})")
    print(f"  Stall torque (output, 2 motor) = {mo['tau_stall_total_Nm']:.4f} N·m")
    print(f"  Cont. torque (output, 2 motor) = {mo['tau_cont_total_Nm']:.4f} N·m  (@{mo['I_cont_A']}A)")
    print(f"  Electrical time constant (τ_e) = {mo['tau_electrical_s']:.6f} s  (L_a≈{mo['L_a_estimate_H']}H)")

    # --- Composite Summary ---
    c = results["composite"]
    print(f"\n{'[COMPOSITE] KEY VALUES FOR STATE-SPACE MODEL (Step 1.3)':^72}")
    print(thin)
    print(f"  M_total  = {c['M_total_kg']:.3f} kg")
    print(f"  m_body   = {c['m_body_kg']:.3f} kg")
    print(f"  I_pitch  = {c['I_pitch_COM_kgm2']:.6f} kg·m²  (about CoG, for A-matrix)")
    print(f"  l        = {c['l_m']:.4f} m")
    print(f"  R_w      = {c['R_w_m']:.4f} m")
    print(f"  K_t      = {c['K_t_NmA']:.6f} N·m/A")
    print(f"  R_a      = {c['R_a_ohm']:.2f} Ω")
    print(f"  G        = {c['G']}")
    print(sep)
    print()


def save_results(results, filepath):
    """Save all computed parameters to a JSON file for downstream steps."""
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    with open(filepath, "w") as f:
        json.dump(results, f, indent=2)
    print(f"  ✅ Results saved to: {filepath}")


if __name__ == "__main__":
    results = compute_all_parameters()
    print_report(results)

    # Save to JSON for Step 1.2, 1.3, and MuJoCo
    output_path = os.path.expanduser(
        "~/self_balancing_robot/sim/phase1_parameters.json"
    )
    save_results(results, output_path)


