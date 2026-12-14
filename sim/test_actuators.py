#!/usr/bin/env python3
"""
Autonomous Self-Balancing Robot - Phase 2 / Milestone 2.2
Actuator Unit Test: Torque-Speed Curve & Power Dissipation Verification
Author: Ahamed Raafiq
"""

import os
import numpy as np
import matplotlib.pyplot as plt
from actuator_dynamics import DCMotorModel

OUT_PLOT = os.path.expanduser("~/self_balancing_robot/data/sim_trajectories/motor_torque_speed_curve.png")

def main():
    print("=" * 80)
    print("PHASE 2 / MILESTONE 2.2: ACTUATOR ELECTROMECHANICS VALIDATION")
    print("=" * 80)

    motor = DCMotorModel()
    
    # 1. Test Stall Torque at Zero Speed (V = 12.0V)
    tau_stall, I_stall, _ = motor.compute_torque(12.0, omega_wheel=0.0, V_battery=12.0)
    print(f"\n[1] STALL CONDITIONS (@ 12.0V, omega = 0 rad/s):")
    print(f"    - Single Motor Stall Torque : {tau_stall:.4f} N*m (Expected: ~0.30 - 0.32 N*m)")
    print(f"    - Dual Motor Combined Stall : {tau_stall*2.0:.4f} N*m (Phase 1 Target: 0.6303 N*m)")
    print(f"    - Armature Stall Current    : {I_stall:.2f} A   (TB6612 Peak Rating: 3.20 A)")

    # 2. Test No-Load Maximum Angular Velocity (tau_net = 0)
    omega_sweep = np.linspace(0, 40.0, 500) # rad/s
    tau_sweep = []
    i_sweep = []

    for w in omega_sweep:
        tau, ia, _ = motor.compute_torque(12.0, omega_wheel=w, V_battery=12.0)
        tau_sweep.append(tau)
        i_sweep.append(ia)

    tau_sweep = np.array(tau_sweep)
    i_sweep = np.array(i_sweep)

    # Find zero-torque crossing (No-load speed)
    zero_idx = np.where(tau_sweep <= 0)[0]
    omega_noload = omega_sweep[zero_idx[0]] if len(zero_idx) > 0 else 0.0
    rpm_noload = omega_noload * (60.0 / (2.0 * np.pi))

    print(f"\n[2] NO-LOAD CONDITIONS (@ 12.0V, net torque = 0 N*m):")
    print(f"    - No-Load Speed (rad/s)     : {omega_noload:.2f} rad/s")
    print(f"    - No-Load Speed (RPM)       : {rpm_noload:.1f} RPM (Datasheet Spec: 280 - 320 RPM)")

    # 3. Test Inverse Feedforward Torque-to-Voltage Map
    test_tau = 0.15 # N*m demand
    v_needed = motor.torque_to_voltage(test_tau, omega_wheel=10.0, V_battery=12.0)
    tau_achieved, _, _ = motor.compute_torque(v_needed, omega_wheel=10.0, V_battery=12.0)
    feedforward_error = abs(tau_achieved - test_tau)
    print(f"\n[3] FEEDFORWARD INVERSE MAP PRECISION:")
    print(f"    - Requested Torque          : {test_tau:.4f} N*m")
    print(f"    - Commanded Voltage         : {v_needed:.2f} V")
    print(f"    - Delivered Torque          : {tau_achieved:.4f} N*m")
    print(f"    - Discrepancy               : {feedforward_error:.6f} N*m")

    # 4. Generate & Save Torque-Speed Characteristic Plot
    os.makedirs(os.path.dirname(OUT_PLOT), exist_ok=True)
    plt.figure(figsize=(9, 5))
    plt.plot(omega_sweep * (60.0 / (2.0 * np.pi)), tau_sweep, 'b-', linewidth=2, label="Axle Torque (N*m)")
    plt.axhline(0, color='black', linestyle='--', alpha=0.5)
    plt.title("JGA25-370 Electromechanical Characteristic (12V Supply, TB6612FNG Driver)", fontsize=12)
    plt.xlabel("Axle Speed (RPM)", fontsize=11)
    plt.ylabel("Delivered Torque (N*m)", fontsize=11)
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=11)
    plt.tight_layout()
    plt.savefig(OUT_PLOT, dpi=200)
    plt.close()
    print(f"\n[4] Characteristic curve saved to:\n    -> {OUT_PLOT}")

    assert abs(tau_stall*2.0 - 0.60) < 0.10, "Combined stall torque outside allowable band!"
    assert rpm_noload > 260.0, "No-load speed below manufacturer rating!"
    print("\n" + "=" * 80)
    print(">>> ACTUATOR ELECTROMECHANICS ENGINE PASSED <<<")
    print("=" * 80)

if __name__ == "__main__":
    main()